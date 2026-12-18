"""Run the pinned RayFronts ROS server, exposing visit and health signals."""

import json
import math
import os
import pathlib
import time

import hydra
import torch
from omegaconf import OmegaConf
from rayfronts import utils
from scores import cosine, snapshot
from similarity import target_clusters
from std_msgs.msg import Bool, Int64, String
from tuning import MIN_CLUSTER, RAY, VOXEL

NATIVE_CONFIG = pathlib.Path("/workspace/raven_config/raven.yaml")


def main():
    from priority import PriorityGoals
    from rayfronts import mapping_server_rosnode as ros
    from rayfronts.behaviors import lvlm_behavior, ray_behavior, voxel_behavior
    from rayfronts.mapping import semantic_ray_frontiers_map

    # The mapper imports the similarity function before the ROS server.
    for mod in (utils, semantic_ray_frontiers_map, lvlm_behavior):
        mod.compute_cos_sim = cosine

    direct = os.getenv("UAVON_DIRECT") == "1"
    print(
        "Direct diagnostic",
        direct,
        "voxel >",
        VOXEL,
        "ray >",
        RAY,
        "minimum cluster",
        MIN_CLUSTER,
        flush=True,
    )
    cached = {}

    def capture(key):
        def compare(labels, features, softmax=False):
            scores = cosine(labels, features, softmax)
            if softmax:
                cached[key] = (labels, scores.T)
            return scores

        return compare

    voxel_behavior.compute_cos_sim = capture("vox_sim")
    ray_behavior.compute_cos_sim = capture("ray_sim")

    class Server(ros.MappingServer):
        def __init__(self, cfg):
            super().__init__(cfg)
            print(
                "RAVEN mapper voxel size (m)",
                self.mapper.vox_size,
                "OpenVDB spacing",
                self.mapper.occ_map_vdb.transform.voxelSize(),
                "frontier stride",
                self.mapper.fronti_subsampling,
                flush=True,
            )
            self.stop = self.create_publisher(Bool, "/uavon/stop", 5)
            self.mode = self.create_publisher(String, "/uavon/behavior", 5)
            self.scores = self.create_publisher(String, "/uavon/scores", 5)
            self.size = self.create_publisher(Int64, "/uavon/active_voxels", 5)
            manager = self.behavior_manager
            self.scanning = True
            audit = None
            if os.getenv("UAVON_RAY_AUDIT") == "1" and not direct:
                from ray_audit import RayAudit

                audit = RayAudit(self, pathlib.Path("/logs/ray_audit.jsonl"))
            self.create_subscription(String, "/uavon/phase", self.phase, 5)
            mighty = OmegaConf.load("/mighty.yaml")["/**"]["ros__parameters"]
            limits = (mighty.z_min, mighty.z_max)
            goals = PriorityGoals(manager, limits)
            native = hasattr(manager, "step")
            if native:
                from route import constrain

                native_step = manager.step
                publish = self.publisher_dict["path"].publish

                def bounded(path):
                    if constrain([p.pose.position for p in path.poses], *limits):
                        publish(path)

                from types import SimpleNamespace

                self.publisher_dict["path"] = SimpleNamespace(publish=bounded)
                self.label_pub = self.create_publisher(String, "/uavon/voxel_labels", 5)
                log_voxels = self.vis.log_voxel_similarity

                def log_combined(xyz, scores, labels):
                    self.label_pub.publish(String(data=json.dumps(list(labels))))
                    log_voxels(xyz, scores, labels)

                self.vis.log_voxel_similarity = log_combined
                # All pixels can be outside the depth limit (e.g. sky).
                # Skip only the preview's empty min/max reduction.
                log_depth = self.vis.log_depth_img

                def preview(depth, *args, **kwargs):
                    if depth.isfinite().any():
                        log_depth(depth, *args, **kwargs)

                self.vis.log_depth_img = preview
                # OSMO records one numeric cloud. Skip the per-label colour views.
                if os.getenv("UAVON_BATCH") == "1":
                    self.mapper.vis_query_result = lambda *args, **kwargs: None
                    self.mapper.vis_map = lambda: None
                    if self.mapper.vox_size == 0.5 and not self.mapper.ray_tracing:
                        from frontier_lookup import prune_on_grid
                        from functools import partial

                        self.mapper.prune_semantic_rays = partial(
                            prune_on_grid, self.mapper
                        )
                    self.mapper.vis_update = lambda **kwargs: None

            def gated_select(**kwargs):
                cached.clear()
                if direct:
                    manager.behavior_mode = "Direct"
                elif self.scanning:
                    manager.behavior_mode = "Mapping 360"
                else:
                    manager.behavior_mode = goals.select(**kwargs)

            manager.mode_select = gated_select

            def observe(mode, mapper, points, locked, publishers, subscribers):
                result = (
                    (False, None, None)
                    if native or direct or mode == "Mapping 360"
                    else goals.publish(publishers, self.get_clock().now().to_msg())
                )
                with self._query_lock:
                    # Reuse only this update's scores with the current label
                    # tensor. LVLM can replace labels after a behavior check.
                    labels = self._queries_feats["text"]
                    current = {}
                    detail = {}
                    targets = tuple(self._target_objects)
                    indices = [self._queries_labels["text"].index(t) for t in targets]
                    masks = []
                    if audit is not None:
                        target = self._queries_labels["text"].index(
                            self._target_objects[0]
                        )
                        ray_blocks = []
                    for key, features in (
                        ("vox_sim", mapper.global_vox_feat),
                        ("ray_sim", mapper.global_rays_feat),
                    ):
                        if features is None or not len(features):
                            continue
                        if key in cached and cached[key][0] is labels:
                            current[key] = cached[key][1]
                            if key == "vox_sim" and not direct:
                                masks.append(current[key][indices].T > VOXEL)
                            if audit is not None and key == "ray_sim":
                                ray_blocks.append(current[key][target])
                            continue
                        # During the scan, and for skipped behaviors, reduce
                        # each block immediately. No historical maximum.
                        peaks = []
                        diagnostic = []
                        for block in features.split(4096):
                            aligned = (
                                mapper.encoder.align_spatial_features_with_language(
                                    block[:, :, None, None]
                                )
                            )
                            raw = cosine(labels, aligned.reshape(len(block), -1))
                            probs = torch.softmax(100 * raw, dim=-1)
                            if key == "vox_sim" and not direct:
                                masks.append(probs[:, indices] > VOXEL)
                            if audit is not None and key == "ray_sim":
                                ray_blocks.append(probs[:, target])
                            if direct:
                                diagnostic.append((raw, probs))
                            peaks.append(probs.nan_to_num(nan=-1.0).amax(dim=0))
                        current[key] = torch.stack(peaks, dim=1)
                        if direct:
                            from similarity import summarize

                            detail[key] = summarize(
                                mapper,
                                key,
                                diagnostic,
                                self._queries_labels["text"],
                                self._target_objects[0],
                            )
                    if audit is not None:
                        audit.record(
                            mapper,
                            labels,
                            target,
                            ray_blocks,
                            self._queries_labels["text"],
                            mode,
                        )
                    data = snapshot(
                        mode,
                        self._target_objects,
                        self._queries_labels["text"],
                        current,
                    )
                if not direct:
                    data["clusters"] = target_clusters(mapper, targets, masks)
                if direct:
                    data["detail"] = detail
                    print("Similarity", json.dumps(detail), flush=True)
                visited = bool(manager.voxel_behavior.visited_clusters)
                data["visited"] = visited
                self.scores.publish(String(data=json.dumps(data)))
                count = mapper.occ_map_vdb.activeVoxelCount()
                self.size.publish(Int64(data=count))
                self.mode.publish(String(data=mode))
                self.stop.publish(Bool(data=visited))
                print("Decision", mode, "cells", count, "visited", visited, flush=True)
                return result

            if native:

                def step(pose, labels, targets, feats, mapper, publishers, subscribers):
                    cached.clear()
                    if direct or self.scanning:
                        mode = "Direct" if direct else "Mapping 360"
                    else:
                        mode = native_step(
                            pose,
                            labels,
                            targets,
                            feats,
                            mapper,
                            publishers,
                            subscribers,
                        )
                    observe(mode, mapper, None, False, publishers, subscribers)
                    return mode

                manager.step = step
            else:
                manager.behavior_execute = observe
            print("Ready for query", flush=True)

        def phase(self, msg):
            self.scanning = msg.data != "search"
            if not self.scanning:
                self.dataset.frame_skip = self.frame_skip
                print("Search frame skip", self.dataset.frame_skip, flush=True)

        def run(self):
            while (
                not self._target_objects
                or not self._queries_labels
                or any(
                    q not in self._queries_labels["text"] for q in self._target_objects
                )
            ):
                time.sleep(0.05)
            print("Starting semantic search", self._target_objects, flush=True)
            # Discard pre-query observations accumulated during model load.
            queue = self.dataset._frame_msgs_queue
            while not queue.empty():
                queue.get_nowait()
            # Use dense frames for the initial panorama only.
            self.frame_skip = self.dataset.frame_skip
            self.dataset.frame_skip = 1
            super().run()

    ros.MappingServer = Server
    profile = os.environ.get("RAVEN_LOW_MEM", "1")
    if profile not in ("0", "1"):
        raise ValueError("RAVEN_LOW_MEM must be 0 or 1")
    cfg = configuration(low_memory=profile == "1")
    if direct:
        cfg.querying.period = 2
    OmegaConf.save(cfg, "/logs/config.yaml", resolve=True)
    print(
        "RAVEN low memory",
        profile,
        "RGB",
        cfg.dataset.rgb_resolution,
        "depth",
        cfg.dataset.depth_resolution,
        "depth limit (m)",
        cfg.depth_limit,
        flush=True,
    )
    ros.main(cfg)


def configuration(low_memory=True):
    root = pathlib.Path("/workspace/RayFronts")
    args = [
        x
        for x in (root / "run_mapping_server_rosnode.sh").read_text().split()
        if x.startswith(("mapping=", "mapping.", "dataset=", "dataset."))
    ]
    with hydra.initialize_config_dir(
        config_dir=str(
            NATIVE_CONFIG.parent
            if NATIVE_CONFIG.exists()
            else root / "rayfronts/configs"
        ),
        version_base=None,
    ):
        if NATIVE_CONFIG.exists():
            cfg = hydra.compose(
                config_name="raven",
                overrides=[
                    "hydra.searchpath=[file:///workspace/RayFronts/rayfronts/configs]"
                ],
            )
        else:
            cfg = hydra.compose(config_name="default", overrides=args)
        cfg.depth_limit = float(os.environ.get("RAVEN_DEPTH_LIMIT", "20"))
        if not math.isfinite(cfg.depth_limit) or cfg.depth_limit <= 0:
            raise ValueError("RAVEN_DEPTH_LIMIT must be a positive distance in meters")
        cfg.seed = int(os.environ.get("RAVEN_SEED", cfg.seed))
        cfg.mapping.vox_size = float(
            os.environ.get(
                "RAVEN_VOX_SIZE",
                cfg.mapping.vox_size if NATIVE_CONFIG.exists() else 1.0,
            )
        )
        if not math.isfinite(cfg.mapping.vox_size) or cfg.mapping.vox_size <= 0:
            raise ValueError("Invalid voxel size")
        # Frontier DBSCAN uses a fixed 2.7 m radius. A 5x stride would
        # leave even adjacent candidates 5 m apart on this grid.
        cfg.mapping.fronti_subsampling = 1
        if low_memory:
            cfg = OmegaConf.merge(
                cfg, OmegaConf.load(pathlib.Path(__file__).with_name("low_mem.yaml"))
            )
        if "RAVEN_FRAME_SKIP" in os.environ:
            skip = int(os.environ["RAVEN_FRAME_SKIP"])
            if skip < 0:
                raise ValueError("RAVEN_FRAME_SKIP must be nonnegative")
            cfg.dataset.frame_skip = skip
        return cfg


if __name__ == "__main__":
    main()
