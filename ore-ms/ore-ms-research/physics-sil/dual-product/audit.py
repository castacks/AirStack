"""Independently join static qualification evidence and replay controls offline."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "render-provenance"))
from product_witness import bound_events

STAGE_SHA256 = "6d39e9e9ebe418d84c57ff1d5faa4b009e087362e491255de78da21d19bb4670"
NAMES = ("T13Geometry", "T22Distractor")
SENSORS = ("distance_to_image_plane", "instance_id_segmentation")
CAMERA = "/World/ReceiptCamera"
SIZE = [33, 25]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def audit_products(config, steps, scene):
    require(len(steps) == scene["steps"] == 2, "expected exactly two fixed startup steps")
    require(scene["geometry_before"] == scene["geometry_after"]
            and scene["stage_sha256"] == config["stage_sha256"] == STAGE_SHA256
            and config["camera"] == CAMERA and config["resolution"] == SIZE, "frozen static scene changed")
    require([p["name"] for p in config["products"]] == list(NAMES), "wrong configured product names")
    paths = [p["path"] for p in config["products"]]
    require(len(set(paths)) == 2 and all(p["valid"] and p["is_render_product"]
            and p["path"].rsplit("/", 1)[-1] == p["name"] and p["camera"] == CAMERA and p["resolution"] == SIZE
            for p in config["products"]), "expected two distinct effective products on the frozen camera")

    first, second = steps
    require(first["begin_ns"] < first["end_ns"] <= second["begin_ns"] < second["end_ns"], "unordered steps")
    require(all(not step["callback_errors"] for step in steps), "native callback failed")
    handle_paths = {}
    for step in steps:
        for item in step["events"]:
            event, raw = item["decoded"], item["raw"]
            require(event["render_product"] and not event.get("decode_error"), "native product decoder failed")
            require(event["product_handle"] == raw["product_path_handle"] > 0 and raw["results"] > 0
                    and event["numerator"] == raw["swh_frame_number"]
                    and event["status"] == raw["render_status"] and event["progression"] == raw["progression"],
                    "decoded event disagrees with raw completion payload")
            require(handle_paths.setdefault(event["product_handle"], event["render_product"]) == event["render_product"],
                    "ambiguous product-handle mapping")

    results = {}
    for product in paths:
        writers = [packet for packet in second["packets"] if packet["intended_product"] == product]
        require(sorted(p["sensor"] for p in writers) == sorted(SENSORS), f"{product}: missing or ambiguous packet pair")
        writers.sort(key=lambda p: SENSORS.index(p["sensor"]))
        for packet in writers:
            key = "rp_" + product.rsplit("/", 1)[-1]
            require(packet["payload"]["status"] == "valid"
                    and packet["metadata"] == {key: {"camera": CAMERA, "resolution": SIZE}} and
                    second["begin_ns"] <= packet["arrival_ns"] <= second["end_ns"],
                    f"{product}: invalid writer payload, metadata or timestamp")
        ref, instance_ref = (p["payload"]["reference"] for p in writers)
        require(isinstance(ref, list) and len(ref) == 2 and all(type(n) is int for n in ref)
                and ref[0] >= 0 and ref[1] > 0 and ref == instance_ref,
                f"{product}: mismatched or missing frame references")
        hits = [row for row in second["dispatcher"] if row["reference"] == ref
                and second["begin_ns"] <= row["ns"] <= second["end_ns"] and row["paths"].count(product) == 1]
        require(hits, f"{product}: dispatcher did not witness the product at the packet reference")
        frame = {"render_product": product, "dispatcher_products": hits[0]["paths"],
                 "depth_reference": ref, "instance_reference": instance_ref,
                 "writer_products": [p["receipt"] for p in writers],
                 "new_frame_events": [item["decoded"] for item in second["events"]]}
        events = bound_events(frame, {"render_product": product, "render_products": config["render_products"]})
        require(len(events) == 1, f"{product}: missing, ambiguous or cross-product completion")
        event, = events
        require(second["begin_ns"] <= event["ns"] <= second["end_ns"] and event["status"] == 0
                and event["progression"] == 1, f"{product}: stale or unsuccessful completion")
        # A product can first complete during the second step. The watermark
        # must come from an earlier completion for that same native product.
        previous = [row for step in steps for item in step["events"]
                    if (row := item["decoded"])["render_product"] == product
                    and step["begin_ns"] <= row["ns"] <= step["end_ns"] and row["ns"] < event["ns"]
                    and row["status"] == 0 and row["progression"] == 1
                    and row["product_handle"] == event["product_handle"]]
        require(previous and ref[0] > max(row["numerator"] for row in previous),
                f"{product}: missing watermark or stale frame reference")
        results[product] = {"reference": ref, "product_handle": event["product_handle"],
                            "completion_ns": event["ns"], "dispatcher_samples": len(hits),
                            "previous_native_numerator": max(row["numerator"] for row in previous),
                            "writer_nodes": [packet["receipt"]["node"] for packet in writers]}

    require(len({row["product_handle"] for row in results.values()}) == 2
            and len({node for row in results.values() for node in row["writer_nodes"]}) == 4,
            "expected two independent product handles and four writer nodes")
    return results


def negative_controls(config, steps, scene):
    product, other = (p["path"] for p in config["products"])
    def target_events(step):
        return [item for item in step["events"] if item["decoded"]["render_product"] == product]

    def remove(step):
        step["events"] = [item for item in step["events"] if item["decoded"]["render_product"] != product]

    def stale(step):
        for item in target_events(step):
            item["decoded"]["ns"] = step["begin_ns"] - 1

    def wrong_ref(step):
        packet = next(p for p in step["packets"] if p["intended_product"] == product and p["sensor"] == SENSORS[1])
        ref = packet["payload"]["reference"]
        packet["payload"]["reference"] = [ref[0] + 1, ref[1]]

    def cross_product(step):
        for item in target_events(step):
            item["decoded"]["render_product"] = other

    def ambiguous(step):
        step["events"].extend(deepcopy(target_events(step)))

    def wrong_attachment(step):
        packet = next(p for p in step["packets"] if p["intended_product"] == product)
        packet["receipt"]["render_products"] = [other]

    controls = {}
    for name, alter in {"mismatched_frame_reference": wrong_ref, "ambiguous_completion": ambiguous,
                        "stale_completion": stale, "missing_completion": remove,
                        "cross_product_completion": cross_product, "cross_product_writer": wrong_attachment}.items():
        replay = deepcopy(steps)
        alter(replay[1])
        try:
            audit_products(config, replay, scene)
        except ValueError as error:
            controls[name] = {"rejected": True, "reason": str(error)}
        else:
            controls[name] = {"rejected": False}
    return controls


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    verdict = {"result": "FAIL", "products": {}, "negative_controls": {}}
    try:
        config, steps, scene = [json.loads((args.run / name).read_bytes())
                                for name in ("configuration.json", "steps.json", "scene-check.json")]
        verdict["runtime_root_layer_text_equal"] = scene["root_layer_equal"]
        verdict["products"] = audit_products(config, steps, scene)
        verdict["negative_controls"] = negative_controls(config, steps, scene)
        require(all(case["rejected"] for case in verdict["negative_controls"].values()), "an invalid association was accepted")
        verdict["result"] = "PASS"
    except (OSError, KeyError, TypeError, ValueError) as error:
        verdict["error"] = str(error)
    print(json.dumps(verdict, indent=2, sort_keys=True))
    return 0 if verdict["result"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
