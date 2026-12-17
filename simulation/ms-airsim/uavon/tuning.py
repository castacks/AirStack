"""Create read-only RayFronts overrides for a single AirStack run."""

import sys
from pathlib import Path

RAY = 0.60
VOXEL = 0.70
MIN_CLUSTER = 5


def prepare(source, output, variant="rgb"):
    if variant not in {"rgb", "bgr", "rgb-normalized", "bgr-normalized"}:
        raise ValueError(f"Unknown input variant {variant}")
    # For the diagnostic, keep RADIO's own checkpoint-specific conditioner
    # inside the model. The pinned wrapper normally detaches it.
    conditioning = "self.model.make_preprocessor_external()"
    replacement = "" if variant.endswith("-normalized") else conditioning
    if variant.startswith("bgr"):
        replacement += "\n    self.model.register_forward_pre_hook(lambda module, args: (args[0].flip(1),))"

    # In b59080c the initial binning path applies the weight twice, then
    # normalizes the input instead of the reduced bins. Leave later sums alone.
    multiply = "    feat[:, :-1] = feat[:, :-1] * feat[:, -1:]"
    changes = {
        "geometry3d.py": {
            f"{multiply}\n{multiply}": "    feat = feat.clone()\n" + multiply,
            "    feat[:, :-1] = feat[:, :-1] / feat[:, -1:]": (
                "    total = binned_feat[:, -1:]\n"
                "    binned_feat[:, :-1] /= total.masked_fill(total == 0, 1)"
            ),
        },
        "image_encoders/naradio.py": {conditioning: replacement},
        "behaviors/ray_behavior.py": {"threshold = 0.95": f"threshold = {RAY}"},
        "behaviors/voxel_behavior.py": {
            "scores[:, label_indices] > 0.98": f"scores[:, label_indices] > {VOXEL}",
            "if len(points) < 30:": f"if len(points) < {MIN_CLUSTER}:",
        },
    }
    for name, replacements in changes.items():
        code = (source / name).read_text()
        for old, new in replacements.items():
            if code.count(old) != 1:
                raise ValueError(f"Unexpected RAVEN revision in {name}: {old}")
            code = code.replace(old, new)
        compile(code, name, "exec")
        (output / Path(name).name).write_text(code)


if __name__ == "__main__":
    prepare(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
