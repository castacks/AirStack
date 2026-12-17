"""Fit the UAV-ON flight envelope to the terrain at this spawn."""

import math
import re
import sys
from pathlib import Path


def configure(source, out, height):
    # Keep the normal 4 m of headroom above the nominal 10 m hover.
    for name, key, margin in (
        ("mighty", "z_max", 4),
        ("global_mapper", "z_max_unknown", 6),
    ):
        text = (source / f"{name}_airstack.yaml").read_text()
        text, count = re.subn(
            rf"(?m)^( +{key}: +)([\d.]+)",
            lambda m: m[1] + str(max(float(m[2]), float(math.ceil(height + margin)))),
            text,
        )
        if count != 1:
            raise ValueError(f"Expected one {key} setting")
        (out / f"{name}.yaml").write_text(text)


if __name__ == "__main__":
    configure(Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]))
