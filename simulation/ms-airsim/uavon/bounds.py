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
            lambda m, margin=margin: (
                m[1] + str(max(float(m[2]), float(math.ceil(height + margin))))
            ),
            text,
        )
        if count != 1:
            raise ValueError(f"Expected one {key} setting")
        if name == "mighty":
            # Replan into the final approach and prefer observed free cells.
            for param, value in {
                "v_max": 1.0,
                "a_max": 2.5,
                "inflation_hgp": 1.2,
                "planner_Co": 1.5,
                "w_unknown": 2.0,
                "goal_seen_radius": 1.5,
                "mighty_map_res": 0.2,
            }.items():
                text, count = re.subn(
                    rf"(?m)^( +{param}: +)[\d.]+",
                    lambda m, value=value: m[1] + str(value),
                    text,
                )
                if count != 1:
                    raise ValueError(f"Expected one {param} setting")
        (out / f"{name}.yaml").write_text(text)


if __name__ == "__main__":
    configure(Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]))
