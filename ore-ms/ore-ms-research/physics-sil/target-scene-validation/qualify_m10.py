"""Check the M10 modality boundary without opening labels or running inference."""

import argparse
import json
from pathlib import Path


def admission(capture):
    available = {}
    for condition in ("present", "absent"):
        path = capture / condition
        available[condition] = sorted({item.stem.split("-", 2)[-1] for item in path.glob("*.npy")})
    missing_lwir = any("lwir" not in channels for channels in available.values())
    # RGB, depth and instance IDs share one optical product. They do not
    # supply a registered second spectral device or detector-code transfer.
    reasons = ["rgb_lwir_registration_unqualified", "frozen_detector_transfer_unqualified"]
    if missing_lwir:
        reasons.insert(0, "lwir_unqualified")
    return {"status": "REFUSED", "reasons": reasons, "native_outputs": available,
            "a01_executed": False, "t54_executed": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    print(json.dumps(admission(args.capture), indent=2, sort_keys=True))
