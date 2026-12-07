"""R95 prefix for the R91 stdin probe. Bind the Isaac asset root before Pegasus."""
import hashlib
import os
from pathlib import Path
import sys

R95_SCENE_MOUNT = Path("/rrm/scene")
r95_root = Path(os.environ["RRM_ISAAC_ASSET_ROOT"]).resolve(strict=True)
if not r95_root.is_relative_to(R95_SCENE_MOUNT) or not r95_root.is_dir():
    raise SystemExit("R95 asset root must be a directory in the approved scene bind")
for r95_namespace in ("Isaac", "NVIDIA"):
    r95_dir = r95_root / r95_namespace
    if (not r95_dir.is_dir() or not r95_dir.resolve().is_relative_to(r95_root)
            or not os.access(r95_dir, os.R_OK | os.X_OK) or not any(r95_dir.iterdir())):
        raise SystemExit(f"R95 missing readable populated namespace: {r95_dir}")

r95_grid = r95_root / "Isaac/Environments/Grid"
for r95_name in (
    "default_environment.usd",
    "Materials/Textures/WireframeBlur_basecolor.png",
    "Materials/Textures/WireframeBlur_blue.png",
    "Materials/Textures/Wireframe_blue.png",
):
    r95_asset = r95_grid / r95_name
    r95_original = R95_SCENE_MOUNT / r95_name
    if (not r95_asset.is_file() or not r95_asset.resolve().is_relative_to(r95_root)
            or hashlib.sha256(r95_asset.read_bytes()).digest()
            != hashlib.sha256(r95_original.read_bytes()).digest()):
        raise SystemExit(f"R95 missing or changed original Grid asset: {r95_asset}")

sys.path.insert(0, "/isaac-sim/AirStack/simulation/isaac-sim/launch_scripts")
import pegasus_app

r95_original_create = pegasus_app.create_simulation_app


def r95_create_with_root(*args, **kwargs):
    app = r95_original_create(*args, **kwargs)
    # Kit settings are live now. The single-vehicle launcher imports Pegasus next.
    import carb.settings
    from isaacsim.storage.native import get_assets_root_path

    carb.settings.get_settings().set("/persistent/isaac/asset_root/default", str(r95_root))
    if get_assets_root_path() != str(r95_root):
        raise RuntimeError("R95 resolver did not return the verified local root")
    print(f"R95 local Isaac asset root: {r95_root}", flush=True)
    return app


pegasus_app.create_simulation_app = r95_create_with_root
