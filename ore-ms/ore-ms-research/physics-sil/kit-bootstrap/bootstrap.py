"""Run the T17 worker gates around the frozen T13 capture entry point."""

import argparse
from importlib import import_module
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile


HERE = Path(__file__).resolve().parent
FRESH = HERE.parent / "fresh-geometry"
T16 = HERE.parent / "permission-corrected-geometry"

# Preserve the launch configuration in fresh-geometry/capture.py.
KIT_CONFIG = {"headless": True, "renderer": "RaytracedLighting",
              "disable_viewport_updates": True, "multi_gpu": False, "sync_loads": True,
              "extra_args": ["--portable-root", "/tmp/t13-portable",
                             "--/app/extensions/registryEnabled=false"]}


def check_worker(output):
    # The launcher has already checked isolation and all hashes as this UID.
    if (os.getuid(), os.getgid()) != (1234, 1234) or set(os.getgroups()) - {1234}:
        raise RuntimeError("unexpected worker identity")
    marker = b"M11-SIL-T17 worker output write/read check\n"
    with tempfile.NamedTemporaryFile(dir=output, prefix=".worker-preflight-") as probe:
        probe.write(marker)
        probe.flush()
        os.fsync(probe.fileno())
        if Path(probe.name).read_bytes() != marker:
            raise RuntimeError("worker output readback differs")


def check_runtime(app):
    manager = app.app.get_extension_manager()
    for name in ("isaacsim.ros2.bridge", "pegasus.simulator", "omni.kit.livestream.core"):
        if manager.get_enabled_extension_id(name):
            raise RuntimeError(f"operational extension enabled: {name}")

    # This probe opens the authored file through USD without attaching a render
    # product or editing the live scene context.
    sys.path.insert(0, str(T16))
    from worker_preflight import Usd, check_configuration

    check_configuration()
    for module in ("omni.graph.core", "omni.replicator.core", "omni.timeline", "omni.usd",
                   "isaacsim.core.api", "isaacsim.core.utils.render_product"):
        import_module(module)
    from pxr import Gf, UsdGeom, UsdRender

    if not all(hasattr(module, entry) for module, entry in (
        (Gf, "Vec3d"), (UsdGeom, "XformCache"), (UsdRender, "Product"),
    )):
        raise RuntimeError("required USD geometry APIs unavailable")
    return list(Usd.GetVersion())


def run(args, gates):
    check_worker(args.output)
    gates["filesystem"] = "PASS"
    if args.mode == "--preflight":
        return

    gates["python_kit"] = "FAIL"
    sys.argv[:] = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp(KIT_CONFIG)
    try:
        gates["usd_version"] = check_runtime(app)
        gates["python_kit"] = "PASS"
        if args.mode == "--acquire":
            from capture import on_native_capture

            gates["native_acquisition"] = "FAIL"
            capture_dir = args.output / "capture"
            capture_dir.mkdir()
            shutil.copyfile(FRESH / "stage.usda", capture_dir / "stage.usda")
            on_native_capture(app, capture_dir, args.approval, args.run_id)
            gates["native_acquisition"] = "THREE_SLOTS_ADMITTED"
    finally:
        app.close()
        gates["kit_closed"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    for flag in ("--preflight", "--smoke", "--acquire"):
        mode.add_argument(flag, action="store_const", const=flag, dest="mode")
    parser.add_argument("--approval", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not args.approval.strip() or not args.run_id.strip():
        parser.error("approval and run identifier are required")

    gates = {"filesystem": "FAIL", "python_kit": "NOT_RUN", "native_acquisition": "NOT_RUN",
             "kit_closed": False, "mode": args.mode, "run_id": args.run_id,
             "approval": args.approval, "uid": os.getuid(), "gid": os.getgid(),
             "python_version": sys.version.split()[0]}
    try:
        run(args, gates)
    except Exception as error:
        gates["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        report = json.dumps(gates, sort_keys=True)
        print(report, flush=True)
        if gates["filesystem"] == "PASS":
            (args.output / "bootstrap.json").write_text(report + "\n")


if __name__ == "__main__":
    main()
