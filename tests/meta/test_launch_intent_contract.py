# Copyright (c) 2026 Carnegie Mellon University
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Contract tests for `airstack up` launch-intent flags (--sim/--robots/...).

`airstack up --config-only` derives the launch configuration (compose profiles,
URDF, Isaac script selection, robot count), runs logical preflight checks, prints
the effective config between marker lines, and exits without starting
services. These tests pin that contract: the derivations the flags promise,
the preflight guards, and the exit codes.

They shell the real ./airstack.sh (no mocking) but never contact Docker or
require simulator credentials, images, GPUs, or populated submodules.
"""
import os
import subprocess
from pathlib import Path

import pytest

from harness.discovery import TESTS_DIR

pytestmark = pytest.mark.unit

REPO = TESTS_DIR.parent
AIRSTACK = str(REPO / "airstack.sh")

CONFIG_BEGIN = "--- effective launch config ---"
CONFIG_END = "--- end effective launch config ---"


def run_up_dry(*flags, env=None, check=True):
    """Run `airstack up --dry-run <flags>`; return (exit_code, stdout+stderr, config_dict)."""
    # Scrub AUTONOMY_ROLE from the invoking shell by default: it was removed
    # (preflight hard-errors on it) and must only be set by tests that pin
    # exactly that error.
    full_env = {**os.environ, "AUTONOMY_ROLE": "", **(env or {})}
    result = subprocess.run(
        [AIRSTACK, "up", "--config-only", *flags],
        capture_output=True, text=True, cwd=str(REPO), env=full_env, timeout=120,
    )
    out = result.stdout + result.stderr
    cfg = {}
    in_cfg = False
    for line in out.splitlines():
        line = line.strip()
        if line == CONFIG_BEGIN:
            in_cfg = True
            continue
        if line == CONFIG_END:
            in_cfg = False
            continue
        if in_cfg and "=" in line:
            key, _, value = line.partition("=")
            cfg[key] = value
    if check:
        assert result.returncode == 0, f"dry-run failed unexpectedly:\n{out}"
        assert cfg, f"no effective-config block in output:\n{out}"
    return result.returncode, out, cfg


def test_sim_airsim_derives_profile_and_urdf():
    _, _, cfg = run_up_dry("--sim", "airsim")
    assert "ms-airsim" in cfg["COMPOSE_PROFILES"].split(",")
    assert "isaac-sim" not in cfg["COMPOSE_PROFILES"]
    assert cfg["URDF_FILE"].endswith("iris_stereo.ms-airsim.urdf")


def test_sim_isaac_derives_profile_and_urdf():
    _, _, cfg = run_up_dry("--sim", "isaac")
    assert "isaac-sim" in cfg["COMPOSE_PROFILES"].split(",")
    assert "ms-airsim" not in cfg["COMPOSE_PROFILES"]
    assert cfg["URDF_FILE"].endswith("iris_with_sensors.pegasus.robot.urdf")


def test_sim_preserves_non_sim_profiles():
    """--sim swaps only the simulator profile; 'desktop' etc. survive."""
    _, _, cfg = run_up_dry("--sim", "airsim")
    assert "desktop" in cfg["COMPOSE_PROFILES"].split(",")


def test_robots_selects_multi_script_on_isaac():
    _, _, cfg = run_up_dry("--sim", "isaac", "--robots", "3")
    assert cfg["NUM_ROBOTS"] == "3"
    assert cfg["ISAAC_SIM_SCRIPT_NAME"] == "example_multi_px4_pegasus_launch_script.py"


def test_robots_1_selects_single_script_even_if_env_says_multi():
    _, _, cfg = run_up_dry(
        "--sim", "isaac", "--robots", "1",
        env={"ISAAC_SIM_SCRIPT_NAME": "example_multi_px4_pegasus_launch_script.py"},
    )
    assert cfg["ISAAC_SIM_SCRIPT_NAME"] == "example_one_px4_pegasus_launch_script.py"


def test_robots_never_overrides_custom_script():
    code, out, cfg = run_up_dry(
        "--sim", "isaac", "--robots", "2",
        env={"ISAAC_SIM_SCRIPT_NAME": "my_custom_scene.py"},
    )
    assert cfg["ISAAC_SIM_SCRIPT_NAME"] == "my_custom_scene.py"
    assert "custom" in out.lower() or "my_custom_scene.py" in out  # warns, keeps


def test_num_robots_single_script_mismatch_is_fatal():
    """NUM_ROBOTS>1 with the single-drone script spawns 1 drone silently — hard error."""
    code, out, _ = run_up_dry(
        env={
            "NUM_ROBOTS": "3",
            "COMPOSE_PROFILES": "desktop,isaac-sim",
            "ISAAC_SIM_SCRIPT_NAME": "example_one_px4_pegasus_launch_script.py",
        },
        check=False,
    )
    assert code != 0
    assert "ISAAC_SIM_SCRIPT_NAME" in out or "--robots" in out


def test_one_sim_guard_sees_env_file_overrides():
    """--env-file overrides/ms-airsim.env swaps the profile; must NOT trip the
    two-sims guard against .env's isaac-sim (the historical bypass bug)."""
    code, out, cfg = run_up_dry("--env-file", "overrides/ms-airsim.env")
    assert code == 0, out
    assert "ms-airsim" in cfg["COMPOSE_PROFILES"]
    assert "isaac-sim" not in cfg["COMPOSE_PROFILES"]


def test_two_sim_profiles_is_fatal():
    code, out, _ = run_up_dry(
        env={"COMPOSE_PROFILES": "desktop,isaac-sim,ms-airsim"}, check=False,
    )
    assert code != 0
    assert "one simulator" in out.lower()


def test_headless_and_play_flags():
    _, _, cfg = run_up_dry("--sim", "isaac", "--headless", "--no-play")
    assert cfg["ISAAC_SIM_HEADLESS"] == "true"
    assert cfg["MS_AIRSIM_HEADLESS"] == "true"
    assert cfg["PLAY_SIM_ON_START"] == "false"


def test_no_autolaunch_flag():
    _, _, cfg = run_up_dry("--sim", "isaac", "--no-autolaunch")
    assert cfg["AUTOLAUNCH"] == "false"


def test_flagless_dry_run_reflects_env_defaults():
    """No flags → today's behavior: .env values pass through untouched."""
    _, _, cfg = run_up_dry()
    env_profiles = None
    for line in (REPO / ".env").read_text().splitlines():
        if line.startswith("COMPOSE_PROFILES="):
            env_profiles = line.split("=", 1)[1].split("#")[0].strip().strip('"')
    assert env_profiles is not None
    assert cfg["COMPOSE_PROFILES"] == env_profiles


def test_effective_config_dump_written():
    if not os.access(REPO, os.W_OK):
        pytest.skip("checkout mounted read-only (tests container) — dump is best-effort")
    runs_dir = REPO / ".airstack" / "runs"
    before = {
        path: path.stat().st_mtime_ns
        for path in runs_dir.glob("*/effective_config.env")
    } if runs_dir.exists() else {}
    run_up_dry("--sim", "isaac")
    after = list(runs_dir.glob("*/effective_config.env"))
    changed = [
        path for path in after
        if path not in before or path.stat().st_mtime_ns != before[path]
    ]
    assert changed, "config-only did not write effective_config.env under .airstack/runs/"
    content = max(changed, key=lambda p: p.stat().st_mtime_ns).read_text()
    assert "COMPOSE_PROFILES=" in content


def test_invalid_sim_is_fatal():
    code, out, _ = run_up_dry("--sim", "gazebo", check=False)
    assert code != 0
    assert "gazebo" in out


# ── --stack dispatch (RFC #379 §3, P5-E1) ──────────────────────────────────

def test_stack_flag_exports_container_paths():
    """--stack validates host-side but exports the CONTAINER path (stacks/ is
    bind-mounted at /root/AirStack/stacks)."""
    _, _, cfg = run_up_dry("--sim", "isaac", "--stack", "full_default")
    assert cfg["AIRSTACK_STACK_DIR"] == "/root/AirStack/stacks/full_default"
    assert cfg["AIRSTACK_STACK_ENTRY"] == "stack"


def test_stack_split_entry_form():
    """--stack <name>:<entry> selects launch/<entry>.launch.xml (reserved for
    split stacks; the default entry file also resolves through it)."""
    _, _, cfg = run_up_dry("--sim", "isaac", "--stack", "full_default:stack")
    assert cfg["AIRSTACK_STACK_DIR"] == "/root/AirStack/stacks/full_default"
    assert cfg["AIRSTACK_STACK_ENTRY"] == "stack"


def test_unknown_stack_is_fatal():
    code, out, _ = run_up_dry("--stack", "no_such_stack", check=False)
    assert code != 0
    assert "no_such_stack" in out
    assert "full_default" in out  # error lists the available stacks


def test_stack_missing_entry_is_fatal():
    code, out, _ = run_up_dry("--stack", "full_default:onboard", check=False)
    assert code != 0
    assert "onboard.launch.xml" in out


def test_no_stack_defaults_to_full_default():
    """Stacks are the only dispatch: no --stack (and no stack env) → the
    effective config names the trunk reference stack full_default."""
    _, _, cfg = run_up_dry(
        "--sim", "isaac",
        # Scrub any stack vars inherited from the invoking shell.
        env={"AIRSTACK_STACK_DIR": "", "AIRSTACK_STACK_ENTRY": ""},
    )
    assert cfg["AIRSTACK_STACK_DIR"] == "/root/AirStack/stacks/full_default"
    assert cfg["AIRSTACK_STACK_ENTRY"] == "stack"


def test_autonomy_role_set_is_fatal():
    """AUTONOMY_ROLE was removed — an explicitly set value (env / --env-file /
    .env) hard-fails preflight with the removal message."""
    code, out, _ = run_up_dry(
        "--sim", "isaac",
        env={"AUTONOMY_ROLE": "full", "AIRSTACK_STACK_DIR": ""},
        check=False,
    )
    assert code != 0
    assert "AUTONOMY_ROLE was removed" in out
    assert "--stack" in out


def test_empty_autonomy_role_does_not_trip_removal_error():
    """Only an explicitly SET value trips the removal error — an empty/unset
    AUTONOMY_ROLE must pass."""
    code, out, _ = run_up_dry(
        "--sim", "isaac",
        env={"AUTONOMY_ROLE": "", "AIRSTACK_STACK_DIR": ""},
    )
    assert code == 0
    assert "AUTONOMY_ROLE was removed" not in out


def test_autonomy_role_fatal_even_with_stack_selected():
    """The removal error is unconditional: a stale AUTONOMY_ROLE next to a
    valid --stack still fails (no silent 'stack wins' anymore)."""
    code, out, _ = run_up_dry(
        "--sim", "isaac", "--stack", "full_default",
        env={"AUTONOMY_ROLE": "full"},
        check=False,
    )
    assert code != 0
    assert "AUTONOMY_ROLE was removed" in out


# ── stack module-pin reconciliation (RFC #379 §3) ───────────────────────────
# `airstack up` reads the selected stack's modules.repos and adds/syncs missing
# pins before launch. Under --dry-run / --config-only it must only REPORT —
# never touch modules.repos, clone, or build — so a module-pinned default stack
# stays testable without network access.

def _pinned_modules(stack):
    import yaml
    data = yaml.safe_load((REPO / "stacks" / stack / "modules.repos").read_text())
    return {n: str(e["version"]) for n, e in (data.get("repositories") or {}).items()}


def test_default_stack_pins_a_module():
    """The no-stack default pins the MIGHTY planner module — the reason the
    reconcile step exists at all."""
    assert "asm_mighty" in _pinned_modules("full_default")


@pytest.mark.parametrize("stack", ["full_default", "full_droan_cpu"])
def test_dry_run_reports_stack_pins_without_touching_the_checkout(stack):
    repos = REPO / "modules.repos"
    before = repos.read_text() if repos.exists() else None
    pins = _pinned_modules(stack)
    assert pins, f"{stack} pins no modules — pick a module-pinned stack"
    _, out, _ = run_up_dry("--sim", "isaac", "--stack", stack)
    for name, version in pins.items():
        assert f"pins module {name} @ {version}" in out, (
            f"dry-run did not report {stack}'s pin of {name}@{version}:\n{out}"
        )
    # every pin is reported with its status; none of them may act under dry-run
    assert ("(skipped: dry-run)" in out or "keeping the checkout's pin" in out
            or "in sync" in out), out
    assert "adding to modules.repos" not in out and "Composing module dependency layers" not in out
    after = repos.read_text() if repos.exists() else None
    assert after == before, "dry-run modified modules.repos"


def test_stack_module_sync_can_be_disabled():
    _, out, _ = run_up_dry(
        "--sim", "isaac", "--stack", "full_default",
        env={"AIRSTACK_NO_STACK_MODULE_SYNC": "1"},
    )
    assert "pins module" not in out


# ── override-file golden equivalence (RFC #380 P6, deliverable 8) ───────────
# overrides/*.env select sims/hardware, not topology — they must keep passing
# `up --dry-run` unchanged as the fleet/stack machinery lands on top of them.

def test_override_ms_airsim_env_still_derives_expected_config():
    code, out, cfg = run_up_dry(
        "--env-file", "overrides/ms-airsim.env",
        # Scrub stack/fleet vars a developer shell might carry.
        env={"AIRSTACK_STACK_DIR": "", "FLEET_CONFIG_FILE": ""},
    )
    assert code == 0, out
    profiles = cfg["COMPOSE_PROFILES"].split(",")
    assert "ms-airsim" in profiles and "desktop" in profiles
    assert "isaac-sim" not in profiles
    assert cfg["URDF_FILE"].endswith("iris_stereo.ms-airsim.urdf")
    # a sim override selects no stack of its own → the full_default default
    assert cfg["AIRSTACK_STACK_DIR"] == "/root/AirStack/stacks/full_default"
    # sim/hardware override files never opt into fleets on their own
    assert "FLEET_CONFIG_FILE" not in cfg


def test_override_l4t_px4_realrobot_env_still_derives_expected_config():
    code, out, cfg = run_up_dry(
        "--env-file", "overrides/l4t-px4-realrobot.env",
        # Scrub stack/fleet vars a developer shell might carry.
        env={"AIRSTACK_STACK_DIR": "", "FLEET_CONFIG_FILE": ""},
    )
    assert code == 0, out
    assert cfg["COMPOSE_PROFILES"] == "l4t"
    assert cfg["NUM_ROBOTS"] == "1"
    assert cfg["URDF_FILE"].endswith("iris_with_sensors.pegasus.robot.urdf")
    assert "FLEET_CONFIG_FILE" not in cfg
    # the override file is stack-form now (AUTONOMY_ROLE was removed): it
    # pins the full stack explicitly and must not draw the removal error
    assert cfg["AIRSTACK_STACK_DIR"] == "/root/AirStack/stacks/full_default"
    assert "AUTONOMY_ROLE was removed" not in out


# ── Project AirSim (--sim projectairsim, --physics) ───────────────────────────

@pytest.mark.parametrize("alias", ["projectairsim", "pas", "project-airsim"])
def test_sim_projectairsim_derives_profile_and_urdf(alias):
    _, out, cfg = run_up_dry("--sim", alias)
    profiles = cfg["COMPOSE_PROFILES"].split(",")
    assert "project-airsim" in profiles and "desktop" in profiles
    assert "ms-airsim" not in profiles and "isaac-sim" not in profiles
    assert cfg["URDF_FILE"].endswith("iris_stereo_lidar.project-airsim.urdf")
    # Its keys appear only when it is the selected simulator.
    assert "PROJECT_AIRSIM_HEADLESS" in cfg
    assert "project-airsim: env=blocks physics=fast-physics" in out


def test_projectairsim_keys_absent_for_other_sims():
    """The other simulators' effective config stays byte-identical."""
    for sim in ("airsim", "isaac"):
        _, _, cfg = run_up_dry("--sim", sim)
        assert not any(k.startswith("PROJECT_AIRSIM_") for k in cfg), sim


def test_physics_flag_exports_and_requires_projectairsim():
    _, _, cfg = run_up_dry("--sim", "projectairsim", "--physics", "jsbsim")
    assert cfg["PROJECT_AIRSIM_PHYSICS"] == "jsbsim"
    code, out, _ = run_up_dry("--sim", "isaac", "--physics", "jsbsim", check=False)
    assert code != 0 and "--physics selects Project AirSim" in out
    code, out, _ = run_up_dry("--sim", "projectairsim", "--physics", "bullet", check=False)
    assert code != 0 and "Unknown --physics 'bullet'" in out


def test_headless_covers_projectairsim():
    _, _, cfg = run_up_dry("--sim", "projectairsim", "--headless")
    assert cfg["PROJECT_AIRSIM_HEADLESS"] == "true"


def test_projectairsim_scene_maps_to_env_key():
    _, _, cfg = run_up_dry("--sim", "projectairsim", "--scene", "neighborhood",
                           env={"AIRSTACK_ASSUME_YES": "1"})
    assert cfg["PROJECT_AIRSIM_ENV"] == "neighborhood"
    code, out, _ = run_up_dry("--sim", "projectairsim", "--scene", "hospital", check=False)
    assert code != 0 and "not available for Project AirSim" in out


def test_public_projectairsim_scene_maps_to_packaged_environment():
    _, _, cfg = run_up_dry("--sim", "projectairsim", "--scene", "retro-neighborhood")
    assert cfg["PROJECT_AIRSIM_ENV"] == "retro-neighborhood"
    fetch = REPO / "simulation/project-airsim/assets/envs/fetch_env.sh"
    assert subprocess.check_output(["bash", fetch, "--name", "retro-neighborhood"],
                                   text=True).strip() == "airlab/Neighborhood"
    assert subprocess.check_output(["bash", fetch, "--name", "neighborhood"],
                                   text=True).strip() == "Neighborhood"


def test_projectairsim_env_file_override():
    _, _, cfg = run_up_dry("--env-file", "overrides/project-airsim.env")
    assert "project-airsim" in cfg["COMPOSE_PROFILES"].split(",")
    assert cfg["URDF_FILE"].endswith("iris_stereo_lidar.project-airsim.urdf")


def test_two_sim_profiles_rejected_including_projectairsim():
    code, out, _ = run_up_dry(env={"COMPOSE_PROFILES": "desktop,ms-airsim,project-airsim"},
                              check=False)
    assert code != 0 and "Only one simulator profile" in out
