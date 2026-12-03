# Copyright (c) 2026 Carnegie Mellon University
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Fleet API assignments and offboard Compose launchers, without a simulator."""

import json
import os
import subprocess
import sys

import pytest
import yaml

from harness.discovery import repo_path

pytestmark = pytest.mark.unit
ROOT = repo_path()
COMPOSE = "tests/fixtures/offboard/compose.yaml"


@pytest.fixture
def fleet():
    return {
        "defaults": {"vehicle": "quad_default", "stack": "stacks/full_default"},
        "robots": {
            "robot_1": {"offboard_endpoints": {"DETECTOR_URL": "one", "VLM_URL": "shared"}},
            "robot_2": {"offboard_endpoints": {"DETECTOR_URL": "two", "VLM_URL": "shared"}},
            "robot_3": {},
        },
        "offboard_compute": {
            "workers": {
                "one": {"host": "box-a", "compose": COMPOSE, "ports": {"OFFBOARD_API_PORT": 8200}},
                "two": {"host": "box-b", "compose": COMPOSE, "ports": {"OFFBOARD_API_PORT": 8200}},
                "extra": {"host": "box-a", "compose": COMPOSE, "ports": {"OFFBOARD_API_PORT": 8201}},
            },
            "endpoints": {
                "one": {"url": "http://box-a:8200/detect", "worker": "one"},
                "two": {"url": "http://box-b:8200/detect", "worker": "two"},
                "shared": {"url": "https://models.example/v1"},
            },
        },
    }


def write_fleet(tmp_path, fleet):
    path = tmp_path / "mixed-offboard.yaml"
    path.write_text(yaml.safe_dump(fleet, sort_keys=False), encoding="utf-8")
    return path


def run(*args, env=None, check=True):
    return subprocess.run(args, cwd=ROOT, env=env, text=True, capture_output=True,
                          timeout=30, check=check)


def resolve(path, *args, check=True):
    return run(sys.executable, ROOT / "tools/fleet/resolve_fleet.py", path,
               "--project-root", ROOT, *args, check=check)


def test_shared_and_dedicated_endpoints(fleet, tmp_path):
    path = write_fleet(tmp_path, fleet)
    assert "homogeneous fleet" in resolve(path, "--validate").stdout
    robots = json.loads(resolve(path, "--json").stdout)["robots"]
    assert [robot["offboard_env"] for robot in robots] == [
        {"DETECTOR_URL": "http://box-a:8200/detect", "VLM_URL": "https://models.example/v1"},
        {"DETECTOR_URL": "http://box-b:8200/detect", "VLM_URL": "https://models.example/v1"},
        {},
    ]
    # Replica identity and explicit identity (used by split tenants) agree.
    for flags in (("--name", "airstack-robot-desktop-2"), ("--robot", "robot_2")):
        exports = resolve(path, *flags, "--offboard-env").stdout
        assert exports.splitlines() == [
            "export DETECTOR_URL=http://box-b:8200/detect",
            "export VLM_URL=https://models.example/v1",
        ]
    assert "export DETECTOR_URL=http://box-a:8200/detect" in resolve(path, "--index", "1").stdout
    assert not resolve(path, "--robot", "robot_3", "--offboard-env").stdout


def test_plan_generates_host_launchers_and_skips_disabled_workers(fleet, tmp_path):
    fleet["offboard_compute"]["workers"]["two"]["enabled"] = False
    fleet["offboard_compute"]["workers"]["extra"]["env_file"] = "config/local/extra settings.env"
    path = write_fleet(tmp_path, fleet)
    output = tmp_path / "launchers"
    result = run(ROOT / "airstack.sh", "offboard-compute", "plan", "--fleet", path, "--output", output)
    assert "robot_2 DETECTOR_URL=<disabled>" in result.stdout
    assert "robot_2 VLM_URL=https://models.example/v1" in result.stdout
    assert resolve(path, "--robot", "robot_2", "--offboard-env").stdout.splitlines()[0] == (
        "export DETECTOR_URL=''"
    )
    assert sorted(p.name for p in output.iterdir()) == ["box-a.sh"]

    # Observe Compose's real argv and environment boundary with a fake Docker CLI.
    docker = tmp_path / "docker"
    docker.write_text(
        '#!/bin/bash\nprintf "%s|" "${COMPOSE_PROFILES-unset}" "$OFFBOARD_API_PORT" "$@"\n'
        'printf "\\n"\n'
    )
    docker.chmod(0o755)
    launcher = output / "box-a.sh"
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}",
           "OFFBOARD_API_PORT": "9999", "COMPOSE_PROFILES": "offboard",
           "AIRSTACK_OFFBOARD_ROOT": str(ROOT)}
    invocations = run(launcher, "up", "-d", env=env)
    assert invocations.stdout.splitlines() == [
        f"unset|8201|compose|--project-name|airstack-offboard-mixed-offboard--extra|"
        f"--env-file|config/local/extra settings.env|-f|{COMPOSE}|up|-d|",
        f"unset|8200|compose|--project-name|airstack-offboard-mixed-offboard--one|"
        f"--env-file|/dev/null|-f|{COMPOSE}|up|-d|",
    ]
    chosen = run(launcher, "--worker", "one", "down", env=env)
    assert chosen.stdout.splitlines() == [
        f"unset|8200|compose|--project-name|airstack-offboard-mixed-offboard--one|"
        f"--env-file|/dev/null|-f|{COMPOSE}|down|",
    ]
    missing = run(launcher, "--worker", "two", "down", env=env, check=False)
    assert missing.returncode == 1 and "Unknown worker" in missing.stderr
    assert not missing.stdout
    retry = run(ROOT / "airstack.sh", "offboard-compute", "plan", "--fleet", path, "--output", output,
                check=False)
    assert retry.returncode != 0


def test_run_selects_local_host_and_worker(fleet, tmp_path):
    # A deployment checkout can contain just the selected host's Compose files.
    fleet["offboard_compute"]["workers"]["two"]["compose"] = "other-host/compose.yaml"
    docker = tmp_path / "docker"
    docker.write_text('#!/bin/bash\nprintf "%s\\n" "${COMPOSE_PROFILES-unset}" "$@"\n')
    docker.chmod(0o755)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}",
           "COMPOSE_PROFILES": "desktop_split"}
    path = write_fleet(tmp_path, fleet)
    command = (ROOT / "airstack.sh", "offboard-compute", "run", "--fleet", path, "--host", "box-a")
    result = run(*command, "--worker", "one", "--", "up", "-d", env=env)
    assert result.stdout.splitlines() == [
        "unset", "compose", "--project-name", "airstack-offboard-mixed-offboard--one",
        "--env-file", "/dev/null", "-f", COMPOSE, "up", "-d",
    ]
    all_workers = run(*command, "--", "ps", env=env)
    assert all_workers.stdout.count("airstack-offboard-mixed-offboard--") == 2
    wrong_host = run(*command, "--worker", "two", "--", "up", "-d", env=env, check=False)
    assert wrong_host.returncode == 1
    assert "no enabled worker 'two' on host 'box-a'" in wrong_host.stderr
    assert not wrong_host.stdout


@pytest.mark.parametrize("issue, message", [
    ("duplicate-port", "port 8200 is claimed"),
    ("unknown-endpoint", "references unknown endpoint"),
    ("unknown-worker", "references unknown worker"),
    ("invalid-env", "variables ending in _URL"),
    ("invalid-url", "must be an HTTP(S) URL"),
    ("invalid-path", "file path relative to the checkout"),
    ("invalid-flag", "enabled must be true or false"),
])
def test_invalid_fleet_fails_validation(fleet, tmp_path, issue, message):
    workers = fleet["offboard_compute"]["workers"]
    endpoints = fleet["offboard_compute"]["endpoints"]
    bindings = fleet["robots"]["robot_1"]["offboard_endpoints"]
    if issue == "duplicate-port":
        workers["two"]["host"] = "box-a"
    elif issue == "unknown-endpoint":
        bindings["DETECTOR_URL"] = "missing"
    elif issue == "unknown-worker":
        endpoints["one"]["worker"] = "missing"
    elif issue == "invalid-env":
        bindings["PATH"] = "one"
    elif issue == "invalid-url":
        endpoints["one"]["url"] = "https://user:token@example.com/"
    elif issue == "invalid-path":
        workers["one"]["compose"] = "../compose.yaml"
    else:
        workers["one"]["enabled"] = "false"
    result = resolve(write_fleet(tmp_path, fleet), "--validate", check=False)
    assert result.returncode == 1
    assert message in result.stderr


def test_existing_api_needs_no_worker(fleet, tmp_path):
    fleet["offboard_compute"]["workers"].clear()
    for name in ("one", "two"):
        del fleet["offboard_compute"]["endpoints"][name]
    for key in ("robot_1", "robot_2"):
        del fleet["robots"][key]["offboard_endpoints"]["DETECTOR_URL"]
    path = write_fleet(tmp_path, fleet)
    output = tmp_path / "launchers"
    result = run(ROOT / "airstack.sh", "offboard-compute", "plan", "--fleet", path, "--output", output)
    assert "robot_1 VLM_URL=https://models.example/v1" in result.stdout
    assert "No managed offboard workers" in result.stdout
    assert not output.exists()


def test_shell_exports_preserve_url_as_data(fleet, tmp_path):
    url = "https://models.example/?model=$(false)&label='literal'"
    fleet["offboard_compute"]["endpoints"]["shared"]["url"] = url
    path = write_fleet(tmp_path, fleet)
    exports = resolve(path, "--robot", "robot_1", "--offboard-env").stdout
    result = run("bash", "-ec", exports + 'printf "%s" "$VLM_URL"')
    assert result.stdout == url


@pytest.mark.parametrize("preset", [False, True], ids=["replica", "split-tenant"])
def test_robot_shell_exports_assigned_endpoints(fleet, tmp_path, preset):
    checkout = tmp_path / "AirStack"
    fleet_dir = checkout / "config" / "fleets"
    fleet_dir.mkdir(parents=True)
    (checkout / "config" / "vehicles").symlink_to(ROOT / "config" / "vehicles")
    for directory in ("tools", "stacks"):
        (checkout / directory).symlink_to(ROOT / directory)
    fleet_file = write_fleet(fleet_dir, fleet)
    env = {**os.environ, "HOME": str(tmp_path), "FLEET_CONFIG_FILE": str(fleet_file),
           "ROBOT_NAME": "robot_2" if preset else "", "ROBOT_NAME_SOURCE": "hostname"}
    result = run("bash", "-c", '''
        hostname() { echo robot-2; }
        source robot/docker/.bashrc
        python3 -c 'import os; print(os.environ["DETECTOR_URL"]); print(os.environ["VLM_URL"])'
        ''', env=env)
    assert result.stdout.splitlines()[-2:] == [
        "http://box-b:8200/detect", "https://models.example/v1",
    ]
