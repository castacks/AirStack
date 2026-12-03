# Copyright (c) 2026 Carnegie Mellon University
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Fleet API assignments and offboard Compose launchers, without a simulator."""

import json
import os
import socket
import subprocess
import sys

import pytest
import yaml

from harness.discovery import repo_path

pytestmark = pytest.mark.unit
ROOT = repo_path()
COMPOSE = "tests/fixtures/inference_servers/compose.yaml"
STARTER = "config/inference/starter"


@pytest.fixture
def fleet():
    return {
        "defaults": {"vehicle": "quad_default", "stack": "stacks/full_default"},
        "robots": {
            "robot_1": {"api_endpoints": {"DETECTOR_URL": "one", "VLM_URL": "shared"}},
            "robot_2": {"api_endpoints": {"DETECTOR_URL": "two", "VLM_URL": "shared"}},
            "robot_3": {},
        },
        "inference": {
            "servers": {
                "one": {"host": "box-a", "compose": COMPOSE, "ports": {"INFERENCE_PORT": 8200}},
                "two": {"host": "box-b", "compose": COMPOSE, "ports": {"INFERENCE_PORT": 8200}},
                "extra": {"host": "box-a", "compose": COMPOSE, "ports": {"INFERENCE_PORT": 8201}},
            },
            "endpoints": {
                "one": {"url": "http://box-a:8200/detect", "server": "one"},
                "two": {"url": "http://box-b:8200/detect", "server": "two"},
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
    assert [robot["api_env"] for robot in robots] == [
        {"DETECTOR_URL": "http://box-a:8200/detect", "VLM_URL": "https://models.example/v1"},
        {"DETECTOR_URL": "http://box-b:8200/detect", "VLM_URL": "https://models.example/v1"},
        {},
    ]
    # Replica identity and explicit identity (used by split tenants) agree.
    for flags in (("--name", "airstack-robot-desktop-2"), ("--robot", "robot_2")):
        exports = resolve(path, *flags, "--api-env").stdout
        assert exports.splitlines() == [
            "export DETECTOR_URL=http://box-b:8200/detect",
            "export VLM_URL=https://models.example/v1",
        ]
    assert "export DETECTOR_URL=http://box-a:8200/detect" in resolve(path, "--index", "1").stdout
    assert not resolve(path, "--robot", "robot_3", "--api-env").stdout


def test_plan_generates_host_launchers_and_skips_disabled_servers(fleet, tmp_path):
    fleet["inference"]["servers"]["two"]["enabled"] = False
    fleet["inference"]["servers"]["extra"]["env_file"] = "config/local/extra settings.env"
    path = write_fleet(tmp_path, fleet)
    output = tmp_path / "launchers"
    result = run(ROOT / "airstack.sh", "inference", "plan", "--fleet", path, "--output", output)
    assert "robot_2 DETECTOR_URL=<disabled>" in result.stdout
    assert "robot_2 VLM_URL=https://models.example/v1" in result.stdout
    assert resolve(path, "--robot", "robot_2", "--api-env").stdout.splitlines()[0] == (
        "export DETECTOR_URL=''"
    )
    assert sorted(p.name for p in output.iterdir()) == ["box-a.sh"]

    # Observe Compose's real argv and environment boundary with a fake Docker CLI.
    docker = tmp_path / "docker"
    docker.write_text(
        '#!/bin/bash\nprintf "%s|" "${COMPOSE_PROFILES-unset}" "$INFERENCE_PORT" "$@"\n'
        'printf "\\n"\n'
    )
    docker.chmod(0o755)
    launcher = output / "box-a.sh"
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}",
           "INFERENCE_PORT": "9999", "COMPOSE_PROFILES": "offboard",
           "AIRSTACK_INFERENCE_ROOT": str(ROOT)}
    invocations = run(launcher, "up", "-d", env=env)
    assert invocations.stdout.splitlines() == [
        f"unset|8201|compose|--project-name|airstack-offboard-mixed-offboard--extra|"
        f"--env-file|config/local/extra settings.env|-f|{COMPOSE}|up|-d|",
        f"unset|8200|compose|--project-name|airstack-offboard-mixed-offboard--one|"
        f"--env-file|/dev/null|-f|{COMPOSE}|up|-d|",
    ]
    chosen = run(launcher, "--server", "one", "down", env=env)
    assert chosen.stdout.splitlines() == [
        f"unset|8200|compose|--project-name|airstack-offboard-mixed-offboard--one|"
        f"--env-file|/dev/null|-f|{COMPOSE}|down|",
    ]
    missing = run(launcher, "--server", "two", "down", env=env, check=False)
    assert missing.returncode == 1 and "Unknown server" in missing.stderr
    assert not missing.stdout
    retry = run(ROOT / "airstack.sh", "inference", "plan", "--fleet", path, "--output", output,
                check=False)
    assert retry.returncode != 0


def test_run_selects_local_host_and_server(fleet, tmp_path):
    # A deployment checkout can contain just the selected host's Compose files.
    fleet["inference"]["servers"]["two"]["compose"] = "other-host/compose.yaml"
    docker = tmp_path / "docker"
    docker.write_text('#!/bin/bash\nprintf "%s\\n" "${COMPOSE_PROFILES-unset}" "$@"\n')
    docker.chmod(0o755)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}",
           "COMPOSE_PROFILES": "desktop_split"}
    path = write_fleet(tmp_path, fleet)
    command = (ROOT / "airstack.sh", "inference", "run", "--fleet", path, "--host", "box-a")
    result = run(*command, "--server", "one", "--", "up", "-d", env=env)
    assert result.stdout.splitlines() == [
        "unset", "compose", "--project-name", "airstack-offboard-mixed-offboard--one",
        "--env-file", "/dev/null", "-f", COMPOSE, "up", "-d",
    ]
    all_servers = run(*command, "--", "ps", env=env)
    assert all_servers.stdout.count("airstack-offboard-mixed-offboard--") == 2
    wrong_host = run(*command, "--server", "two", "--", "up", "-d", env=env, check=False)
    assert wrong_host.returncode == 1
    assert "no enabled server 'two' on host 'box-a'" in wrong_host.stderr
    assert not wrong_host.stdout


def test_fleet_up_and_down_manage_servers_on_this_host(fleet, tmp_path):
    servers = fleet["inference"]["servers"]
    servers["one"]["host"] = socket.gethostname().split(".")[0].lower()
    servers["extra"]["host"] = servers["one"]["host"]
    servers["extra"]["enabled"] = False
    servers["two"]["compose"] = "only-on-other-host/compose.yaml"
    path = write_fleet(tmp_path, fleet)
    docker = tmp_path / "docker"
    trace = tmp_path / "docker.log"
    docker.write_text('#!/bin/bash\nprintf "%s\\n" "$*" >> "$DOCKER_TRACE"\n')
    docker.chmod(0o755)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}", "DOCKER_TRACE": str(trace),
           "AIRSTACK_SKIP_PREFLIGHT": "1", "AIRSTACK_NO_STACK_MODULE_SYNC": "1",
           "AIRSTACK_NO_IMAGE_BUILD": "1", "AIRSTACK_REGISTRY_CACHE": "",
           "AIRSTACK_INFERENCE_HOST": "", "AUTONOMY_ROLE": ""}
    base = ROOT / "airstack.sh"

    preview = run(base, "up", "--fleet", path, "--sim", "simple", "--config-only", env=env)
    assert "Would start inference server one" in preview.stdout
    assert "--project-name airstack-offboard-" not in (
        trace.read_text() if trace.exists() else ""
    )

    trace.write_text("")
    run(base, "up", "--fleet", path, "--sim", "simple", env=env)
    up = [line for line in trace.read_text().splitlines() if " up " in line]
    assert len(up) == 2
    assert "--project-name airstack-offboard-mixed-offboard--one" in up[0]
    assert " up -d --wait --no-build" in up[0]
    assert f"-f {ROOT / 'docker-compose.yaml'}" in up[1]

    trace.write_text("")
    run(base, "down", "--fleet", path, env=env)
    down = [line for line in trace.read_text().splitlines() if " down" in line]
    assert len(down) == 3
    assert f"-f {ROOT / 'docker-compose.yaml'}" in down[0]
    # A server disabled since the last up still gets stopped.
    assert "--project-name airstack-offboard-mixed-offboard--extra" in down[1]
    assert "--project-name airstack-offboard-mixed-offboard--one" in down[2]

    for action in ("up", "down"):
        trace.write_text("")
        run(base, action, "--fleet", path, "--inference", env=env)
        invocations = trace.read_text()
        assert "--project-name airstack-offboard-mixed-offboard--one" in invocations
        assert f"-f {ROOT / 'docker-compose.yaml'}" not in invocations


def test_image_and_build_servers_generate_docker_config(fleet, tmp_path):
    fleet["inference"] = {
        "servers": {
            "one": {"host": "box-a", "image": "example.test/detector:v1", "port": 8200,
                    "container_port": 8000, "gpu": 0, "command": ["serve", "--model", "test"]},
            "two": {"host": "box-b", "build": STARTER, "port": 8200, "bind": "127.0.0.1"},
        },
        "endpoints": {"shared": {"url": "https://models.example/v1"}},
    }
    path = write_fleet(tmp_path, fleet)
    robots = json.loads(resolve(path, "--json").stdout)["robots"]
    assert [r["api_env"]["DETECTOR_URL"] for r in robots[:2]] == [
        "http://box-a:8200", "http://box-b:8200",
    ]
    docker = tmp_path / "docker"
    docker.write_text("#!/bin/bash\ncat\n")
    docker.chmod(0o755)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"}
    command = (ROOT / "airstack.sh", "inference")
    result = run(*command, "run", "--fleet", path, "--host", "box-a", "--", "config", env=env)
    service = yaml.safe_load(result.stdout)["services"]["inference"]
    assert service["image"] == "example.test/detector:v1"
    assert service["ports"] == [{"target": 8000, "published": "8200", "protocol": "tcp"}]
    assert service["command"] == ["serve", "--model", "test"]
    assert service["deploy"]["resources"]["reservations"]["devices"] == [
        {"driver": "nvidia", "capabilities": ["gpu"], "device_ids": ["0"]},
    ]

    output = tmp_path / "launchers"
    run(*command, "plan", "--fleet", path, "--output", output)
    result = run(output / "box-b.sh", "config", env=env)
    service = yaml.safe_load(result.stdout)["services"]["inference"]
    assert service["build"] == STARTER
    assert service["ports"] == [
        {"target": 8200, "published": "8200", "protocol": "tcp", "host_ip": "127.0.0.1"}
    ]


def test_udp_endpoint_and_tcp_server_can_share_a_port(fleet, tmp_path):
    fleet["inference"] = {
        "servers": {
            "one": {"host": "box-a", "image": "test-http:v1", "port": 8200},
            "two": {"host": "box-a", "image": "test-udp:v1", "port": 8200, "protocol": "udp"},
        },
        "endpoints": {"shared": {"url": "https://models.example/v1"}},
    }
    path = write_fleet(tmp_path, fleet)
    robots = json.loads(resolve(path, "--json").stdout)["robots"]
    assert [r["api_env"]["DETECTOR_URL"] for r in robots[:2]] == [
        "http://box-a:8200", "udp://box-a:8200",
    ]
    docker = tmp_path / "docker"
    docker.write_text("#!/bin/bash\ncat\n")
    docker.chmod(0o755)
    env = {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"}
    result = run(ROOT / "airstack.sh", "inference", "run", "--fleet", path, "--host",
                 "box-a", "--server", "two", "--", "config", env=env)
    assert yaml.safe_load(result.stdout)["services"]["inference"]["ports"] == [
        {"target": 8200, "published": "8200", "protocol": "udp"},
    ]

    fleet["inference"]["endpoints"]["two"] = {"server": "two", "url": "http://box-a:8200"}
    mismatch = resolve(write_fleet(tmp_path, fleet), "--validate", check=False)
    assert mismatch.returncode == 1
    assert "uses http but server 'two' publishes udp" in mismatch.stderr

    del fleet["inference"]["endpoints"]["two"]
    fleet["inference"]["servers"]["one"]["protocol"] = "udp"
    duplicate = resolve(write_fleet(tmp_path, fleet), "--validate", check=False)
    assert duplicate.returncode == 1
    assert "port 8200 is claimed" in duplicate.stderr


def test_implicit_endpoint_can_be_overridden_and_disabled(fleet, tmp_path):
    fleet["inference"]["servers"]["one"] = {"host": "box-a", "image": "detector:v1", "port": 8200}
    fleet["inference"]["endpoints"]["one"] = {"server": "one", "url": "https://detector.local/v1"}
    path = write_fleet(tmp_path, fleet)
    assert "export DETECTOR_URL=https://detector.local/v1" in resolve(
        path, "--robot", "robot_1", "--api-env").stdout

    fleet["inference"]["servers"]["one"]["enabled"] = False
    assert "export DETECTOR_URL=''" in resolve(
        write_fleet(tmp_path, fleet), "--robot", "robot_1", "--api-env").stdout
    del fleet["inference"]["endpoints"]["one"]
    assert "export DETECTOR_URL=''" in resolve(
        write_fleet(tmp_path, fleet), "--robot", "robot_1", "--api-env").stdout


@pytest.mark.parametrize("issue, message", [
    ("duplicate-port", "port 8200 is claimed"),
    ("unknown-endpoint", "references unknown endpoint"),
    ("unknown-server", "references unknown server"),
    ("invalid-env", "variables ending in _URL"),
    ("invalid-url", "must be an HTTP(S) URL"),
    ("invalid-path", "file path relative to the checkout"),
    ("invalid-flag", "enabled must be true or false"),
    ("image-port-conflict", "port 8200 is claimed"),
    ("image-and-build", "set exactly one of image, build, or compose"),
    ("invalid-protocol", "protocol must be tcp or udp"),
    ("missing-udp-port", "udp://host:port"),
])
def test_invalid_fleet_fails_validation(fleet, tmp_path, issue, message):
    servers = fleet["inference"]["servers"]
    endpoints = fleet["inference"]["endpoints"]
    bindings = fleet["robots"]["robot_1"]["api_endpoints"]
    if issue == "duplicate-port":
        servers["two"]["host"] = "box-a"
    elif issue == "unknown-endpoint":
        bindings["DETECTOR_URL"] = "missing"
    elif issue == "unknown-server":
        endpoints["one"]["server"] = "missing"
    elif issue == "invalid-env":
        bindings["PATH"] = "one"
    elif issue == "invalid-url":
        endpoints["one"]["url"] = "https://user:token@example.com/"
    elif issue == "invalid-path":
        servers["one"]["compose"] = "../compose.yaml"
    elif issue == "invalid-flag":
        servers["one"]["enabled"] = "false"
    elif issue == "image-port-conflict":
        servers["two"] = {"host": "box-a", "image": "test:v1", "port": 8200}
    elif issue == "image-and-build":
        servers["one"] = {"host": "box-a", "image": "test:v1", "build": STARTER, "port": 8200}
    elif issue == "invalid-protocol":
        servers["one"] = {"host": "box-a", "image": "test:v1", "port": 8200, "protocol": "sctp"}
    else:
        endpoints["shared"]["url"] = "udp://box-a"
    result = resolve(write_fleet(tmp_path, fleet), "--validate", check=False)
    assert result.returncode == 1
    assert message in result.stderr


def test_existing_api_needs_no_server(fleet, tmp_path):
    fleet["inference"]["servers"].clear()
    for name in ("one", "two"):
        del fleet["inference"]["endpoints"][name]
    for key in ("robot_1", "robot_2"):
        del fleet["robots"][key]["api_endpoints"]["DETECTOR_URL"]
    path = write_fleet(tmp_path, fleet)
    output = tmp_path / "launchers"
    result = run(ROOT / "airstack.sh", "inference", "plan", "--fleet", path, "--output", output)
    assert "robot_1 VLM_URL=https://models.example/v1" in result.stdout
    assert "No managed inference servers" in result.stdout
    assert not output.exists()


def test_shell_exports_preserve_url_as_data(fleet, tmp_path):
    url = "https://models.example/?model=$(false)&label='literal'"
    fleet["inference"]["endpoints"]["shared"]["url"] = url
    path = write_fleet(tmp_path, fleet)
    exports = resolve(path, "--robot", "robot_1", "--api-env").stdout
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
