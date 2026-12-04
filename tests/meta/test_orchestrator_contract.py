# Copyright (c) 2026 Carnegie Mellon University
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Contract tests for the CI orchestrator (.github/orchestrator/orchestrator.py).

The orchestrator mints a GitHub JIT runner registration per queued job and
submits one OSMO worker for it. Contracts pinned here, each from a CI outage:

- **Rate-limit backoff** — a 429, or a 403 GitHub marks as rate limiting, pauses
  every GitHub call instead of retrying the next queued job straight away
  (retrying kept GitHub's secondary limit tripped). A plain 403 ("no access")
  still raises HTTPError and pauses nothing.
- **No leaked registrations** — when the OSMO submit fails after the mint, the
  registration is deleted (leaked registrations filled GitHub's 10,000-runner
  cap).
- **Dead workers free their slot** — a worker that ended while its job is still
  queued (GitHub rejected its runner version) gives its slot back and its
  registration is deleted, instead of holding the slot for max_job_minutes.
- **One runner version** — every file that names the default actions/runner
  version names the same one.

No network, no OSMO: GitHub calls and OSMO CLI methods are monkeypatched.
"""
from __future__ import annotations

import importlib.util
import json
import re
import sys
from pathlib import Path

import pytest
import requests

REPO = Path(__file__).resolve().parents[2]
ORCH_DIR = REPO / ".github" / "orchestrator"

pytestmark = pytest.mark.unit


def _load_orchestrator():
    spec = importlib.util.spec_from_file_location(
        "airstack_ci_orchestrator", ORCH_DIR / "orchestrator.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses resolve their module here
    spec.loader.exec_module(module)
    return module


orch = _load_orchestrator()


def _response(status: int, body: str = "", headers: dict | None = None):
    r = requests.Response()
    r.status_code = status
    r._content = body.encode()
    r.headers.update(headers or {})
    r.url = "https://api.github.com/x"
    return r


@pytest.fixture
def orchestrator(tmp_path, monkeypatch):
    monkeypatch.setattr(orch.Orchestrator, "_login", lambda self: True)
    config = {
        "osmo_url": "https://osmo.invalid",
        "pool": "ci",
        "runner_image": "registry.invalid/runner:1",
        "repos": ["org/repo"],
        "runner_labels": ["self-hosted", "airstack-ephemeral"],
        "max_concurrent": 3,
    }
    o = orch.Orchestrator(
        config, "pat", str(tmp_path / "state.json"),
        str(ORCH_DIR / "runner-workflow.yaml.j2"),
    )
    o.deleted = []
    monkeypatch.setattr(
        orch, "delete_runner",
        lambda repo, pat, runner_id=None, runner_name=None:
            o.deleted.append((runner_id, runner_name)) or True,
    )
    monkeypatch.setattr(o, "cancel_workflow", lambda wid: None)
    monkeypatch.setattr(o, "list_runner_workflows", lambda: [])
    return o


def _queued(n: int) -> list[dict]:
    return [
        {"job_id": str(100 + i), "run_id": i, "name": f"job{i}",
         "labels": ["self-hosted", "airstack-ephemeral"]}
        for i in range(n)
    ]


def _state(o) -> dict:
    return json.loads(Path(o.state_path).read_text())


# ── rate-limit classification ────────────────────────────────────────────────

def test_429_and_rate_limit_403_raise_rate_limited_with_wait():
    with pytest.raises(orch.GitHubRateLimited) as e:
        orch._check_response(_response(429, headers={"Retry-After": "42"}))
    assert e.value.retry_after_s == 42

    with pytest.raises(orch.GitHubRateLimited) as e:
        orch._check_response(_response(
            403, '{"message": "API rate limit exceeded for user ID 1."}'
        ))
    assert e.value.retry_after_s is None  # caller applies its own backoff


def test_plain_403_is_an_http_error_not_a_rate_limit():
    with pytest.raises(requests.HTTPError):
        orch._check_response(_response(
            403, '{"message": "Resource not accessible by personal access token"}'
        ))


# ── spawn ────────────────────────────────────────────────────────────────────

def test_spawn_stops_at_first_rate_limit_and_pauses_github_calls(
    orchestrator, monkeypatch,
):
    finds, mints = [], []
    monkeypatch.setattr(orch, "find_queued_jobs",
                        lambda *a: finds.append(1) or _queued(3))

    def mint(*a, **k):
        mints.append(1)
        raise orch.GitHubRateLimited(None, "403 rate limit")
    monkeypatch.setattr(orch, "mint_jit_config", mint)

    orchestrator.spawn_once()
    assert len(mints) == 1, "kept minting for other jobs after a rate limit"
    assert orchestrator._gh_backing_off()

    orchestrator.spawn_once()
    assert len(finds) == 1, "called GitHub again while backing off"


def test_backoff_doubles_without_retry_after_and_is_capped(orchestrator):
    waits = []
    for _ in range(6):
        orchestrator._note_rate_limit(orch.GitHubRateLimited(None, "x"))
        waits.append(orchestrator._gh_backoff_s)
    assert waits == [60, 120, 240, 480, 900, 900]


def test_submit_failure_deletes_the_minted_registration(orchestrator, monkeypatch):
    monkeypatch.setattr(orch, "find_queued_jobs", lambda *a: _queued(1))
    monkeypatch.setattr(orch, "mint_jit_config", lambda *a, **k: (42, "jit"))

    def submit(path):
        raise RuntimeError("osmo workflow submit failed")
    monkeypatch.setattr(orchestrator, "submit_workflow", submit)

    orchestrator.spawn_once()
    assert [rid for rid, _ in orchestrator.deleted] == [42]
    assert not Path(orchestrator.state_path).exists() or not _state(orchestrator)["jobs"]


def test_successful_spawn_records_runner_id(orchestrator, monkeypatch):
    monkeypatch.setattr(orch, "find_queued_jobs", lambda *a: _queued(1))
    monkeypatch.setattr(orch, "mint_jit_config", lambda *a, **k: (42, "jit"))
    monkeypatch.setattr(orchestrator, "submit_workflow",
                        lambda path: ("uuid-1", "gha-runner-100-1"))

    orchestrator.spawn_once()
    entry = _state(orchestrator)["jobs"]["100"]
    assert entry["runner_id"] == 42 and entry["workflow_id"] == "uuid-1"
    assert orchestrator.deleted == []


# ── reap ─────────────────────────────────────────────────────────────────────

def _track(o, job_id="100", runner_id=42):
    orch.save_state(o.state_path, {"jobs": {job_id: {
        "repo": "org/repo", "run_id": 1, "workflow_id": "uuid-1",
        "workflow_name": "gha-runner-100-1", "runner_name": "gha-runner-100-1",
        "runner_id": runner_id, "submitted_at": orch.now_utc_iso(), "name": "j",
    }}})


@pytest.mark.parametrize("wf_status", ["COMPLETED", "FAILED_START_ERROR"])
def test_dead_worker_for_still_queued_job_frees_its_slot(
    orchestrator, monkeypatch, wf_status,
):
    _track(orchestrator)
    monkeypatch.setattr(orch, "get_job_status", lambda *a: {"status": "queued"})
    monkeypatch.setattr(orchestrator, "query_status", lambda wid: wf_status)

    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.deleted == [(42, "gha-runner-100-1")]


@pytest.mark.parametrize("wf_status", ["PENDING", "RUNNING", None])
def test_live_or_unknown_worker_keeps_its_slot(orchestrator, monkeypatch, wf_status):
    _track(orchestrator)
    monkeypatch.setattr(orch, "get_job_status", lambda *a: {"status": "queued"})
    monkeypatch.setattr(orchestrator, "query_status", lambda wid: wf_status)

    orchestrator.reap_once()
    assert list(_state(orchestrator)["jobs"]) == ["100"]
    assert orchestrator.deleted == []


@pytest.mark.parametrize("job", [
    {"status": "completed", "conclusion": "cancelled", "runner_name": None},
    {"status": "completed", "conclusion": "success", "runner_name": "gha-runner-999-1"},
    None,  # job purged
], ids=["cancelled-before-pickup", "taken-by-another-runner", "purged"])
def test_finished_job_not_run_by_its_worker_deletes_the_registration(
    orchestrator, monkeypatch, job,
):
    _track(orchestrator)
    monkeypatch.setattr(orch, "get_job_status", lambda *a: job)
    monkeypatch.setattr(orchestrator, "query_status", lambda wid: "COMPLETED")

    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.deleted == [(42, "gha-runner-100-1")]


def test_finished_job_run_by_its_own_worker_skips_the_delete(
    orchestrator, monkeypatch,
):
    # The ephemeral runner deregistered itself; no GitHub call is needed.
    _track(orchestrator)
    monkeypatch.setattr(orch, "get_job_status", lambda *a: {
        "status": "completed", "conclusion": "success",
        "runner_name": "gha-runner-100-1",
    })
    monkeypatch.setattr(orchestrator, "query_status", lambda wid: "COMPLETED")

    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.deleted == []


_TAKEN_BY_OTHER = {"status": "completed", "conclusion": "success",
                   "runner_name": "gha-runner-999-1"}


def _live_worker_for_finished_job(o, monkeypatch, get_runner):
    """Job 100 finished on another runner; its own worker is still RUNNING."""
    _track(o)
    o.events = []
    monkeypatch.setattr(orch, "get_job_status", lambda *a: _TAKEN_BY_OTHER)
    monkeypatch.setattr(o, "query_status", lambda wid: "RUNNING")
    monkeypatch.setattr(orch, "get_runner", get_runner)
    monkeypatch.setattr(o, "cancel_workflow", lambda wid: o.events.append("cancel"))
    monkeypatch.setattr(
        orch, "delete_runner",
        lambda *a, **k: o.events.append("delete") or True,
    )


def test_worker_running_another_job_is_left_to_finish(orchestrator, monkeypatch):
    _live_worker_for_finished_job(
        orchestrator, monkeypatch, lambda *a: {"name": "gha-runner-100-1", "busy": True},
    )

    orchestrator.reap_once()
    orchestrator.reap_once()
    assert orchestrator.events == []  # not cancelled, registration kept
    entry = _state(orchestrator)["jobs"]["100"]
    assert entry["running_other_job"] is True

    # Once that other job ends, the worker exits and the slot is freed.
    monkeypatch.setattr(orchestrator, "query_status", lambda wid: "COMPLETED")
    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.events == ["delete"]  # best effort; 404 in practice


@pytest.mark.parametrize("runner", [{"busy": False}, None], ids=["idle", "gone"])
def test_idle_worker_for_finished_job_is_deregistered_then_cancelled(
    orchestrator, monkeypatch, runner,
):
    _live_worker_for_finished_job(orchestrator, monkeypatch, lambda *a: runner)

    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.events == ["delete", "cancel"]


def test_unknown_runner_state_keeps_the_worker(orchestrator, monkeypatch):
    def broken(*a):
        raise RuntimeError("502 Bad Gateway")
    _live_worker_for_finished_job(orchestrator, monkeypatch, broken)

    orchestrator.reap_once()
    assert list(_state(orchestrator)["jobs"]) == ["100"]
    assert orchestrator.events == []


def test_rate_limited_runner_lookup_keeps_the_worker_and_backs_off(
    orchestrator, monkeypatch,
):
    def limited(*a):
        raise orch.GitHubRateLimited(30, "429")
    _live_worker_for_finished_job(orchestrator, monkeypatch, limited)

    orchestrator.reap_once()
    assert list(_state(orchestrator)["jobs"]) == ["100"]
    assert orchestrator.events == []
    assert orchestrator._gh_backing_off()


def test_live_worker_that_ran_its_job_is_cancelled_without_a_lookup(
    orchestrator, monkeypatch,
):
    def no_lookup(*a):
        raise AssertionError("get_runner must not be called")
    _live_worker_for_finished_job(orchestrator, monkeypatch, no_lookup)
    monkeypatch.setattr(orch, "get_job_status", lambda *a: {
        "status": "completed", "runner_name": "gha-runner-100-1",
    })

    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.events == ["cancel"]


def test_force_reaped_worker_deletes_its_registration(orchestrator, monkeypatch):
    _track(orchestrator)
    state = _state(orchestrator)
    state["jobs"]["100"]["submitted_at"] = "2020-01-01T00:00:00+00:00"
    orch.save_state(orchestrator.state_path, state)
    monkeypatch.setattr(orch, "get_job_status", lambda *a: {"status": "in_progress"})
    monkeypatch.setattr(orchestrator, "query_status", lambda wid: "RUNNING")

    orchestrator.reap_once()
    assert _state(orchestrator)["jobs"] == {}
    assert orchestrator.deleted == [(42, "gha-runner-100-1")]


def test_reap_stops_on_rate_limit_and_keeps_state(orchestrator, monkeypatch):
    _track(orchestrator)

    def limited(*a):
        raise orch.GitHubRateLimited(30, "429")
    monkeypatch.setattr(orch, "get_job_status", limited)

    orchestrator.reap_once()
    assert list(_state(orchestrator)["jobs"]) == ["100"]
    assert orchestrator._gh_backing_off()


# ── runner version ───────────────────────────────────────────────────────────

def test_default_runner_version_is_the_same_everywhere():
    sources = [
        ("runner.Dockerfile", r"^ARG RUNNER_VERSION=(\S+)"),
        ("build-and-push.sh", r'RUNNER_VERSION="\$\{RUNNER_VERSION:-([^}]+)\}"'),
        ("build-runner-on-osmo.yaml", r'RUNNER_VERSION: "([^"]+)"'),
        ("config.example.yaml", r"^runner_image: .*airstack-ci-runner:([^\"\s]+)"),
        ("config.example.yaml", r'^runner_version: "([^"]+)"'),
    ]
    found = {}
    for name, pattern in sources:
        m = re.search(pattern, (ORCH_DIR / name).read_text(), re.MULTILINE)
        assert m, f"no runner version found in {name} ({pattern})"
        found[f"{name}: {pattern}"] = m.group(1)
    assert len(set(found.values())) == 1, found


# ── runner profiles ──────────────────────────────────────────────────────────
#
# Image builds need no GPU, so a `build` profile (own labels, own platform and
# resources, own slots) lets docker-build run without waiting for, or taking,
# a GPU worker's slot.

BASE_CONFIG = {
    "runner_labels": ["self-hosted", "airstack-ephemeral"],
    "runner_image": "registry.invalid/runner:1",
    "platform": "default", "cpu": 8, "gpu": 1, "memory": "32Gi",
    "storage": "300Gi", "max_concurrent": 3,
}
BUILD_LABELS = ["self-hosted", "airstack-ephemeral-build"]


def test_without_runner_profiles_there_is_one_default_profile():
    (p,) = orch.build_profiles(BASE_CONFIG)
    assert (p.name, p.platform, p.gpu, p.max_concurrent) == ("default", "default", 1, 3)


def test_extra_profile_inherits_top_level_keys_and_defaults_to_one_slot():
    profiles = orch.build_profiles({**BASE_CONFIG, "runner_profiles": {
        "build": {"runner_labels": BUILD_LABELS, "platform": "a100", "gpu": 0},
    }})
    build = profiles[1]
    assert (build.platform, build.gpu, build.cpu, build.max_concurrent) == ("a100", 0, 8, 1)
    assert build.runner_image == BASE_CONFIG["runner_image"]


@pytest.mark.parametrize("profiles, error", [
    ({"build": {"platform": "a100"}}, "runner_labels is required"),
    ({"build": {"runner_labels": BUILD_LABELS, "gpus": 0}}, "unknown keys"),
    ({"default": {"runner_labels": BUILD_LABELS}}, "top-level profile"),
    ({"dup": {"runner_labels": list(reversed(BASE_CONFIG["runner_labels"]))}},
     "same labels"),
])
def test_invalid_profiles_are_rejected(profiles, error):
    with pytest.raises(ValueError, match=error):
        orch.build_profiles({**BASE_CONFIG, "runner_profiles": profiles})


def test_jobs_go_to_the_most_specific_matching_profile():
    profiles = orch.build_profiles({**BASE_CONFIG, "runner_profiles": {
        "build": {"runner_labels": BUILD_LABELS},
        "gpu-big": {"runner_labels": [*BASE_CONFIG["runner_labels"], "big"]},
    }})
    def pick(labels):
        profile = orch.profile_for(profiles, labels)
        return profile.name if profile else None
    assert pick(["self-hosted", "airstack-ephemeral"]) == "default"
    assert pick(BUILD_LABELS) == "build"
    assert pick(["self-hosted", "airstack-ephemeral", "big"]) == "gpu-big"
    assert pick(["self-hosted", "linux"]) is None


@pytest.fixture
def two_profile_orchestrator(tmp_path, monkeypatch):
    monkeypatch.setattr(orch.Orchestrator, "_login", lambda self: True)
    config = {
        **BASE_CONFIG, "osmo_url": "https://osmo.invalid", "pool": "ci",
        "repos": ["org/repo"], "max_concurrent": 1,
        "runner_profiles": {"build": {
            "runner_labels": BUILD_LABELS, "platform": "a100", "gpu": 0,
            "max_concurrent": 1,
        }},
    }
    o = orch.Orchestrator(config, "pat", str(tmp_path / "state.json"),
                          str(ORCH_DIR / "runner-workflow.yaml.j2"))
    o.rendered, o.minted_labels = {}, {}

    def mint(repo, name, labels, pat):
        o.minted_labels[name] = labels
        return 7, "jit"
    monkeypatch.setattr(orch, "mint_jit_config", mint)
    monkeypatch.setattr(o, "_write_temp_workflow",
                        lambda name, content: o.rendered.__setitem__(name, content) or name)
    monkeypatch.setattr(o, "submit_workflow", lambda path: (f"uuid-{path}", path))
    monkeypatch.setattr(orch.os, "remove", lambda path: None)
    return o


def test_build_job_gets_build_worker_even_when_gpu_slots_are_full(
    two_profile_orchestrator, monkeypatch,
):
    o = two_profile_orchestrator
    gpu_jobs = _queued(2)
    build_job = {"job_id": "900", "run_id": 9, "name": "docker-build",
                 "labels": BUILD_LABELS}
    monkeypatch.setattr(orch, "find_queued_jobs", lambda *a: [*gpu_jobs, build_job])

    o.spawn_once()
    jobs = _state(o)["jobs"]
    assert sorted(jobs) == ["100", "900"], "one GPU slot, one build slot"
    assert jobs["900"]["profile"] == "build" and jobs["100"]["profile"] == "default"

    build_wf = o.rendered[jobs["900"]["runner_name"]]
    assert "gpu: 0" in build_wf and "platform: a100" in build_wf
    gpu_wf = o.rendered[jobs["100"]["runner_name"]]
    assert "gpu: 1" in gpu_wf and "platform: default" in gpu_wf
    assert o.minted_labels[jobs["900"]["runner_name"]] == BUILD_LABELS


def test_state_entries_without_a_profile_count_as_default(
    two_profile_orchestrator, monkeypatch,
):
    o = two_profile_orchestrator
    _track(o, job_id="555")  # pre-profiles entry: no "profile" key
    monkeypatch.setattr(orch, "find_queued_jobs", lambda *a: _queued(1))
    o.spawn_once()
    assert sorted(_state(o)["jobs"]) == ["555"], "default slot was already taken"


def test_example_config_has_a_gpu_free_profile_for_docker_build():
    import yaml
    config = yaml.safe_load((ORCH_DIR / "config.example.yaml").read_text())
    profiles = orch.build_profiles(config)
    workflow = yaml.safe_load((REPO / ".github/workflows/docker-build.yml").read_text())
    labels = workflow["jobs"]["docker-build"]["runs-on"]

    profile = orch.profile_for(profiles, labels)
    assert profile is not None and profile.name == "build", labels
    assert int(profile.gpu) == 0
    for wf in ("system-tests.yml",):
        test_labels = yaml.safe_load(
            (REPO / ".github/workflows" / wf).read_text()
        )["jobs"]
        runs_on = [j["runs-on"] for j in test_labels.values()
                   if "self-hosted" in (j.get("runs-on") or [])]
        assert runs_on and all(
            orch.profile_for(profiles, r).name == "default" for r in runs_on
        ), f"{wf} must stay on the GPU profile"
