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
