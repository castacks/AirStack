#!/usr/bin/env python3
"""AirStack CI orchestrator (OSMO backend).

Polls the GitHub API for queued workflow_jobs whose labels match one of this
orchestrator's runner profiles, and submits truly ephemeral OSMO workflows to
execute them. Each workflow runs a single-job GitHub Actions runner in a
privileged container on an OSMO compute pool, shaped by the matching profile
(the default profile is GPU-enabled; e.g. a `build` profile can run image
builds without a GPU). The GitHub PAT never
leaves this orchestrator, and an OSMO service-account token (not a personal
account) is used only to submit / query / cancel workflows.

This is a drop-in replacement for the previous OpenStack-Nova backend: the
GitHub side is unchanged (`runs-on: [self-hosted, airstack-ephemeral]`, the
single-use JIT runner config, the same-repo fork guard). Only the *spawn*
target changed from "create a Nova VM" to "submit an OSMO workflow". The
one-job-per-worker, destroy-after semantics are preserved — when the runner's
`run.sh` exits after a single job, the OSMO task completes and the pod is torn
down.

Two cooperating loops:
  - spawn loop: discover queued jobs, submit one OSMO workflow per job
  - reap loop:  cancel workflows whose jobs have completed, plus stragglers
                older than max_job_minutes and orphans not in state.json

State persists in /var/lib/airstack-orchestrator/state.json so the
orchestrator can survive restarts without leaking workflows.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import requests
import yaml
from jinja2 import Template

DEFAULT_CONFIG_PATH = "/etc/airstack-orchestrator/config.yaml"
DEFAULT_PAT_PATH = "/etc/airstack-orchestrator/github-pat"
DEFAULT_OSMO_TOKEN_PATH = "/etc/airstack-orchestrator/osmo-token"
DEFAULT_STATE_PATH = "/var/lib/airstack-orchestrator/state.json"
DEFAULT_TEMPLATE_PATH = "/opt/airstack-orchestrator/runner-workflow.yaml.j2"

GITHUB_API = "https://api.github.com"

log = logging.getLogger("orchestrator")


# ── file / state helpers ────────────────────────────────────────────────────

def load_yaml(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def load_pat(path: str) -> str:
    with open(path) as f:
        return f.read().strip()


def load_state(path: str) -> dict:
    if not os.path.exists(path):
        return {"jobs": {}}
    with open(path) as f:
        return json.load(f)


def save_state(path: str, state: dict) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(state, f, indent=2, sort_keys=True)
    os.replace(tmp, path)


def now_utc_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def parse_iso(s: str) -> datetime:
    return datetime.fromisoformat(s)


# ── GitHub API ────────────────────────────────────────────────────────────────

# GitHub asks clients hit by a secondary rate limit to wait at least a minute
# and to back off further if they keep getting limited; retrying straight away
# extends the block.
GH_BACKOFF_MIN_S = 60
GH_BACKOFF_MAX_S = 900


class GitHubRateLimited(Exception):
    """GitHub refused a call with 403/429; stop calling for `retry_after_s`."""

    def __init__(self, retry_after_s: float | None, detail: str):
        super().__init__(detail)
        self.retry_after_s = retry_after_s


def _rate_limit_wait_s(r: requests.Response) -> float | None:
    """Wait GitHub asked for, from Retry-After or an exhausted primary limit."""
    retry_after = r.headers.get("Retry-After")
    if retry_after and retry_after.isdigit():
        return float(retry_after)
    if r.headers.get("X-RateLimit-Remaining") == "0":
        reset = r.headers.get("X-RateLimit-Reset")
        if reset and reset.isdigit():
            return max(0.0, int(reset) - time.time()) + 1
    return None


def _is_rate_limited(r: requests.Response) -> bool:
    # A 403 is also "no access" (e.g. the PAT can't see one of `repos:`); only
    # treat it as rate limiting when GitHub says so, so one inaccessible repo
    # doesn't pause the whole orchestrator.
    if r.status_code == 429:
        return True
    if r.status_code != 403:
        return False
    return (
        "Retry-After" in r.headers
        or r.headers.get("X-RateLimit-Remaining") == "0"
        or "rate limit" in r.text.lower()
    )


def _check_response(r: requests.Response) -> None:
    if _is_rate_limited(r):
        detail = r.text[:200].strip()
        raise GitHubRateLimited(
            _rate_limit_wait_s(r),
            f"{r.status_code} {r.url}: {detail}",
        )
    r.raise_for_status()


def _gh_headers(pat: str) -> dict:
    return {
        "Authorization": f"Bearer {pat}",
        "Accept": "application/vnd.github+json",
        "X-GitHub-Api-Version": "2022-11-28",
    }


def gh_request(method: str, path: str, pat: str, **kwargs: Any) -> Any:
    url = f"{GITHUB_API}{path}"
    headers = kwargs.pop("headers", {})
    headers.update(_gh_headers(pat))
    r = requests.request(method, url, headers=headers, timeout=30, **kwargs)
    _check_response(r)
    if not r.text:
        return None
    return r.json()


def find_queued_jobs(
    repo: str, label_sets: list[list[str]], pat: str,
) -> list[dict]:
    """Return queued workflow_jobs whose labels include all of any label set."""
    runs = gh_request(
        "GET", f"/repos/{repo}/actions/runs?status=queued&per_page=20", pat
    )
    wanted = [set(labels) for labels in label_sets]
    matches: list[dict] = []
    for run in runs.get("workflow_runs", []):
        jobs = gh_request("GET", f"/repos/{repo}/actions/runs/{run['id']}/jobs", pat)
        for job in jobs.get("jobs", []):
            if job.get("status") != "queued":
                continue
            job_labels = set(job.get("labels", []))
            if not any(w.issubset(job_labels) for w in wanted):
                continue
            if job.get("runner_id"):
                continue
            matches.append(
                {
                    "job_id": str(job["id"]),
                    "run_id": run["id"],
                    "name": job["name"],
                    "labels": job["labels"],
                }
            )
    return matches


def mint_jit_config(
    repo: str, runner_name: str, runner_labels: list[str], pat: str,
    runner_group_id: int = 1,
) -> tuple[int | None, str]:
    """Register a JIT runner. Returns (runner_id, encoded_jit_config).

    The registration exists from this moment on: whoever mints it must delete
    it if no worker ever runs it (see delete_runner).
    """
    body = {
        "name": runner_name,
        "runner_group_id": runner_group_id,
        "labels": runner_labels,
    }
    resp = gh_request(
        "POST",
        f"/repos/{repo}/actions/runners/generate-jitconfig",
        pat,
        json=body,
    )
    runner_id = (resp.get("runner") or {}).get("id")
    return runner_id, resp["encoded_jit_config"]


def delete_runner(
    repo: str, pat: str, runner_id: int | None = None, runner_name: str | None = None,
) -> bool:
    """Delete a runner registration by id (or by name). True if one was removed.

    Registrations a worker never used stay behind as offline runners; enough of
    them hit GitHub's per-repo runner cap and block every new registration.
    """
    if runner_id is None and runner_name:
        listed = gh_request(
            "GET", f"/repos/{repo}/actions/runners?name={runner_name}", pat
        )
        for runner in (listed or {}).get("runners", []):
            if runner.get("name") == runner_name:
                runner_id = runner.get("id")
                break
    if runner_id is None:
        return False
    r = requests.delete(
        f"{GITHUB_API}/repos/{repo}/actions/runners/{runner_id}",
        headers=_gh_headers(pat), timeout=30,
    )
    if r.status_code == 404:
        return False
    _check_response(r)
    return True


def get_runner(
    repo: str, pat: str, runner_id: int | None = None, runner_name: str | None = None,
) -> dict | None:
    """Return a runner registration by id (or by name), or None if it's gone."""
    if runner_id is None:
        if not runner_name:
            return None
        listed = gh_request(
            "GET", f"/repos/{repo}/actions/runners?name={runner_name}", pat
        )
        for runner in (listed or {}).get("runners", []):
            if runner.get("name") == runner_name:
                return runner
        return None
    r = requests.get(
        f"{GITHUB_API}/repos/{repo}/actions/runners/{runner_id}",
        headers=_gh_headers(pat), timeout=30,
    )
    if r.status_code == 404:
        return None
    _check_response(r)
    return r.json()


def get_job_status(repo: str, job_id: str, pat: str) -> dict | None:
    """Return the job dict, or None if 404 (job purged)."""
    url = f"{GITHUB_API}/repos/{repo}/actions/jobs/{job_id}"
    r = requests.get(url, headers=_gh_headers(pat), timeout=30)
    if r.status_code == 404:
        return None
    _check_response(r)
    return r.json()


# ── OSMO CLI output parsing ───────────────────────────────────────────────────
#
# The exact JSON keys returned by `osmo workflow {submit,query,list}` can vary
# slightly by OSMO release, so these parsers try a set of likely keys and fall
# back to scraping the human-readable text output. Verify the keys against your
# deployed version with `osmo workflow submit --dry-run` / `--format-type json`
# once and simplify if desired.

# Live AirLab OSMO 6.2.x returns workflow_uuid on list/query; submit may use
# workflow_id / id / name. Prefer uuid-like keys before "name" so we don't
# accidentally treat the human workflow name as the id when both are present.
_WF_ID_KEYS = (
    "workflow_uuid", "workflow_id", "workflowId", "id", "uuid", "name", "workflow",
)
_STATUS_KEYS = ("status", "state", "workflow_status", "phase")
_KNOWN_STATUSES = {
    "RUNNING", "PENDING", "WAITING", "COMPLETED", "FAILED",
    "FAILED_EXEC_TIMEOUT", "FAILED_SERVER_ERROR", "FAILED_QUEUE_TIMEOUT",
    "FAILED_SUBMISSION", "FAILED_CANCELED", "FAILED_BACKEND_ERROR",
    "FAILED_IMAGE_PULL", "FAILED_EVICTED", "FAILED_START_ERROR",
    "FAILED_START_TIMEOUT", "FAILED_PREEMPTED",
}
# Non-terminal statuses the orphan sweep considers "still alive".
_ACTIVE_STATUSES = ("RUNNING", "PENDING", "WAITING")


def _loads_or_none(text: str | None) -> Any:
    try:
        return json.loads(text)  # type: ignore[arg-type]
    except (json.JSONDecodeError, TypeError):
        return None


def _first_str(d: dict, keys: tuple[str, ...]) -> str | None:
    for k in keys:
        v = d.get(k)
        if isinstance(v, str) and v:
            return v
    return None


def _extract_workflow_id(stdout: str | None) -> str | None:
    data = _loads_or_none(stdout)
    if isinstance(data, dict):
        wid = _first_str(data, _WF_ID_KEYS)
        if wid:
            return wid
        wf = data.get("workflow")
        if isinstance(wf, dict):
            wid = _first_str(wf, _WF_ID_KEYS)
            if wid:
                return wid
    m = re.search(r"Workflow\s*ID\s*[-:]\s*(\S+)", stdout or "", re.IGNORECASE)
    return m.group(1) if m else None


def _extract_status(stdout: str | None) -> str | None:
    data = _loads_or_none(stdout)
    if isinstance(data, dict):
        st = _first_str(data, _STATUS_KEYS)
        if st:
            return st.upper()
        wf = data.get("workflow")
        if isinstance(wf, dict):
            st = _first_str(wf, _STATUS_KEYS)
            if st:
                return st.upper()
    up = (stdout or "").upper()
    for s in sorted(_KNOWN_STATUSES, key=len, reverse=True):
        if s in up:
            return s
    return None


def _extract_workflow_list(stdout: str | None) -> list[dict]:
    data = _loads_or_none(stdout)
    if isinstance(data, dict):
        for key in ("workflows", "items", "results", "data"):
            if isinstance(data.get(key), list):
                data = data[key]
                break
    items: list[dict] = []
    if isinstance(data, list):
        for entry in data:
            if not isinstance(entry, dict):
                continue
            wid = _first_str(entry, _WF_ID_KEYS)
            name = entry.get("name") if isinstance(entry.get("name"), str) else None
            status = _first_str(entry, _STATUS_KEYS)
            if wid or name:
                items.append(
                    {"id": wid, "name": name,
                     "status": status.upper() if status else None}
                )
    return items


def _is_terminal(status: str | None) -> bool:
    if not status:
        return False
    return status == "COMPLETED" or status.startswith("FAILED")


def _looks_like_auth_error(r: subprocess.CompletedProcess) -> bool:
    blob = f"{r.stdout or ''}\n{r.stderr or ''}".lower()
    markers = ("401", "403", "unauthorized", "forbidden", "expired",
               "not logged in", "please login", "authentication",
               "invalid token", "token is invalid")
    return any(m in blob for m in markers)


def _name_age_minutes(name: str | None) -> float | None:
    """Age in minutes parsed from our `...-<unix_ts>` name suffix, or None.

    OSMO may append its own suffix after the name we submit, so we match the
    first 10+ digit run (the unix timestamp) even when trailing chars follow.
    """
    m = re.search(r"-(\d{10,})(?:\D.*)?$", name or "")
    if not m:
        return None
    try:
        ts = int(m.group(1))
    except ValueError:
        return None
    return (time.time() - ts) / 60.0


# ── runner profiles ──────────────────────────────────────────────────────────

DEFAULT_PROFILE = "default"
_PROFILE_KEYS = (
    "runner_labels", "runner_image", "platform", "cpu", "gpu", "memory",
    "storage", "max_concurrent",
)


@dataclass(frozen=True)
class RunnerProfile:
    """Which jobs a worker shape serves (by labels) and what it requests."""

    name: str
    runner_labels: tuple[str, ...]
    runner_image: str
    platform: str
    cpu: Any
    gpu: Any
    memory: str
    storage: str
    max_concurrent: int


def build_profiles(config: dict) -> list[RunnerProfile]:
    """Default profile from the top-level keys, plus `runner_profiles:` entries.

    Each extra profile must set its own `runner_labels`; every other key falls
    back to the top-level value, and `max_concurrent` to 1. Jobs go to the
    profile whose labels they all carry, the most specific one when several do.
    """
    base = {
        "runner_labels": config["runner_labels"],
        "runner_image": config["runner_image"],
        "platform": config.get("platform", "") or "",
        "cpu": config.get("cpu", 8),
        "gpu": config.get("gpu", 1),
        "memory": config.get("memory", "32Gi"),
        "storage": config.get("storage", "300Gi"),
        "max_concurrent": int(config.get("max_concurrent", 3)),
    }
    specs = [(DEFAULT_PROFILE, base)]
    for name, spec in (config.get("runner_profiles") or {}).items():
        spec = spec or {}
        unknown = set(spec) - set(_PROFILE_KEYS)
        if unknown:
            raise ValueError(f"runner_profiles.{name}: unknown keys {sorted(unknown)}")
        if name == DEFAULT_PROFILE:
            raise ValueError("runner_profiles: 'default' is the top-level profile")
        if not spec.get("runner_labels"):
            raise ValueError(f"runner_profiles.{name}: runner_labels is required")
        specs.append((name, {**base, "max_concurrent": 1, **spec}))

    profiles = [
        RunnerProfile(
            name=name,
            runner_labels=tuple(s["runner_labels"]),
            runner_image=s["runner_image"],
            platform=s["platform"] or "",
            cpu=s["cpu"], gpu=s["gpu"], memory=s["memory"], storage=s["storage"],
            max_concurrent=int(s["max_concurrent"]),
        )
        for name, s in specs
    ]
    seen: dict[frozenset, str] = {}
    for prof in profiles:
        key = frozenset(prof.runner_labels)
        if key in seen:
            raise ValueError(
                f"runner profiles {seen[key]!r} and {prof.name!r} have the same labels"
            )
        seen[key] = prof.name
    return profiles


def profile_for(profiles: list[RunnerProfile], job_labels: list[str]) -> RunnerProfile | None:
    """The most specific profile whose labels the job carries, or None."""
    have = set(job_labels)
    matching = [p for p in profiles if set(p.runner_labels) <= have]
    return max(matching, key=lambda p: len(p.runner_labels), default=None)


# ── orchestrator ──────────────────────────────────────────────────────────────

class Orchestrator:
    def __init__(self, config: dict, pat: str, state_path: str, template_path: str):
        self.config = config
        self.pat = pat
        self.state_path = state_path
        self.template_path = template_path

        # OSMO target.
        self.osmo_bin = config.get("osmo_bin", "osmo")
        self.osmo_url = config["osmo_url"]
        self.token_file = config.get("osmo_token_file", DEFAULT_OSMO_TOKEN_PATH)
        self.pool = config["pool"]
        self.platform = config.get("platform", "") or ""
        self.priority = str(config.get("priority", "NORMAL")).upper()

        # Runner task shape.
        self.runner_image = config["runner_image"]
        self.cpu = config.get("cpu", 8)
        self.gpu = config.get("gpu", 1)
        self.memory = config.get("memory", "32Gi")
        self.storage = config.get("storage", "300Gi")
        self.privileged = bool(config.get("privileged", True))
        self.host_network = bool(config.get("host_network", False))

        # GitHub. `repos:` (list) is the primary key; the legacy singular
        # `repo:` is still accepted. Every listed repo is polled for queued
        # jobs and must be visible to the PAT with admin (JIT runner) rights
        # — trunk plus the asm_* module repos calling the reusable workflow.
        repos = config.get("repos") or config.get("repo")
        if isinstance(repos, str):
            repos = [repos]
        if not repos:
            raise KeyError("config needs `repos:` (list) or legacy `repo:`")
        self.repos: list[str] = list(repos)
        self.runner_labels = config["runner_labels"]
        # Worker shapes keyed by runner labels; the top-level keys above are
        # the default profile.
        self.profiles = build_profiles(config)

        # Limits / timing.
        self.max_concurrent = int(config.get("max_concurrent", 3))
        self.max_job_minutes = int(config.get("max_job_minutes", 2880))
        self.spawn_interval = int(config.get("spawn_poll_interval_s", 15))
        self.reap_interval = int(config.get("reap_poll_interval_s", 30))
        self.submit_timeout = int(config.get("submit_timeout_s", 180))
        self.workflow_prefix = config.get("workflow_name_prefix", "gha-runner-")

        self.stop_evt = threading.Event()

        # GitHub rate-limit backoff (monotonic deadline + last wait, which
        # doubles while GitHub keeps refusing).
        self._gh_backoff_until = 0.0
        self._gh_backoff_s = 0.0

        # Establish the OSMO session up-front for early feedback; individual
        # commands re-login on demand if the session lapses.
        self._login()

    def stop(self, *_: Any) -> None:
        log.info("stop signal received; draining loops")
        self.stop_evt.set()

    # ── GitHub rate limiting ─────────────────────────────────────────────────

    def _gh_backing_off(self) -> bool:
        return time.monotonic() < self._gh_backoff_until

    def _note_rate_limit(self, e: GitHubRateLimited) -> None:
        """Pause all GitHub calls. Retrying while limited extends the block."""
        if e.retry_after_s is not None:
            wait = max(e.retry_after_s, 1.0)
        else:
            wait = min(max(GH_BACKOFF_MIN_S, self._gh_backoff_s * 2), GH_BACKOFF_MAX_S)
        self._gh_backoff_s = wait
        self._gh_backoff_until = time.monotonic() + wait
        log.warning("GitHub refused a call (%s); pausing GitHub calls for %.0fs",
                    e, wait)

    def _discard_registration(
        self, repo: str, runner_id: int | None, runner_name: str | None,
    ) -> None:
        """Best-effort delete of a runner registration no worker will use."""
        try:
            if delete_runner(repo, self.pat, runner_id, runner_name):
                log.info("deleted unused runner registration %s",
                         runner_name or runner_id)
        except GitHubRateLimited as e:
            self._note_rate_limit(e)
            log.warning("left runner registration %s behind (rate limited)",
                        runner_name or runner_id)
        except Exception as e:  # noqa: BLE001
            log.warning("could not delete runner registration %s: %s",
                        runner_name or runner_id, e)

    def _runner_busy(self, repo: str, entry: dict) -> bool | None:
        """Whether this worker's runner is running a job; None if unknown."""
        try:
            runner = get_runner(
                repo, self.pat, entry.get("runner_id"), entry.get("runner_name"),
            )
        except GitHubRateLimited as e:
            self._note_rate_limit(e)
            return None
        except Exception as e:  # noqa: BLE001
            log.warning("get_runner(%s) failed: %s", entry.get("runner_name"), e)
            return None
        return bool(runner and runner.get("busy"))

    # ── OSMO CLI plumbing ────────────────────────────────────────────────────

    def _run_osmo(self, args: list[str], timeout: int) -> subprocess.CompletedProcess:
        return subprocess.run(
            [self.osmo_bin, *args],
            capture_output=True, text=True, timeout=timeout,
        )

    def _login(self) -> bool:
        try:
            r = self._run_osmo(
                ["login", self.osmo_url, "--method", "token",
                 "--token-file", self.token_file],
                timeout=60,
            )
        except Exception as e:  # noqa: BLE001 - startup best-effort
            log.warning("osmo login raised: %s", e)
            return False
        if r.returncode != 0:
            log.warning(
                "osmo login failed (rc=%d): %s",
                r.returncode, (r.stderr or r.stdout).strip(),
            )
            return False
        log.info("osmo login succeeded (url=%s, token_file=%s)",
                 self.osmo_url, self.token_file)
        return True

    def _osmo(self, args: list[str], timeout: int,
              relogin: bool = True) -> subprocess.CompletedProcess:
        """Run an osmo CLI command, re-logging-in once on an auth failure."""
        r = self._run_osmo(args, timeout=timeout)
        if r.returncode != 0 and relogin and _looks_like_auth_error(r):
            log.info("osmo command hit an auth error; re-logging in and retrying")
            if self._login():
                r = self._run_osmo(args, timeout=timeout)
        return r

    def submit_workflow(self, workflow_file: str) -> tuple[str, str]:
        """Submit a workflow. Returns (workflow_id, live_name).

        AirLab OSMO 6.2 submit JSON is typically only {name, overview, logs}
        (no uuid), and the service may append a numeric suffix to the name
        (e.g. ``...-1``). We immediately query to resolve uuid + live name so
        state/reap stay consistent with ``workflow list`` (``workflow_uuid``).
        """
        args = ["workflow", "submit", workflow_file, "--pool", self.pool,
                "--priority", self.priority, "--format-type", "json"]
        r = self._osmo(args, timeout=self.submit_timeout)
        if r.returncode != 0:
            raise RuntimeError(
                f"osmo workflow submit failed (rc={r.returncode}): "
                f"{(r.stderr or r.stdout).strip()}"
            )
        submitted_name = _extract_workflow_id(r.stdout) or _extract_workflow_id(r.stderr)
        if not submitted_name:
            raise RuntimeError(
                "could not parse workflow id/name from submit output: "
                f"{(r.stdout or '').strip()[:500]}"
            )
        live_name, uuid = submitted_name, None
        q = self._osmo(
            ["workflow", "query", submitted_name, "--format-type", "json"],
            timeout=60,
        )
        if q.returncode == 0:
            data = _loads_or_none(q.stdout) or _loads_or_none(q.stderr)
            if isinstance(data, dict):
                if isinstance(data.get("name"), str) and data["name"]:
                    live_name = data["name"]
                for k in ("uuid", "workflow_uuid", "workflow_id", "id"):
                    v = data.get(k)
                    if isinstance(v, str) and v:
                        uuid = v
                        break
        return (uuid or live_name), live_name

    def query_status(self, workflow_id: str) -> str | None:
        r = self._osmo(
            ["workflow", "query", workflow_id, "--format-type", "json"],
            timeout=60,
        )
        if r.returncode != 0:
            log.debug("osmo workflow query %s failed: %s",
                      workflow_id, (r.stderr or r.stdout).strip())
            return None
        return _extract_status(r.stdout) or _extract_status(r.stderr)

    def cancel_workflow(self, workflow_id: str) -> None:
        r = self._osmo(
            ["workflow", "cancel", workflow_id, "--force",
             "--message", "orchestrator reap", "--format-type", "json"],
            timeout=60,
        )
        if r.returncode != 0:
            log.warning("osmo workflow cancel %s failed (rc=%d): %s",
                        workflow_id, r.returncode, (r.stderr or r.stdout).strip())

    def list_runner_workflows(self) -> list[dict]:
        """Active workflows (RUNNING/PENDING/WAITING) named with our prefix."""
        r = self._osmo(
            ["workflow", "list", "--name", self.workflow_prefix,
             "--pool", self.pool, "--count", "100",
             "--status", *_ACTIVE_STATUSES, "--format-type", "json"],
            timeout=60,
        )
        if r.returncode != 0:
            log.warning("osmo workflow list failed: %s",
                        (r.stderr or r.stdout).strip())
            return []
        return _extract_workflow_list(r.stdout)

    # ── workflow rendering ───────────────────────────────────────────────────

    def render_workflow(
        self, workflow_name: str, encoded_jit_config: str,
        profile: RunnerProfile | None = None,
    ) -> str:
        profile = profile or self.profiles[0]
        with open(self.template_path) as f:
            tmpl = Template(f.read())
        return tmpl.render(
            workflow_name=workflow_name,
            runner_image=profile.runner_image,
            cpu=profile.cpu,
            gpu=profile.gpu,
            memory=profile.memory,
            storage=profile.storage,
            platform=profile.platform,
            privileged="true" if self.privileged else "false",
            host_network="true" if self.host_network else "false",
            encoded_jit_config=encoded_jit_config,
            runner_labels=list(profile.runner_labels),
        )

    def _write_temp_workflow(self, name: str, content: str) -> str:
        fd, path = tempfile.mkstemp(prefix=f"{name}-", suffix=".yaml")
        with os.fdopen(fd, "w") as f:
            f.write(content)
        return path

    # ── loops ────────────────────────────────────────────────────────────────

    def spawn_once(self) -> None:
        if self._gh_backing_off():
            return
        state = load_state(self.state_path)
        # Slots are per profile: build workers never take a GPU worker's slot.
        active = {p.name: 0 for p in self.profiles}
        for entry in state["jobs"].values():
            name = entry.get("profile", DEFAULT_PROFILE)
            active[name] = active.get(name, 0) + 1
        if all(active[p.name] >= p.max_concurrent for p in self.profiles):
            return
        label_sets = [list(p.runner_labels) for p in self.profiles]
        queued: list[tuple[str, dict]] = []
        for repo in self.repos:
            try:
                queued.extend(
                    (repo, j)
                    for j in find_queued_jobs(repo, label_sets, self.pat)
                )
            except GitHubRateLimited as e:
                self._note_rate_limit(e)
                return
            except Exception as e:  # noqa: BLE001
                log.warning("find_queued_jobs(%s) failed: %s", repo, e)
        self._gh_backoff_s = 0.0

        for repo, job in queued:
            job_id = job["job_id"]
            if job_id in state["jobs"]:
                continue
            profile = profile_for(self.profiles, job["labels"])
            if profile is None or active[profile.name] >= profile.max_concurrent:
                continue

            ts = int(time.time())
            # OSMO workflow name doubles as the JIT runner registration name.
            workflow_name = f"{self.workflow_prefix}{job_id}-{ts}"
            tmp_path: str | None = None
            runner_id: int | None = None
            minted = False
            try:
                runner_id, jit = mint_jit_config(
                    repo, workflow_name, list(profile.runner_labels), self.pat
                )
                minted = True
                workflow_yaml = self.render_workflow(workflow_name, jit, profile)
                tmp_path = self._write_temp_workflow(workflow_name, workflow_yaml)
                workflow_id, live_name = self.submit_workflow(tmp_path)
            except GitHubRateLimited as e:
                # Only the mint calls GitHub, so nothing was registered.
                self._note_rate_limit(e)
                break
            except Exception as e:  # noqa: BLE001
                log.exception("submit failed for job %s: %s", job_id, e)
                if minted:
                    self._discard_registration(repo, runner_id, workflow_name)
                continue
            finally:
                if tmp_path:
                    try:
                        os.remove(tmp_path)
                    except OSError:
                        pass

            state["jobs"][job_id] = {
                "repo": repo,
                "run_id": job["run_id"],
                "workflow_id": workflow_id,
                "workflow_name": live_name,
                "runner_name": workflow_name,
                "runner_id": runner_id,
                "profile": profile.name,
                "submitted_at": now_utc_iso(),
                "name": job["name"],
            }
            save_state(self.state_path, state)
            active[profile.name] += 1
            log.info(
                "submitted workflow %s for job %s (%s, profile %s)",
                workflow_id, job_id, job["name"], profile.name,
            )

    def reap_once(self) -> None:
        state = load_state(self.state_path)
        now = datetime.now(timezone.utc)

        # 1. Cancel workflows for completed / purged jobs.
        for job_id in list(state["jobs"].keys()):
            if self._gh_backing_off():
                break
            entry = state["jobs"][job_id]
            wid = entry["workflow_id"]
            # Entries written before multi-repo support carry no repo field;
            # they can only have come from the first (primary) repo.
            entry_repo = entry.get("repo", self.repos[0])
            try:
                job = get_job_status(entry_repo, job_id, self.pat)
            except GitHubRateLimited as e:
                self._note_rate_limit(e)
                break
            except Exception as e:  # noqa: BLE001
                log.warning("get_job_status(%s) failed: %s", job_id, e)
                continue

            if job is None or job.get("status") == "completed":
                # A runner that ran this job deregistered itself and exits on
                # its own. Otherwise the job ended (e.g. was cancelled) before
                # this worker took it, or another runner took it, and this
                # worker may be idle or running a different job with the same
                # labels.
                ran_it = (job is not None
                          and job.get("runner_name") == entry.get("runner_name"))
                status = self.query_status(wid)
                live = not _is_terminal(status)
                if live and not ran_it:
                    busy = self._runner_busy(entry_repo, entry)
                    if busy is None:
                        continue  # unknown: decide on the next pass
                    if busy:
                        # Cancelling would kill the other job. Keep the slot
                        # until the worker exits after that job.
                        if not entry.get("running_other_job"):
                            log.info(
                                "worker %s for job %s is running another job; "
                                "leaving it to finish", wid, job_id,
                            )
                            entry["running_other_job"] = True
                        continue
                if not ran_it:
                    # Delete before cancelling, so an idle runner can't take a
                    # job in between.
                    self._discard_registration(
                        entry_repo, entry.get("runner_id"), entry.get("runner_name"),
                    )
                if live:
                    log.info("reaping workflow %s (job %s done, wf status=%s)",
                             wid, job_id, status)
                    self.cancel_workflow(wid)
                else:
                    log.info("workflow %s already terminal (%s) for job %s",
                             wid, status, job_id)
                del state["jobs"][job_id]
                continue

            # 1b. Worker gone but the job is still queued: the runner died
            #     before taking a job (e.g. GitHub rejected its runner version)
            #     or took a different job with the same labels. Free the slot
            #     so spawn_once submits a new worker, and drop the unused
            #     registration. Without this the slot stays held until
            #     max_job_minutes and enough of them stop all spawning.
            if job.get("status") == "queued":
                status = self.query_status(wid)
                if _is_terminal(status):
                    log.warning(
                        "worker %s for job %s ended (%s) while the job is still "
                        "queued; freeing its slot to resubmit. Worker log: "
                        "`osmo workflow logs %s`",
                        entry.get("workflow_name", wid), job_id, status,
                        entry.get("workflow_name", wid),
                    )
                    self._discard_registration(
                        entry_repo, entry.get("runner_id"), entry.get("runner_name"),
                    )
                    del state["jobs"][job_id]
                    continue

            # 2. Force-reap stragglers older than max_job_minutes.
            age_min = (now - parse_iso(entry["submitted_at"])).total_seconds() / 60.0
            if age_min > self.max_job_minutes:
                log.warning(
                    "force-reaping workflow %s (job %s age %.1fm > %dm)",
                    wid, job_id, age_min, self.max_job_minutes,
                )
                self.cancel_workflow(wid)
                self._discard_registration(
                    entry_repo, entry.get("runner_id"), entry.get("runner_name"),
                )
                del state["jobs"][job_id]

        save_state(self.state_path, state)

        # 3. Orphan sweep: our-named workflows still active but absent from
        #    state (catches state.json wipes and crashes between submit and
        #    save_state). Skip very fresh ones so we don't race our own submit.
        try:
            listed = self.list_runner_workflows()
        except Exception as e:  # noqa: BLE001
            log.warning("list_runner_workflows failed: %s", e)
            return
        tracked_ids = {e["workflow_id"] for e in state["jobs"].values()}
        tracked_names = {e["workflow_name"] for e in state["jobs"].values()}
        for wf in listed:
            wid, wname = wf.get("id"), wf.get("name")
            if (wid and wid in tracked_ids) or (wname and wname in tracked_names):
                continue
            age = _name_age_minutes(wname)
            if age is not None and age < 2:
                continue
            target = wid or wname
            if not target:
                continue
            log.warning("orphan-reaping workflow %s (not in state)", target)
            self.cancel_workflow(target)

    def run(self) -> None:
        log.info(
            "orchestrator started (OSMO backend): repos=%s pool=%s priority=%s",
            self.repos, self.pool, self.priority,
        )
        for p in self.profiles:
            log.info(
                "profile %s: labels=%s platform=%s cpu=%s gpu=%s max_concurrent=%d",
                p.name, list(p.runner_labels), p.platform or "(pool default)",
                p.cpu, p.gpu, p.max_concurrent,
            )
        last_spawn = 0.0
        last_reap = 0.0
        while not self.stop_evt.is_set():
            now = time.monotonic()
            if now - last_spawn >= self.spawn_interval:
                try:
                    self.spawn_once()
                except Exception:  # noqa: BLE001
                    log.exception("spawn loop iteration failed")
                last_spawn = now
            if now - last_reap >= self.reap_interval:
                try:
                    self.reap_once()
                except Exception:  # noqa: BLE001
                    log.exception("reap loop iteration failed")
                last_reap = now
            self.stop_evt.wait(timeout=1.0)
        log.info("orchestrator stopped")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--pat", default=DEFAULT_PAT_PATH)
    parser.add_argument("--state", default=DEFAULT_STATE_PATH)
    parser.add_argument("--template", default=DEFAULT_TEMPLATE_PATH)
    parser.add_argument("--log-level", default="INFO")
    args = parser.parse_args()

    logging.basicConfig(
        level=getattr(logging, args.log_level.upper()),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stdout,
    )

    config = load_yaml(args.config)
    pat = load_pat(args.pat)

    orch = Orchestrator(config, pat, args.state, args.template)
    signal.signal(signal.SIGINT, orch.stop)
    signal.signal(signal.SIGTERM, orch.stop)
    orch.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
