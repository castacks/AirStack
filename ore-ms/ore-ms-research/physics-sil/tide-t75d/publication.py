"""Bind the guarded native-step interface to the frozen T75A publisher."""
from dataclasses import asdict
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from guards import EXPORTER, require, sha


class Publication:
    """The solver adapter supplies current fields and complete checkpoint state."""

    def __init__(self, root, scratch, state_at_step, scalar_at_step, guard=None):
        path = Path(__file__).resolve().parents[1]/"tide-t75a"/"live_export.py"
        require(sha(path) == EXPORTER, "unverified T75A publisher")
        spec = spec_from_file_location("t76_frozen_live_export", path)
        self.export = module_from_spec(spec)
        spec.loader.exec_module(self.export)
        self.root = root
        self.scratch = scratch
        self.state_at_step = state_at_step
        self.scalar_at_step = scalar_at_step
        self.cursor = dict(seen=0, accepted=0, rejected=0)
        self.latest = None
        self.guard = guard

    def persist(self, row, event):
        diagnostic = asdict(row) | {"step": row.number, "previous_t": row.t-row.dt}
        self.scratch.before_write(16_384)
        if event is None:
            self.export.commit_step(self.root, diagnostic, self.cursor)
            return None
        require(event["accepted"] and event["index"] == self.cursor["seen"], "out-of-order frame")
        self.scratch.before_write(68_000_000)
        theta = self.scalar_at_step(row.number)
        frame = self.export.scalar_frame(theta, (256,)*3, row.t, event["index"])
        cursor = {**self.cursor, "seen": self.cursor["seen"]+1, "accepted": self.cursor["accepted"]+1}
        opportunity = dict(target_index=event["index"], target=event["target"], accepted=True)
        receipt = self.export.commit_step(self.root, diagnostic, cursor, frame, opportunity)
        self.cursor = cursor
        blob = receipt["opportunity"]
        size = (self.root/blob["file"]).stat().st_size
        require(size <= 68_000_000, "published frame exceeds locked size")
        checkpoint_digest = None
        if event["checkpoint"]:
            self.scratch.before_write(1_000_000_000)
            state = self.state_at_step(row.number)
            require({"u_hat", "theta_hat", "ou_hat", "ou_rng", "torch_rng",
                     "cuda_rng", "numpy_rng", "python_rng", "config", "controller",
                     "last_umax", "last_eps_inj", "schedule", "ou_freeze"} <= set(state),
                    "incomplete native checkpoint state")
            state = state | dict(step=row.number, t=row.t, dt=row.dt, cursor=cursor.copy(),
                                 diagnostic_sha256=self.export.ledger_digest(self.root, row.number))
            if self.guard is not None:
                state["native_guard"] = self.guard.checkpoint_state(event)
            checkpoint_path = self.export.checkpoint(self.root, state)
            require(checkpoint_path.stat().st_size <= 1_000_000_000, "checkpoint size exceeded")
            checkpoint_digest = sha(checkpoint_path)
            require(checkpoint_path.with_suffix(".sha256").read_text().strip() == checkpoint_digest,
                    "checkpoint digest seal mismatch")
            self.latest = checkpoint_path, checkpoint_digest
        return blob["sha256"], size, checkpoint_digest
