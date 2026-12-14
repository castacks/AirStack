"""Scalar frame and restart publication primitives for a single writer."""
from hashlib import file_digest
import json
import os
from pathlib import Path

import torch


def sha(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def publish(path, write):
    """Commit a complete payload, requiring byte identity on replay."""
    partial = path.with_suffix(path.suffix + ".partial")
    with partial.open("wb") as stream:
        write(stream)
        stream.flush()
        os.fsync(stream.fileno())
    digest = sha(partial)
    if path.exists():
        if sha(path) != digest:
            raise ValueError(f"Conflict with durable artifact: {path.name}")
        partial.unlink()
    else:
        os.replace(partial, path)
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    return digest


def json_bytes(value):
    return (json.dumps(value, sort_keys=True, allow_nan=False) + "\n").encode()


def crossing(state, start, cadence, index):
    return state >= start + cadence * index - 1e-9


def scalar_frame(theta_hat, shape, time, index):
    theta = torch.fft.irfftn(theta_hat[0], s=shape, dim=(-3, -2, -1))
    return {"theta": theta.to(torch.float32).cpu().contiguous(), "t": time, "frame": index}


def commit_step(root, diagnostic, cursor, frame=None, opportunity=None, before_receipt=None):
    """A step receipt is authoritative. A published frame alone is an orphan."""
    if opportunity is not None:
        opportunity = opportunity.copy()
    if frame is not None:
        if opportunity is None or not opportunity["accepted"] or frame["frame"] != cursor["accepted"]-1:
            raise ValueError("Invalid scalar export cursor")
        name = f"frame{frame['frame']:04d}.pt"
        digest = publish(root / name, lambda stream: torch.save(frame, stream))
        opportunity.update(file=name, sha256=digest)
    if before_receipt is not None:
        before_receipt()
    receipt = {"diagnostic": diagnostic, "cursor": cursor.copy(), "opportunity": opportunity}
    publish(root / f"step{diagnostic['step']:04d}.json", lambda stream: stream.write(json_bytes(receipt)))
    return receipt


def checkpoint(root, state):
    path = root / f"checkpoint{state['step']:04d}.pt"
    digest = publish(path, lambda stream: torch.save(state, stream))
    publish(path.with_suffix(".sha256"), lambda stream: stream.write((digest+"\n").encode()))
    return path


def restore_checkpoint(path):
    if sha(path) != path.with_suffix(".sha256").read_text().strip():
        raise ValueError("Checkpoint digest mismatch")
    state = torch.load(path, map_location="cpu", weights_only=True, mmap=True)
    step = state["step"]
    if ledger_digest(path.parent, step) != state["diagnostic_sha256"]:
        raise ValueError("Checkpoint journal prefix mismatch")
    final = json.loads((path.parent / f"step{step:04d}.json").read_bytes())
    if (state["cursor"] != final["cursor"] or state["t"] != final["diagnostic"]["t"] or
            state["dt"] != final["diagnostic"]["dt"]):
        raise ValueError("Checkpoint journal cursor or native state mismatch")
    return state


def ledger_digest(root, step):
    from hashlib import sha256
    digest = sha256()
    cursor = {"seen": 0, "accepted": 0, "rejected": 0}
    for number in range(1, step+1):
        data = (root / f"step{number:04d}.json").read_bytes()
        row = json.loads(data)
        if row["diagnostic"]["step"] != number:
            raise ValueError("Discontinuous diagnostic journal")
        event = row["opportunity"]
        if event:
            if event["target_index"] != cursor["seen"]:
                raise ValueError("Discontinuous target cursor")
            cursor["seen"] += 1
            cursor["accepted" if event["accepted"] else "rejected"] += 1
            if event["accepted"]:
                name = f"frame{cursor['accepted']-1:04d}.pt"
                if event["file"] != name or sha(root / name) != event["sha256"]:
                    raise ValueError("Frame evidence hash mismatch")
        if row["cursor"] != cursor:
            raise ValueError("Output cursor mismatch")
        digest.update(data)
    return digest.hexdigest()
