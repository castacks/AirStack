# RRM-C001-F00 — M02-SIL-R87 handoff

**2026-12-06 UTC · BLOCKED — REQUIRED ARTIFACT**

Predecessor [RRM-C001-F00 — M02-SIL-R86](F00_SIL_M02_R86_HANDOFF.md), commit `323bc6577b866926b0d7cfee4f47cd43e68f2ea2`, followed by the referenced F00-SIL-EXP-001 preparation directive. Its separately versioned text was unavailable in the inspected workspace.

The replacement OSMO workspace has the expected `ore_proj` checkout, an NVIDIA-capable local daemon, and the recorded GPU UUID. The daemon started empty and PID 1 had `OSMO_AIRSTACK_UP=false`. The required exact R70 development image, retained underlay and M04A install are unavailable. The registry version tag was absent and the cache tag resolved to a different config digest. Restoration needs the exact image export or matching immutable registry artifact plus the intact retained workspace and installs. [Workspace and startup evidence](../evidence/F00-SIL-M02-R87/workspace.md) · [Artifact identity matrix](../evidence/F00-SIL-M02-R87/artifacts.md)

The exact Isaac Sim image, original Default Environment and three textures, and R79 correction were restored and verified. The R84 review render selects paused, nonprivileged simulator settings and excludes the robot by default. The R81 signed-release and R82 containment fixtures passed offline. Open items include OSMO attempt binding and log export, effective isolation, independently managed observation and stop authority, and the experiment-specific stop scope, fallback and bound. **STOP BOUND UNVERIFIED.** [Experiment readiness checklist](../engineering/F00-SIL-M02-R87/EXP_001_READINESS.md)

F00-SIL-EXP-001 remains held. No operational service was started, stopped or restarted. No F00 verification claim is made.
