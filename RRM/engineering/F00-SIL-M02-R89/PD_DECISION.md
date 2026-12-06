# RRM-C001-F00 — M02-SIL-R89

## F00-SIL-EXP-001 execution admission

**NO-GO — paused Isaac Sim only.** R88's simulator configuration and local artifacts remain available. The exact OSMO attempt, named operators, independent stop path, positive pause evidence, and accepted stop bound are open. Predecessor R88 at `ceffa5fd6`. [R88 preparation](../F00-SIL-M02-R88/EXP_001_PREPARATION.md) · [Hazard and control record](ADMISSION_EVIDENCE.md)

| Condition | Disposition |
|---|---|
| Local identity and held render | **Satisfied, passive.** Same workspace pod UID, daemon and GPU as R88. The rendered project has one idle simulator, paused settings and no Stage C/D services. The pinned Isaac image and all seven bind sources are present. |
| Exact OSMO attempt and diagnostics | **Blocked.** The own-pod metadata request returned HTTP 403. An OSMO owner must bind the workflow UUID, task and retry/attempt to the local pod, confirm the expiry, and demonstrate retry-specific query/log access from outside the workspace. |
| Operators and authority | **PD assignment required.** Name a primary for startup and scoped Docker stop and a second person for independent observation and fallback dispatch. The proposed second role can be staffed by the existing OSMO owner with the required access. Personal assignments and authority are unconfirmed. |
| Shutdown and acceptance | **Blocked.** Exact-container Docker stop is the primary candidate. Existing OSMO workflow cancellation is the candidate for an independent fallback, contingent on verified access, approved workflow-wide scope and positive teardown evidence. Proposed review budget is 5 seconds Docker grace, 15 seconds to independent primary closure or fallback dispatch, and 60 seconds to positive closure overall. The budget is unapproved and has no measured bound on this attempt. |
| Live isolation and pause | **Blocked pending evidence.** Under a separate release, inspect the idle container before Kit. A reviewed, read-only method must positively show that the timeline remains stopped and physics time does not advance. Logs and process checks support diagnosis. They do not independently establish pause. |

**Decision basis.** Require a second observer with authority and a control path outside the workspace because daemon or session loss can leave the simulator running beyond its cutoff. Require verified isolation before Kit because a stop cannot undo prior physical or network access. The R70 ROS flight monitor is outside this experiment's control scope. Existing OSMO query, logs, and owner controls are the proposed means of closing the gaps. No new recorder or monitor is proposed.

**PD decision requested.** Keep the hold until the OSMO owner supplies the attempt binding and shows fallback access, scope and teardown evidence. Assign both operators, approve the pause observation method and experiment deadlines, and accept or revise the proposed stop budget with supporting timing evidence. Then consider a separate, single-attempt release with an idle-isolation checkpoint. No startup, cancellation or Stage C/D release occurred in R89.
