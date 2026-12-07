# RRM-C001-F00 — M02-SIL-R91

## F00-SIL-EXP-001 startup recommendation

**NO-GO for Kit release.** The exact paused simulator inputs are present and the render is unchanged. No launch or stop was performed. [Preflight record](../../evidence/F00-SIL-M02-R91/passive-preflight.txt) · [Commands and evidence checklist](EXECUTION_PACKAGE.md)

| Condition | Disposition |
|---|---|
| Image, original scene/textures and R79 | Matched. The workspace sees the approved GPU. The live evidence must verify actual Kit load and material resolution. |
| Isolation and Stage C/D | Static configuration passed. The PD can authorize a separate idle checkpoint once a recovery path is confirmed. Verify actual GPU, routes, mounts and device exposure before Kit, including exclusion of the workspace USB path. Stage C/D remain held. |
| Pause verification | The run-local probe and acceptance window are defined. It reports affirmative stopped state, timeline/physics time, step index and PLAY events. Runtime behavior remains unverified. Missing positive evidence triggers abort. |
| Bounded shutdown | Docker is locally reachable. R83 supports the method for binding scoped targets and verifying recursive absence. The proposed PD primary needs a named secondary with an independently reachable recovery path and positive teardown observation. This is the specific unresolved stop control. The 5/15/60 s values remain planning targets. |
| Workflow traceability | Local pod, daemon and GPU observed. Use OSMO task/retry logs when identified by the PD or owner. Workflow lifecycle is PD-managed. |

**Decision requested.** Confirm the secondary, their reachable recovery authority, and the initialization and shutdown windows. Then consider a single-attempt release with an explicit idle isolation checkpoint before Kit. No additional inert rehearsal or R70 rebuild is proposed. No original F00 requirement is closed by this preparation.
