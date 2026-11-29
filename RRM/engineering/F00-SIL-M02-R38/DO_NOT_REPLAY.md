# Executed session source

controlled_session.py and safety_watch_body.py preserve the exact one-shot R38 orchestration. **Do not rerun them.** They are not a revised activation package. The R37archive/native libraries were unchanged and never activated.

Known orchestration findings: synchronous stop waited until the packaged3sdeadline while the independent observer recorded a critical timeout; a still-alive original MAVROS with SIGINT pending was initially mistaken for a restored server; native was restored before server availability; requested observer shutdown raised ExternalShutdownException instead of a normal final summary. None of these is hidden by the wrapper exit0 or premature restoration event. FINDINGS.md and result-summary.json identify the actual final outcome.

restoration_policy.py is a passive offline decision aid only; its nine regressions exercise these ordering/no-retry invariants. It does not modify or qualify the released instrumentation. Any future live procedure needs a reviewed shutdown/monitor-compatible path and separate PD authorization. No additional runtime action is requested by this file.
