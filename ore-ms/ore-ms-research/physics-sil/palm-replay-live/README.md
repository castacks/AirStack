# M11-SIL-T38 live Isaac PALM field-replay qualification

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `4d19d5d51aa04dd7d5d262f6cce90bdc519660c3` · branch `ore-ms-orb-development`.

**BLOCKED — EXECUTION PREREQUISITE.** The conditional authorization required a
designated GPU allocation and confirmation that the worker could start without
interfering with existing services. No allocated UUID was supplied or visible in
the host session. The operational `isaac-sim-livestream` Kit process (PID 2270,
confirmed by Docker process inventory) held GPU memory on both visible devices.
The inventory could establish neither a worker allocation nor safe concurrent
capacity. Stopped live preflight was deferred at the allocation gate. Zero worker
containers were created, and zero Kit startups or update brackets were attempted.
[Research mandate](../../RESEARCH_ROADMAP_MANDATE.md) · [Sealed T37 procedure](../palm-replay-adapter/README.md)

| Prerequisite | Evidence |
|---|---|
| T37 source and fixture | The checkout matched the specified predecessor. The input manifest SHA-256 matched `07e6ac2738c236826e1ee9e2ce7f0241a4bc31707cec5aabc430d33e64074bcc`. All 11 checks passed, covering the stage, adapter, fixture, launcher, tests and independent auditor. |
| Exact runtime | The cached repository digest was `sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697`. Docker matched the pinned amd64 image ID `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. |
| GPU allocation | Both RTX PRO 5000 Blackwell GPUs reported driver 580.126.20. PID 2270 held 3149 MiB on `GPU-ac1e0f30-a545-f937-d2f4-d3d85e2adc5e` and 2893 MiB on `GPU-c41e62b8-ccc4-78b5-e7df-a3ea551a7157`. These measurements are inventory, with allocation and noninterference still unconfirmed. |
| Worker configuration and live evidence | Read-only binds, private IPC, disabled networking, dropped privileges, worker scratch and durable worker output remain to be confirmed by the sealed preflight and run. Live Kit logs, witnesses, stage readbacks, consumer receipts, fault outcomes, independent live audit and shutdown record were not produced. |
| Operational services | Before and after Docker snapshots matched byte for byte across the prerequisite checks, including service IDs, images, start times, restart counts and statuses. Both SHA-256 values were `07c36f25fbd56e04e481a328f295e5d0d0b9d9c61bb2bef803da9eba5765c84b`. |

Raw prerequisite evidence is retained locally at
`/root/ore-ms-artifacts/t38/prerequisite-blocked/`. All ten entries in
`SHA256SUMS` verified after placement there. The manifest SHA-256 is
`c4ac0ed62789ed8f6d866eda6479d811b92ea00b472317be9ae2ae071d4130b9`.

The remaining prerequisite is a scheduler-approved GPU UUID with confirmed
noninterference, followed by the stopped configuration check. The sealed adapter
and all T37 acceptance criteria remain intact. The T38 question is limited to
PALM field transport and test-consumer visibility. Native atmospheric agreement,
RGB/LWIR optical calibration, M08 forecast improvement and M10 causal benefit
remain outside its scope. T34 **HOLD**, T35 forecast-route closure, M11-R1
conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL** and INT-17
**OPEN/HOLD** retain their dispositions.
[M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
