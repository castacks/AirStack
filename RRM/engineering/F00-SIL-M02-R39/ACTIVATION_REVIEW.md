# R37 activation review after R38

The exact R37package has no supported live enable endpoint. Its LD_PRELOAD boundary library resolves original functions and configures the bounded journal in a process constructor. The extended native plugin/shadow Client methods are selected at native process initialization. Changing a future exec environment cannot instrument an already-running process.

The deployed MAVROS executable is the all-in-one program, not a running ComponentManager exposing a supported instrumentation reload. The version-tagged [main](https://github.com/mavlink/mavros/blob/2.16.0/mavros/src/mavros_node.cpp) constructs Router/UAS directly. Router endpoint services operate on FCU connections; they do not install R37hooks. GetParameters is read-only evidence and does not enable instrumentation. Existing tracepoints/introspection are not a qualified substitute for the complete R37request/GUID/future dataset. Loading a second competing MAVROS or injecting dlopen through a debugger is outside this supported package and authorization.

**Necessary purpose:** initialize the selected MAVROS process with its observational library and initialize native with the candidate plugin. **Not inherently necessary:** interrupt a currently healthy MAVROS just for diagnostics. The same initialization could occur at an already planned startup when that process does not exist. On the present running target, the reviewed package cannot be activated in place through a supported interface.

The R38same-target sequence is not cleared for repetition. Keeping the3sstop limit and existing monitor rules means its observed receipt timeout would still abort that session even if a longer wait later saw process exit. A larger timeout, paused watchdog, new executor or alternate FCU route is not this correction.

For any future approved matched deployment:

1. Use the exact package/checksum/SDK preflight and preserve original state as in R37. Arrange a planned process-start opportunity; do not create/cancel/restart an OSMO workflow under R39.
2. Start only the selected MAVROS and native roles through original executables/configuration plus reviewed diagnostic selection. Server must be available and connected/disarmed/ON_GROUND with healthy monitor before the native startup/admission step. Capture anchor/window must be scheduled using the package's already supported clock contract; validate it fits the actual startup opportunity. Any changed anchor/startup admission plan needs review before activation; no such plan is executed or live-qualified here.
3. Keep the original monitor,3sstop bound, guard250msdeadline, latch and fail-closed decisions intact. A critical stop ends capture permanently for the session.
4. Use the corrected rollback dependency: no pending shutdown is restoration; server identity and fresh safety observation precede native restoration; each original starts at most once. If a component cannot stop under3sor its identity is unresolved, report incomplete restoration and stop; do not silently extend the wait or launch an overlapping process. A verified zombie is exited even if unreaped.
5. Verify original hashes/config/argv/environment and post-restoration observations before reporting restored components. Treat a new fail-closed native latch separately from file restoration; do not force READY.

**Present verdict:** R37offline binary qualification unchanged; no supported non-disruptive live attach established. Current matched activation remains gated by the startup opportunity/safety incompatibility. Native-only recovery below does not satisfy the matched-capture objective, but avoids making that unresolved diagnostic dependency block all F00progress.
