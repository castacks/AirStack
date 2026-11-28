# M04B-1 provenance and experimental budget
2026-11-28 UTC; ore_proj; base53fb6b5da7b7274b4fac8c84a4ac8236adb06988. Offline evidence only.

## Reconciled identities
`RRM/evidence/F00-STARTUP-M04B-1/PROVENANCE_AND_DELIVERY.json` pins the deterministic source bundle, every payload hash, accepted patch and installed-development comparisons. M04A's four-file correction including Jazzy logging amendment is unchanged. M04B-0's dedicated f00_m04b stack/configuration proposal is unchanged. The bundle carries those exact patches, new diagnostics/execution code and a disabled example PD release. No native flight binary, image, deployed install, credential or unrelated F00 implementation is delivered.

| Association | Evidence / disposition |
|---|---|
| Accepted patch -> development installed helper, launch and package.xml | Exact SHA256 match against retained M04A BUILD_MANIFEST and development install; PASS offline |
| Configuration -> startup opt-in | Unchanged M04B-0 patch selects f00_m04b/true/180.0 and staging holds; M04B-0 exact patch/static forwarding checks retained; no full operational launch claim |
| Qualification image | New network-none container image is the exact cached sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33 used in M04A/M04B-0; no image build/pull |
| Operational installed package | Retained M04B-0 observations identify the original ungated package. The corrected package has NOT been installed/deployed there. No new operational reads/ROS queries in M04B-1 |
| Native executable/plugin | Retained M04B-0 loaded-byte hashes: executable5badb2bb1c660e64012d88e09f695181e8ec7132fee91b9bdd9e85a7d34e52ab; plugin5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b. Native source/build attestation remains UNVERIFIED; no rebuild or binary replacement |
| Native guard source | Exact protected SHA e522a5f6ac10e293e6985b1aaca52d59fad7d80f91a5d5eed0aca0876f785ea2; constructor-origin default10s and safety/readback/latch logic unchanged |
| Image portability | Cached robot image has no verified registry digest. Reuse of exact local bytes is established; a fresh workspace must not assume a tag pulls identical content |
| OSMO submitted identity | Workflow ID, specification revision and outer workspace image digest remain UNVERIFIED — actual OSMO run record required. Local Docker IDs/tags/entrypoint do not fill these fields |

The archive is reproducible: sorted USTAR members, fixed uid/gid/mode/mtime, gzip mtime0, no generated timestamp inside payload index. Two independent archive constructions were byte-identical. Safe extraction into a new offline directory verified every payload hash. Extraction rejects absolute paths, traversal, links, duplicate members, excessive sizes and existing destinations. It does not apply patches, build or start anything. Artifact hash in the machine manifest must be checked before future release; no delivery/upload to an operational workspace occurred.

## Native transaction evidence limits
The recorder has no service client, publisher, goal or parameter-write API. Its service graph snapshots prove names/types/provider availability as exposed by the graph, not a transaction. Launch IO records retain raw base64 stdout/stderr and process identity; telemetry retains Bool/String/State/ExtendedState/odometry/clock and middleware metadata. Neither constitutes direct Set/Get request/response capture.

The native source constructs one PARAMETER_DOUBLE thrust_scaling=1.0 Set request, requires one successful result, and then one finite typed DOUBLE1.0 Get readback before logging `PX4 actuation startup: VERIFIED`. With authenticated exact loaded-binary/build/source correspondence, that log plus configuration and native readiness can support a **source-derived inference** of the transaction. Retained loaded-byte hashes alone do not establish those compile inputs. This provenance remains an entry condition, not closed by matching strings or telemetry.

Fixtures deliberately publish synthetic guard READY/status and print `SYNTHETIC PX4 actuation startup: VERIFIED` from a harmless sentinel. Fake parameter-service providers record zero requests. This proves capture of the relevant evidence forms and explicitly proves NO native transaction was observed in these fixtures. Native construction's numeric steady-clock origin is likewise not observed; process-start bounds and source semantics are separate.

If PD requires direct transaction payload evidence, an authorized and already-enabled service-event/other validated passive method must be identified and qualified. Current source does not configure service introspection; no such stream is presumed enabled. No native instrumentation, extra parameter calls, tracing installation or packet capture was performed. Until provenance/inference policy or a direct evidence path is resolved, native transaction assessment remains INCONCLUSIVE and runtime entry blocked.

## 180s decision
PD conditionally approved180s for ONE non-flight engineering trial. It is experimental only. M04B-0's retained broad134.119125171s container-to-heartbeat reference plus45.880874829s engineering reserve remains the rationale; it is not a readiness percentile, guarantee or fixture-derived limit. The unchanged native10s phase is separate. Scheduling, service discovery, build/provisioning and recorder setup do not become a guaranteed190s end-to-end contract.

All29 mappings and M00-N reconstructed baseline/governing M00-M register remain unchanged. Available records do not authenticate a governing cold-start end-to-end maximum; original frozen authority gaps remain. Therefore compatibility with an original end-to-end F00 startup limit is UNVERIFIED, not asserted absent or satisfied. This budget cannot support qualification/operating-limit claims. If an authoritative conflicting constraint appears, resolve it before execution/acceptance. Timeout still withholds launch without retry; correct rejection of missing dependencies is not an original requirement FAIL.

Qualified parent maximum is210s, including normal recorder runtime205s plus process/import/termination margin. The collector ready-to-launch freshness check is5s; this is diagnostic handshake freshness, not a new F00 sensor criterion. The proposed capture envelope is bounded, not a hard scheduling guarantee. Startup beyond coverage, missing beginning/end, critical-state ambiguity or capture fault invalidates scoring and invokes stop/review, not an automatic extension.
