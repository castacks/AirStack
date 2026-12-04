# M11-SIL-T43 GPU isolation remediation

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `b4783ba7e` · branch `ore-ms-orb-development`.

**PLATFORM ISOLATION REQUIRED**

Schedule the workspace and replay worker on separate GPU nodes using two
administrator-backed OSMO platforms with mutually exclusive, required
Kubernetes node selectors. The offline [placement patch](t43-placement.merge.json)
changes only the two resource platform values in the submitted T42 workflow.

## Device boundary

- The actual `airstack-dev-343` spec requests one GPU for each task and makes
  the workspace privileged. The scheduler put both tasks on
  `kube-dzonh-default-worker-sqqdp-jvz67-d8qf4`. The outer workspace's GPU
  inventory saw its assigned UUID and one per-GPU device node, `/dev/nvidia1`.
  The replay worker saw its own UUID on `/dev/nvidia3`. Kubernetes device
  allocation supplies task devices and schedules capacity. The effective
  runtime policy governs device access. [T42 evidence](T42_TWO_GPU_QUALIFICATION.md) ·
  [Kubernetes device plugins](https://kubernetes.io/docs/concepts/extend-kubernetes/compute-storage-net/device-plugins/)
- Workspace startup configures a rootful nested Docker daemon with the NVIDIA
  runtime. The livestream inherits `privileged: true` and a count-one NVIDIA
  reservation. Live Docker inspection confirmed both settings, with no
  explicit device mappings. The inner daemon reported NVIDIA as its default
  runtime and cgroup v2. The privileged Docker mode grants broad device
  access. T42 observed all four node GPUs in the nested container and actual
  access to the worker GPU device, even though the workspace inventory was
  narrower. The requested GPU count therefore failed as a device boundary.
  The node's generated OCI spec and effective device policy remain
  administrator-side evidence. [Workspace startup](../../../../osmo/workspace/entrypoint.sh) ·
  [Isaac Compose](../../../../simulation/isaac-sim/docker/docker-compose.yaml) ·
  [Docker privileged mode](https://docs.docker.com/engine/containers/run/)

## Remedy selection

| Option | Disposition |
|---|---|
| Enforce a device allowlist at the outer runtime | Viable only with an administrator-controlled boundary that limits devices for the whole workspace process tree, including nested workloads, and that the privileged workspace cannot alter. For containerd, suppressing implicit host devices and withholding the all-device allowance are relevant runtime controls, but require verification of the complete policy and compatibility with rootful DinD. The submitted workflow exposes no such control. [containerd CRI configuration](https://github.com/containerd/containerd/blob/main/docs/cri/config.md) |
| Remove inner Isaac privilege | A plausible reduction for the Isaac service. The existing [M11 simulation overlay](../../../../overrides/ore-ms-m11-sim.compose.yaml) runs unprivileged but removes the livestream ports, so it does not qualify WebRTC in that mode. The privileged workspace's own boundary remains unresolved. |
| Pin the nested GPU by UUID | Use Docker `device_ids` in place of `count` when qualifying an unprivileged Isaac configuration. The [existing writer overlay](../../../../overrides/ore-ms-m11-writer.compose.yaml) shows the reservation and matching NVIDIA environment setting. `NVIDIA_VISIBLE_DEVICES` alone provides no enforcement against privilege. [Docker Compose GPU reservations](https://docs.docker.com/compose/how-tos/gpu-support/) |
| Separate scheduler placement | Selected. Use required, disjoint node sets to keep the worker's GPU off the workspace node. This retains the current DinD and livestream configuration. [OSMO platform pod templates](https://nvidia.github.io/OSMO/release/6.2/deployment_guide/references/configs_definitions/pod_template.html) |

## Deployment prerequisites

The OSMO administrator must provision `ore-ms-workspace-rtxpro5000` and
`ore-ms-replay-rtxpro5000` in a common accessible pool and give each an
`override_pod_template` with a required `spec.nodeSelector`. Use a single
administrator-managed label key with distinct values for the two platforms.
Verify the selectors match nonempty, disjoint sets on separate GPU device
domains and that the workspace platform permits privileged tasks. Confirm
capacity for one pinned-runtime-compatible GPU and the declared resources on
each side. The read-only `airstack/rtxpro5000` inventory exposed two four-GPU
nodes and zero available GPUs on both at inspection. Reciprocal
`nodesExcluded` lists can split a fixed two-node inventory, but a newly
eligible third node can belong to both eligible sets. The selected required
selectors keep placement disjoint as nodes change.
[OSMO pool configuration](https://nvidia.github.io/OSMO/release/6.2/deployment_guide/references/configs_definitions/pool.html) ·
[OSMO resource specification](https://nvidia.github.io/OSMO/release/6.2/user_guide/workflows/specification/resources.html)

After administrator setup, merge the JSON fragment into the original
two-task workflow as a JSON Merge Patch. Submit the resulting workflow only
under separate authorization. The fragment is a configuration delta, and the
platform names require provisioning. The offline check verified both target
resource keys and their current one-GPU requests against the T42 submitted
spec. No current workflow or daemon was changed. The resource inventory, Docker
inspection and patch-check output are retained with a verified manifest under
`/root/ore-ms-artifacts/t43/`.

## Qualification before a future replay

1. Retrieve the actual submitted spec, scheduler roster and administrator
   allocation record. Require both tasks running and accessible, two distinct
   node names and GPU UUIDs, and effective required node selectors. Confirm the
   worker's GPU is local to the replay node. Co-location or missing allocation
   evidence blocks qualification.
2. Compare effective UUID, PCI and device inventories in both outer tasks and
   the operational Isaac container against the allocation record. The
   assigned workspace GPU must enumerate and serve the existing Kit process.
   The assigned worker GPU must enumerate on the worker. Require the
   administrator's device-access check to record an unsuccessful open of the
   worker GPU from both the workspace and the operational Isaac container.
   Require the reciprocal denial on the worker and positive controls against
   both assigned GPUs. Record the access results against device identity.
   Node-local minors can coincide, so a minor alone cannot identify a GPU.
   Any foreign GPU enumeration or successful open fails the gate.
3. Connect the normal WebRTC client and require new decoded frames, with Kit
   active on the assigned UUID. In one predeclared 30-second playing window
   require advancing `/clock`, an exact left/right RGB timestamp pair, and at
   least two readable messages with advancing stamps from each enabled camera,
   CameraInfo, right depth and LiDAR stream in the saved baseline profile.
   Record the stream counts and verify that the livestream, robot desktop and
   GCS have the same container IDs, start times and restart counts before and
   after the check. Missing functional evidence fails the gate.
   [Nominal sensor probes](../../isaac-readiness/nominal-perception/README.md)

This is an infrastructure qualification. T38 remains pending separate
authorization and its existing prerequisites. T34 remains **HOLD**, T35 remains
closed, M11-R1 retains conditional acceptance, V09/V11 remain **INCONCLUSIVE**,
R4 cadence remains **FAIL**, and INT-17 remains **OPEN/HOLD**.
[M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
