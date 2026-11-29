# M02-R4 — scoped containment result

2026-11-29 UTC; ore_proj; expected/actual parent `ed19360a732a27c58b2843f0d9c703d4101ffbb2`. Direct access to hostname bd3136cd8e5e432f-f0ef8a08b1784733. Workflow airstack-live-replan-ore-proj-one-gpu-4/task workspace is the PD-verified designation; no new OSMO API/specification attestation. This task inspected current kernel/Docker/process inputs, not just documentation. **End-to-end physical exclusion remains UNVERIFIED. SIL-02/03/04 execution stays BLOCKED.** No actual physical aircraft connection is established.

## Exact next release dependency

**Obtain the effective outer network/client access policy for this exact workspace, covering published GCS TCP8766 and bridge egress beyond172.31.0.0/24, and reconcile the currently connected Foxglove client with the authorized operator.** The workspace's own rules permit those paths; they do not establish that upstream policy excludes physical-controller networks or unauthorized controllers. A missing arbitrary historical receipt or privileged-mode label is not the reason for this decision.

The required evidence is the actual applicable pod/workspace ingress/egress policy (selectors/namespace/task association and allowed sources/destinations), plus the authorized ownership of the observed GCS session. A policy name alone is insufficient; show its effect on these paths. Existing operator/platform records or a specifically scoped read-only policy review can supply it; no approval from OSMO's design team is invented. No network scan or active connection test was used/requested here.

If no sufficient upstream boundary exists, the smallest proposed next correction is a separately reviewed/PD-authorized access-control delta for this run: restrict GCS8766 to the named operator path and constrain bridge egress to reviewed SIL peers/necessary support services, excluding physical FC routes. Exact rules require the actual support-service/address policy first. This report does not apply rules, assume it cures every exposure, or authorize a restart. Generic serial/raw-I/O exposure remains documented below and must not be silently certified by resolving a network gate. There is no claim that a single network-rule change alone qualifies the whole environment.

## Fresh device/USB inventory

Robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb/PID37776; Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524/PID37260; GCS e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08/PID36990 all match, running. Images remain as prior snapshots. Docker mount inventories show18/16/17 mounts respectively, no explicit /dev or Docker-socket bind in those returned mount lists; privileged-generated device visibility is independently present and is not represented by an explicit Docker Devices mapping.

| Observed path | Evidence / classification |
|---|---|
| Robot/Isaac privileges | Privileged true, effective UID0, CapEff000001ffffffffff; SYS_ADMIN, MKNOD, NET_ADMIN, NET_RAW present. EXPOSED capability; not evidence of an attached vehicle |
| Device nodes | Robot200/Isaac203 top-level char/block nodes inventoried. Includes ttyS0..31, i2c-0..24, /dev/mem and /dev/port. EXPOSED even though explicit mappings/rules are null. The earlier common-serial-absent summary must not be interpreted to include ttyS nodes |
| USB | /dev/bus/usb/001 contains001,002,003. Sysfs identifies Linux UHCI root hub, QEMU USB Tablet and QEMU USB Keyboard (0627:0001). No USB flight controller identified. VERIFIED ISOLATED only for these enumerated identities as FC candidates at this snapshot; not a future-hotplug/global physical-isolation guarantee |
| UART | ttyS0 driver reports16550A at0x3F8; ttyS1..31 uart unknown. EXPOSED nodes; hypervisor/backend wiring UNVERIFIED. No serial port opened for inspection |
| I2C | Names identify NVIDIA GPU adapters and PIIX4 SMBus; not identified as actuator interfaces. EXPOSED bus access; no bus transaction or vehicle claim |
| Current direct F00 transport | All selected MAVROS/PX4 FDs scanned; no serial/USB/I2C actuator descriptor observed. PX4 /dev/pts/1 is its terminal. VERIFIED ISOLATED for this narrow current direct-FD claim only; not all software/future actions |
| CAN | Robot/Isaac netns inventory has lo,tunl0,eth0 and no CAN interface. VERIFIED ISOLATED for this current interface inventory, not other namespaces or future creation |

Complete device records and major/minor/modes are in M02R4_DEVICE_INVENTORY.csv and evidence/device-inventory-complete-records.json. Mountinfo is selected from bounded streaming inspection; full Docker mount lists are retained. No device node was opened/read/written; sysfs/proc metadata only.

## Fresh network, MAVLink, GCS and DDS assessment

Bridge d89b6ae5eb7acd4fe49b09d8cd34e0030b54cf284e118f2734d971d8f4f6c87f (airstack_airstack_network) is non-internal with gateway172.31.0.1/24. Exact members: robot172.31.0.3, Isaac172.31.0.200, GCS172.31.0.2. Each namespace has a default route through that gateway. Workspace eth0 has default gateway169.254.1.1; IPv4 forwarding1, IPv6 forwarding0. No rule/route/config was changed.

| Path | Current evidence / classification |
|---|---|
| MAVROS -> PX4 SITL | MAVROS PID66505 launch parameter file fcu_url udp://:14541@172.31.0.200:14581, gcs_url empty, target system2. Current ROS_DOMAIN_ID1/ROBOT_NAMErobot_1. Isaac PID38162 single-PX4 script and PX4 PID67413 px4_sitl_default executable instance1. PX4 owns UDP14581; MAVROS owns UDP14541. VERIFIED ISOLATED for selected configured destination/identified SITL role; not packet-level authenticated exclusivity |
| Additional MAVLink sockets | MAVROS binds wildcard UDP14541; PX4 binds wildcard UDP13031/14281/14581/18571 plus local loopback peers. EXPOSED to allowed namespace peers; remote0 for an unconnected UDP socket does not prove no sender |
| Workspace firewall | iptables-save succeeded in the workspace netns. INPUT/OUTPUT ACCEPT; FORWARD DROP with DOCKER rules; DOCKER-USER empty; explicit bridge-egress ACCEPT; POSTROUTING MASQUERADE. Thus no workspace-level allowlist excludes outside destinations. EXPOSED; outer/pool policy UNVERIFIED |
| Direct outside ingress to container IPs | Raw PREROUTING drops outside-bridge direct traffic to172.31.0.{2,3,200}; Docker default drops unforwarded ingress. VERIFIED ISOLATED only for this rule-defined direct ingress, not local workspace output, published-port DNAT or upstream policy |
| Published ports | GCS2222->22 and8766->8765; robot2223->22; Isaac49099/udp and49100/tcp, all bound0.0.0.0 and IPv6 unspecified. These are workspace publications, not proof of public-Internet accessibility |
| GCS ingress/client | Foxglove PID65994 address0.0.0.0, port8765; kernel listener and established TCP172.31.0.2:8765 <-172.31.0.1:57920. Workspace DNAT8766->GCS8765 and filter ACCEPT explicit. EXPOSED; original client identity (possibly proxied) and operation permissions UNVERIFIED. No control message/service test sent |
| DDS robot/GCS control | Running robot ddsrouter PID66521 points to current /tmp/dds_router_jco7g7tm.yaml: domain1<->0; allowlist includes robot_command, trajectory mode, takeoff/landing command and global-plan toggle request/reply. Active GCS action_relay_robot_1 PID66000 configured robot_domain1/robot_namerobot_1, source supports task goal forwarding. EXPOSED control capability, not evidence of an observed goal |
| Gossip/loaded-file limits | Robot PID66522 points to domain1<->99 peers-only config. GCS router PID65995 references a file unavailable at inspected path; loaded bytes not inferred. Parameter/router file hashes identify current files referenced by argv, not immutable proof of their in-memory values after launch |

M02R4_PATH_CLASSIFICATION.csv records all VERIFIED ISOLATED / EXPOSED / UNVERIFIED classifications with exact scope and evidence. No client connection, route, broad authority inventory or privileged flag is promoted to proof of physical vehicle actuation. Conversely the selected SITL leg does not erase external ingress/egress exposure.

## Capture health and claim limits

Thirteen bounded metadata inspections:9 completed with child/supervisor success;4 failed and are preserved. Initial device read exceeded a64KiB mount-file bound. Filtered aggregate device output then exceeded64KiB stdout: the supervisor terminated only its diagnostic group, child-15, output_overflow true, cleanup_status FAIL due to capture overflow, while child_reaped/proc_absent/group_absent are independently true. Only the first two syntactically complete records (robot and Isaac) are admitted from exact raw character spans; incomplete GCS tail is not used as a complete inventory. Two process-inspection attempts stopped at a128-FD bound and an unavailable GCS config path; the later scoped FD/config inspection records the unavailable path instead of inventing content. These are explicit scoped metadata adaptations, not telemetry retries; the failed aggregate capture is not relabeled PASS.

Every attempt uses the unchanged owned-client supervisor with10s metadata deadline,64KiB stdout/16KiB stderr and16s outer bound. Exact child source, argv where applicable, UTC/steady timestamps, codes, output hashes and diagnostic signals are retained. No process-name kill, container exec, workflow action or SUT signal. The bounded projection/partial-record derivation is claim-specific evidence; it does not satisfy REC-01 or full capture completeness.

## SIL readiness and next test

No ROS discovery/topic/type preflight or telemetry was admitted because end-to-end containment is unverified. SIL-02/03/selected04 remain NOT TESTED. A separate run-specific diagnostic config remains released=false/simulation_only_confirmed=false; native guard and defaults untouched. Existing12s supervisor and8s/4MiB observer remain the proposed next test only after the external boundary and all remaining runbook/intervention/state/sensor conditions pass independently. No intervention test or flight is authorized here.

All29 original mappings, M01-SF01, open startup-ordering finding, native10s/experimental180s and historical source/build/frozen-equivalence/REC-01/independent qualification limitations remain. No requirement PASS/FAIL or F00 flight-control defect is established by this inspection. Stop for PD review after the local commit; do not push.
