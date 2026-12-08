# M11-SIL-T45 WebRTC client baseline qualification

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `937e0eed3` · branch `ore-ms-orb-development`.

**BLOCKED — CLIENT ACCESS REQUIRED.** The current workflow is running and
ROS transport passed the short check. The normal client is the NVIDIA Isaac
Sim WebRTC Streaming Client on the operator workstation. This workspace
has no access to the Mac application or its active forwards. No client
session or decoded-frame window was observed. The T44 execution gate
still requires one 30-second Mac client capture on the current route.
[T44 stop–execute–restore readiness](T44_SINGLE_GPU_READINESS.md)

## Current session

- OSMO returned `airstack-dev-354` (`e3624af589794caebce9f9470d3c69d3`)
  RUNNING with the same `workspace` task
  (`ca754597433e41e3bde5a5407756c18b`) and running peer task as T44.
- The documented route maps Mac loopback TCP 49100 for signaling and UDP
  49099 for media to the matching workspace ports. Live Docker bindings
  confirm the workspace endpoint. Mac-side forward processes and client
  negotiation remain unobserved. [AirStack client route](../../../../docs/tutorials/airstack_on_osmo.md#step-6--view-isaac-sim-webrtc-livestream)
- The 12-second domain-1 check initiated at 19:09:42 UTC recorded 505 advancing
  `/clock` samples, 504 RGB messages per side with 503 exact stereo pairs,
  504 CameraInfo messages per side, 502 depth messages per side and 168
  `point_cloud_raw` LiDAR messages. All sensor stamp series advanced.
  Sampled depth was 46.325% finite positive per side, and sampled LiDAR
  XYZ was 100% finite. The probe's separate timestamp-specific `map` TF
  checks still failed.
- The three service snapshots match T44 and each other across ID, image,
  start time, restart count and status. Isaac is still `dd4203659952…`,
  started at 18:24:42 UTC. Robot desktop is `7102b19916ed…` and GCS is
  `462418f19227…`. All three had zero restarts.

## Mac verification

1. Reuse the existing OSMO TCP/UDP forwards if they target
   `airstack-dev-354 workspace`. If they are closed, run the existing
   port-forward commands in two Mac terminals.

   ```sh
   # Terminal A
   osmo workflow port-forward airstack-dev-354 workspace --port 49100 --connect-timeout 120
   # Terminal B
   osmo workflow port-forward airstack-dev-354 workspace --port 49099 --udp --connect-timeout 120
   ```

2. In the existing NVIDIA client, connect to `127.0.0.1` and observe
   a fresh connection to the Isaac viewport. If a client is already
   connected, use that client. Record at least 30 uninterrupted seconds
   after the first rendered frame. Save the UTC start/end times and the
   beginning/end inbound-video decoded frame count or video timestamp.
   A screen recording showing the connection and an advancing **in-stream
   simulation timestamp** is also sufficient if the client exposes no
   counters. Local recorder time alone does not establish frame freshness.
   [NVIDIA’s Isaac Sim 5.1 client instructions](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/manual_livestream_clients.html#isaac-sim-webrtc-streaming-client)
3. Return the capture or the paired client readings with the workflow ID,
   UTC times and connection outcome. A connection error or frozen stream
   is a result to preserve. A replacement workflow needs its own current
   session check before the capture can qualify it.

The OSMO roster, route, ROS result and snapshots are retained outside Git
at `/root/ore-ms-artifacts/t45/`. The evidence manifest SHA-256 is
`365091d32fcf2e0fc2b584d3c6f287d3449653fada6f3706044251224678255d`.
T45 performed no Isaac lifecycle operation or PALM execution. The sealed
T38 protocol, T34 HOLD, T35 closure and existing M11 findings retain
their dispositions.
