# T88 protocol

One stationary T87 nominal fog pair at issue and target, with the center
10 m target ray and no foreground. Use the T87 seed and parameters. The scene
topology and homogeneous burden stay fixed across the authored clock. T88
uses this as a software fixture, with no sampled forecast trajectory as truth.
The optional T87 foreground is projected for the independent geometry check
and supplies the 4 m path for a negative control. No additional condition is
rendered for performance.

Reproject the same scene onto PF1's 33 × 25 pinhole at focal length 20 px.
Keep only rays inside the common T87 sensor support and with a first hit.
Use M04 intersections and T87 transport and noise on those rays. Use an
independent projection formula and plane membership calculation. Require
1e−12 px correspondence and 1e−12 m slant accuracy, exact first-hit identities,
and exact integer code conversion. Keep independent labels out of A01.

Apply a fixed 14-to-12-bit conversion to the LWIR window and pass RGB codes
unchanged. Preserve masks and code validity. Preflight determines whether the
T87 codes satisfy the frozen M07 sensor likelihood. The available T87
radiance response cannot establish that equivalence, so the primary issue
uses the frozen `domain_unknown` guard for both M09 and M08. Stop forecast
publication on refusal. Candidate path registration requires an actual
proposal on the center ray and an exact common-path check within 1e−9 m.
A missing proposal has no path association. Do not substitute the frozen
matched positive control's issue or forecast for the primary.

The [machine-readable protocol](protocol.json) pins the clock, tolerances and
control roster. Candidate acquisition and scoring follow actual issue-input
sealing and subprocess execution. Record synthetic times and measured
software event times separately. Invoke frozen T08 on the actual available
primary context. The frozen qualified T54 receipt and its deliberate 4 m
mismatch are software controls with independent IDs. Require byte-identical
baseline for disabled, missing and spatially invalid forecast.
