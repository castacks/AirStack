# T105 trajectory protocol

Use the existing Isaac Sim 5.1 installation and R1 authored camera prim in
a separate headless process. Use a stage copy with static, nonperiodic
colored blocks and face markings at multiple depths. Freeze one smooth
camera path spanning 12 seconds with 121 samples, requested at 10 Hz and
640×480. The physical world is static. Time is the queried USD timeline
in seconds, advanced explicitly by the camera script. This kinematic
timebase does not claim real-time delivery or native physics cadence.

At each sample, set one camera world transform, set the timeline, and
block for the single render product's RGB, axial depth and native
ReferenceTime writer packet. Keep pose and timeline fixed across that
capture and record the camera's effective transform. Store a binary depth
array and lossless RGB PNG for each frame. Preserve the rendered stage,
scene box coordinates, calibration, pose/time ledger and hashes.

Pass requires all frames and unique native references, strictly increasing
queried timestamps over 10–30 s with no interval over 0.25 s, finite
calibration, readable RGB/depth, camera baseline over 0.5 m, orientation
excursion over 5°, and at least 1 m between the 10th and 90th percentiles
of valid sampled depth per frame. The analytic projected ray/box control
uses a 16-pixel grid in every frame. At least 95% of modeled hit samples
must agree within 0.05 m at each frame. Additionally back-project source
pixels and project them into a later frame using the recorded poses.
Report in-frame support and depth agreement on an overlapping pair, plus
RGB overlap from a fixed sparse feature consistency probe. Require at
least 100 consistent projected depths and 30 forward/backward tracks.
Keep measured cadence, residuals and exclusions. Maximum execution
wall time is eight minutes, with at most one straightforward correction.

Keep binary observations outside Git. This isolated kinematic capture
leaves the native R4 clock and INT-17 decision in their original scope.
