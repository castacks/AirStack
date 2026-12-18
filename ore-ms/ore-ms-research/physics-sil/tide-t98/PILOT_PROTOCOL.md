# T98-R fixed day-pilot protocol

Use only EXP-048 sequence `_2021-08-06-11-23-45`, stems
`000000–000019`, and retain all 19 adjacent intervals per modality.
Compare left-camera poses only. Keep native resolution and original
timestamps. Limit metric stereo estimation to source pairs with
recorded left/right offset ≤2 ms, the existing diagnostic threshold.
A skipped interval counts against availability. This is a recorded-time
screen and does not certify physical synchronization.

Use OpenCV StereoSGBM (128 disparities, 5 px block), fixed grayscale
conversion for RGB and a single first-left-image 1st–99th percentile
mapping for all LWIR images. Use frozen T96 Shi–Tomasi / forward-backward
LK settings. Unproject positive disparity with provided rectified
intrinsics and signed horizontal baseline. Use EPNP RANSAC (2 px,
100 iterations, 0.99 confidence) followed by inlier LM refinement,
with at least eight inliers and full numerical rank of centered 3D
support. Report metric estimates and reprojection residuals. Retain
stereo depth and validity masks outside Git. Use normalized image
Sobel /8 and a 7×7 structure tensor for quality descriptors.

Report pose discrepancies only against the nominal supplied
camera-to-initial convention documented in EXP-045. Form relative
poses as inverse(destination) times source. Check matrix rigidity
and timestamps independently. Source export and exposure semantics
remain qualified. Do not infer physical reference accuracy from model
agreement. Do not concatenate estimates into a trajectory. Frame pairs
are dependent and are reported descriptively. One CPU-only pass,
no threshold changes, no atmospheric evaluation.
