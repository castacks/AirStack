# Minimum physical calibration requirements

## Observation relationship and available computation

For a qualified unit ray at exposure time, the nearest opaque first hit
at slant range $s_\star$ selects target or foreground. Geometric target
support is the independently projected set of target rays. Visible
fraction is the proportion for which the target is the first hit.
Axial depth differs from slant path length off axis. Complete
obstruction removes the target surface contribution in both bands.
Partial obstruction leaves visible support whose radiometric contrast
can still vanish, for example at thermal crossover.
[M04 geometry](../../m04/geometry.py) · [T85 coupled optics](../tide-t85/COUPLED_OCCLUSION_AND_ATTENUATION.md)

Given physical extinction $\kappa_{e,\lambda}$ in m⁻¹, optical depth
is $\tau_\lambda(s)=\int_0^s\kappa_{e,\lambda}\,ds'$ and the
direct transmission identity is $T_\lambda=e^{-\tau_\lambda}$.
The formal first-hit radiance is the transmitted surface term plus
the attenuated path-source integral. The surface term can include
visible reflection, LWIR emission and reflected background. The path
source can include scattering into the ray and LWIR air emission.
This identity requires a specified source and the correct boundary.
An optically homogeneous coefficient $-\log(T_\lambda)/s$ is only
a path-average extinction under the declared direct-beam assumptions.
M05–M08 compute a modeled latent state, logistic burden and reduced
optical transfer with prescribed coefficients. The fixed M08
550 nm and 11 µm numbers are model direct transmissions. The
nonlinear burden and a normalized tracer quantity supply no measured
extinction, optical depth or calibrated band measurement on their own.
[M06 reduced model](../../m06/SCIENTIFIC_MODEL.md) · [M08 targets](../../m08/dynamics.py)

A camera needs its own calibrated function from spectral radiance to
linear response/code, including spectral response and optical throughput,
integration time/gain, offsets, saturation, noise and processing mode.
The effective measured transmission is a source-, optics- and
response-weighted ratio under the reference geometry. Band-average
transmission cannot determine monochromatic extinction without a
validated band transfer or a matched endpoint. The bench must measure
or bound surface emissivity/reflected background and path radiance.
An LWIR blackbody establishes radiance response for a named mode.
It cannot by itself isolate atmosphere transmission from emission.

A task relationship is statistical. Given an eligible geometry and
forecast, current observation evidence and calibration state, estimate
the chance of an independently scored correct candidate for each
qualified action, with shared errors retained. A01 currently scores
the synthetic PF1 candidate-center outcome. M09 estimates environmental
quantities from issue codes. M10's B01/B02 frontends supply task proposals.
Current code computes those models under frozen assumptions. It supplies
no calibrated physical response coefficients or population correctness
probabilities. No display gain or transmission fraction can substitute
for those calibrations. [T85 reliability formulation](../tide-t85/FORECAST_FUSION_INTERFACE.md)

## One fixed-path procedure, staged by evidence

1. **Qualify the proposed setup on paper.** Name the rig owner and facility,
   sensor/camera/lens serials and modes, target and removable opaque foreground,
   source and reference certificates, logger/clock and responsible approval.
   Prefer a surveyed path compatible with the nominal 10 m interface and its
   per-band uncertainty tube. A different length supports a scoped physical
   operator check if independently measured. It cannot use the exact T08 v1
   10 m payload until a separately qualified transfer exists.
2. **Calibrate detectors and survey geometry.** Use a stable measured visible
   source and reference detector, dark/flat frames and radiance levels to
   bound throughput, linearity, read noise and rails. Use a traceable LWIR
   radiance reference such as a calibrated blackbody across the intended
   signal range with optics and NUC state recorded. Use surveyed common
   fiducials and independent check points to estimate intrinsics/distortion,
   extrinsics, depth/parallax correction and residual registration. Record
   target/reference center, depth, foreground geometry and support on the
   common grid from independent survey/witnesses.
3. **Establish the reference and clock.** Use an independent calibrated
   direct-beam transmission detector/reference path with source monitor,
   dark and clear readings and specified band weighting. A direct LWIR
   reference requires a known source/detector band or a transfer with stated
   uncertainty, with emission/reflection bounded or separated. Survey how
   the beams and camera ROIs sample the same volume. Log actual RGB/LWIR
   exposure-active edges, reference integration intervals, trigger, frame
   availability, publication and independent receipt on the same counter or a
   calibrated mapping. Verify offset, drift, jitter, dropped observations
   and uncertainty. If pursuing actual T08 admission, demonstrate the
   integer +2 s target relationship and conservative pre-exposure receipt.
4. **Check only the required operator contrasts.** Record clear/unobstructed,
   degraded/unobstructed, clear/opaque-obstructed and degraded/opaque-obstructed
   on the same surveyed geometry. Include one known partial obstruction and
   one complete obstruction in the obstruction checks, with an explicit
   absent control if qualifying the task-label boundary. An obstructed ray
   uses the foreground path. Avoid assuming the target-path reference still
   describes that ray. Use an independently characterized attenuation
   condition only within a separately approved facility envelope. Preserve
   clear references before and after and repeated measurements under the
   same conditions to estimate repeatability, drift and shared error.
5. **Audit reference separation and stop at operator qualification.** Preserve
   raw radiometric codes and metadata, calibration/manifests, path and timing
   receipts, reference traces and separate independent task labels. A measured
   and uncertainty-bounded center/visible support or witnessed absence
   defines the label. Keep a scorer-only store until outputs are sealed.
   Verify transfer residuals, registration, repeatability, label uncertainty
   and causal integrity for the named scope. Retain failed cells and report
   unsupported quantities explicitly.

Use a declared uncertainty budget in physical units and common-grid
pixels. Include reference calibration, band mismatch, source drift,
path/ROI mismatch, response linearization, emissivity, readout/NUC,
registration and timing effects, with correlated terms where appropriate.
Lock tolerances and the expanded-uncertainty convention before use.
T57's prospective limits are maximum registration residual plus expanded
uncertainty ≤0.5 M10 pixel and reference center expanded uncertainty
≤0.25 M10 pixel. The existing M12 visible reference asks for pair/reference
midpoint differences ≤20 ms within its scope, expanded transmission
uncertainty ≤0.02 and clear controls within 0.02 of unity. These are
existing design criteria for their named endpoints. They neither certify
the SmokeRoom record nor relax T08's exact integer timing contract.
[T57 metrology](../fusion-propagation/t57-design/README.md) · [M12 requirements](../../M12_BENCH_READINESS_R1.md)

Operator qualification establishes a measurement transfer and bounded
reference for the named configuration. Statistical reliability calibration
requires separate independent labeled episodes with enough positive,
negative and degraded cases. Forecast skill requires a prospectively
witnessed issue/arrival chain and independently held future endpoints.
One path or pair cannot estimate general correctness or support a
physical fusion claim. T82's multi-range result is prospective design
guidance. A shorter or alternate second path needs powered projected
scales, distinct normalized transfer functions, sufficiently resolved lags
and a measured noise covariance. It is unnecessary for this one-path
operator qualification. [T82 observation requirements](../tide-t82/OBSERVATION_REQUIREMENTS.md)
