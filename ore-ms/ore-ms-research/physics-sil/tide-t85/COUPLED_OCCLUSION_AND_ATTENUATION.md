# Coupled geometry and observation physics

For modality $m$ at its exposure time, let a unit ray be
$x(s)=o_m+s\hat d_m$. Under the opaque-surface model the boundary is the
nearest eligible hit $s_\star>0$. The target's unobstructed intersection
$s_T$ defines projected support. It contributes a surface signal only
where the target wins the first-hit test. M04 represents partial
visibility as the proportion of supported pixel-center rays won by
the target. An unresolved subpixel foreground/target mixture or blur
at a boundary is outside that operator. A no-hit record specifies no
boundary observation in M06. Axial depth is $s_\star(\hat d_m\cdot\hat z_m)$.
Use slant range $s_\star$ for attenuation. [M04 geometry and radiometry](../../m04/SCIENTIFIC_MODEL.md) · [M06 path construction](../../m06/experiment.py)

For extinction coefficient $\kappa_{e,\lambda}$ in m⁻¹, define direct
transmission from distance $s$ as
$T_\lambda(s)=\exp[-\int_0^s\kappa_{e,\lambda}(x(v),t)dv]$.
A formal line-of-sight balance given a local source per metre
$j_\lambda$ and the first surface boundary is

$$
L_{\lambda,m}(0)=T_\lambda(s_\star)L_{\lambda,\mathrm{surface}}(s_\star)
+\int_0^{s_\star} T_\lambda(s)j_\lambda(s)\,ds .
$$

This is the attenuation/emission balance conditional on the source.
For scattering, that source generally depends on incident angular radiance
and the phase function. Frozen M02/M06 approximate the in-scatter source
by prescribed ambient illumination, a Henyey–Greenstein factor evaluated
at cosine 1 with $g=0$, and an effective solid angle. RGB boundary radiance
is Lambertian from prescribed irradiance and reflectance. The RGB kernel
uses absorption plus scattering out of the direct beam and a separate
path term. M06 applies a prescribed wavelength power law at each M05
midpoint. This is reduced-order source treatment without a solved
multiple-scattering field or a separately traced source-to-surface path.
[RGB transfer](../../m02/rgb_model.py) · [M06 radiance adapter](../../m06/adapters.py)

For the opaque LWIR surface, M03/M06 use
$\epsilon_\lambda B_\lambda(T_s)+(1-\epsilon_\lambda)L_{\lambda,\mathrm{refl}}$
with prescribed reflected blackbody background and absorption-only
isothermal slab emission via Planck. Segment ordering composes transport
from far to near. This is appropriate for the declared slab controls.
Surface temperature, spectral emissivity, reflected scene, multiple
scattering and true aerosol spectral absorption require independent
scope and calibration. Opaque in both bands is the geometric assumption.
Complete obstruction replaces the target boundary with the foreground one
and shortens the integration path; transmission toward the foreground
cannot restore target information. M06 verified that mutating a fully
hidden target changed no observation. Partial geometric support may
carry little usable contrast, including the checked thermal crossover.
[M06 verification V04–V07](../../m06/VERIFICATION_REPORT.md) · [LWIR transfer](../../m03/thermal_model.py)

Gain/exposure and channel response act on integrated spectral radiance,
followed by noise and clipping/quantization. The frozen response curves
and independent synthetic RNG streams are prescribed. Shared
environment, illumination, calibration, registration and timestamp errors
can still induce correlated residuals. The native M06 projection assumes
a common pinhole and time. Separate physical cameras need modality-specific
intrinsics/distortion, extrinsics and depth-aware registration, with
residual and field-of-view/occlusion validity characterized. Exposure
center, duration, clock offset/drift and delivery are distinct. A matched
header or shared renderer reference alone leaves the physical exposure
join uncertain. [Detector model](../../m06/adapters.py) · [T56 timing record](../fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md)

M05 maps a signed latent variable through a logistic before mapping to
nonnegative illustrative band coefficients. M08's effective 10 m burden
average yields direct transmission only at 550 nm and 11 µm under its
frozen coefficients. An arbitrary changed first-hit path needs qualified
spatial support and a spectral/radiance transfer or a scoped surrogate
with bounded error. Raising a 10 m transmittance to a length ratio
requires spatially uniform extinction on the same relevant support.
Even exact direct transmission leaves path radiance, target-background
contrast, clipping and task correctness unresolved.
[Parameter and observation limits](../tide-t84/FORECASTING_CAPABILITY_MATRIX.md)
