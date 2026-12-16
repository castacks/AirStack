# Claim limits and disposition

| Evidence tier | T87 disposition |
| --- | --- |
| Manufacturer specification | Reference camera identity, selected mode, band or QE anchors and stated noise specifications |
| Literature-supported optical physics | Liquid-water refractive indices, spherical scattering and radiance transport within the declared thin scenario |
| Numerical verification | Analytical clear path, independently evaluated Planck and slab references, Mie cross-checks, geometry and numerical tolerances |
| Simulation calibration | Analytical behavior verified. End-to-end detector transfer and forecast-to-task calibration remain open. |
| Physical calibration | Deferred to M12 HIL under the complete [T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md) |

Use **datasheet-parameterized SIL observation operator** for this evidence.
The program's calibrated SIL route still requires qualifying the simulated
detector interface for forecast-conditioned task evaluation. T87 supplies no
physical validation, empirical forecasting skill, real-world sensor accuracy
or detector and VO performance improvement.

**Disposition B.** The operator is verified in its declared scenario. The
issue-time M09 code likelihood and the M10 projection, code transfer and
candidate receipt remain unqualified.

**One proposed next task for Program Director review.** Qualify one
end-to-end synthetic issue-to-candidate record on the existing M09–M10
contract. Bind same-path pre-issue observations and a candidate through an
explicit code and projection transfer, independent geometry truth and a
witnessed synthetic clock. Stop at one admitted T08 receipt or a specific
interface refusal. The M12 physical bench remains deferred.
