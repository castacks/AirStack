# T87 | RGB–LWIR observation modeling for SIL

**Disposition B.** The datasheet-parameterized operator is numerically verified for
the declared liquid-water fog fixture. Frozen M09 correctly abstains on T87 input.
Frozen M10 consumes test representations and T54 preserves the baseline when a
qualified forecast is absent. A forecast-conditioned evaluation still needs an
admitted sensor-to-code and issue-to-candidate interface.

| Resource | Contents |
| --- | --- |
| [Protocol](PROTOCOL.md) | Scope, frozen dependencies, thresholds and reproduction |
| [Spectral extinction](SPECTRAL_EXTINCTION_MODEL.md) | Water optical constants, Mie cross sections and forecast burden |
| [Sensor specifications](RGB_LWIR_SENSOR_SPECIFICATIONS.md) | Reference hardware, modes and noise assumptions |
| [Derivation](OBSERVATION_OPERATOR_DERIVATION.md) | First-hit transport, detector signals and architecture |
| [Parameter provenance](PARAMETER_PROVENANCE_REGISTER.md) | Sources and applicability |
| [Numerical verification](FOUR_REGIME_VERIFICATION.md) | Four-regime evidence and Section 10 requirements |
| [Interface readiness](M09_M10_EVALUATION_READINESS.md) | Frozen entry points, admissions and relevance to VO |
| [Claim limits](CALIBRATED_SIL_CLAIM_LIMITS.md) | Disposition, M12 deferral and one proposed next task |

Baseline `7451042215cd17fcbee9de893fdb8043eb693b69`.
