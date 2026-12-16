# Verification and disposition

| Gate | Result |
| --- | --- |
| Fixed-ray signals and noise | Scalar spectral reference agrees within the predeclared tolerances at burden 0, 0.5 and 1. Code probability mass error is below 4.49 × 10⁻¹³. Clear-path and zero-shot controls passed. |
| Independent target visibility | Nine distinct adjacent first hits, with center at 10 m. The target mask agrees exactly with analytical geometry. |
| Frozen likelihood | The four issue codes were interior. The matched counterfactual decoded LWIR to 64.47 W m⁻² sr⁻¹ against the frozen grid's 53.87–56.43. Best joint maximum standardized residual was 15.15 σ versus the frozen 5 σ gate. |
| Causality and downstream | The issue contained only a simulated current observation and fixed path. There was no future acquisition or published forecast. M09, M08, T08, M10 and T54 were not executed for this record because the protocol stops on likelihood failure. Prior T88 admission and fallback results remain applicable only to their own controls. |
| Reproducibility and scope | Two fresh Python hash seeds produced byte-identical receipts. Focused tests and frozen M04–M10 and T54 package manifests passed. The T86 register, T87 model and T88 adapter and evidence remain unchanged. |

**Disposition C.** Geometric sampling qualifies and the frozen likelihood
is incompatible with the T87 signal and noise law. The evidence supports
synthetic geometry and likelihood verification. M12 HIL physical
calibration remains deferred under the [T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).
T87–T88 claim limits carry forward.

**One proposed Director action.** Authorize a T87-native encoded-observation
likelihood at the M08 conditioning boundary, with an explicit sensor-domain
identity. Verify one 10 m issue using that likelihood before considering
forecast-conditioned perception.

## Reproduce

Use the pinned [T87 CPU environment](../tide-t87/requirements.txt) and run
from this directory.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B qualify.py "$out/first.json"
PYTHONHASHSEED=31 python3 -B qualify.py "$out/repeat.json"
cmp "$out/first.json" "$out/repeat.json"
cmp "$out/first.json" receipt.json
python3 -B -m unittest -v test_qualification
```
