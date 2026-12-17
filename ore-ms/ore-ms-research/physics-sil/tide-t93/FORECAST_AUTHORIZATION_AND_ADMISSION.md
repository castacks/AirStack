# Forecast authorization and admission

| Boundary | Result |
| --- | --- |
| Producer | A separately selected policy pins the T90 likelihood/conditioning source, frozen M08 inputs, T87 model data and the candidate publication adapter. The model and configuration hashes derive from the committed manifest and mapping. |
| Forecast scope | Joint, unflagged +2 s spectral direct-transmission marginal. The policy pins the T87 domain, both 10 m paths, 550/11,000 nm spectral identities, 128 equal-weight samples and the existing ESS gate. Actual T54 consumption uses the RGB 550 nm receipt. |
| Spectral check | Independently reproduced the existing T90 550 nm and 11 µm quantiles. Verified primary 550 nm samples against T87 spectral transmission. The scale is the declared 1× fog assumption. |
| Primary | T92 A01 issued (16,12) on the matched 10 m ray. ESS 170.20. T08 returned `ADMITTED / causal_context`; T54 returned `retained`, preserving the A01 bytes. |
| Negative controls | The nominal policy and changed producer/map identities returned `forecast_producer`. A changed path returned `forecast_path`. Missing and late contexts preserved A01, as did the disabled consumer. |

Issue cutoff was 1.000 s on the synthetic clock. The receiver independently
hashed the published bytes at synthetic time **1.200619 s**, derived
from recorded monotonic elapsed time. This preceded the 2.996 s RGB
exposure start. The authored exposure ended at 3.000 s and A01 decided at
3.005 s. Target raster generation began after the real-time exposure
boundary. Authored event times do not measure detector execution latency.
The two fresh runs reproduced decisions, forecast samples, the scoped
policy and paired metrics. Actual timestamp-dependent fields vary.
[Witnessed receipt](admission.json) · [Candidate policy](authorization.json)

## Reproduce

Use the [T87 CPU dependencies](../tide-t87/requirements.txt) and Linux with
Landlock ABI 4 or later.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
python3 -B study93.py --enable-t90-t08 "$out/first"
cmp evaluation.json "$out/first/evaluation.json"
cmp authorization.json "$out/first/authorization.json"
python3 -B -m unittest -q test_verification
MPLBACKEND=Agg python3 -B plot.py
```

Raw primary and replay artifacts are retained in `/root/ore-ms-artifacts/t93.1r6H7j/`.
