"""Independent frozen-archive overlap checks for the new scorer."""
import argparse
import json
import os
from pathlib import Path

import numpy as np

from scoring import Calibration, Cohort, HERE, REFERENCE, observations, t74, zero_shot


def validate(run):
    archived = json.loads((HERE.parent/"tide-t74/results.json").read_text())
    times,lines,z,x = t74.load(run)
    # The full input digest was verified above. Evict this private historical
    # download's cache before returning the GPU workflow to DNS.
    for path in (run/"frames").glob("frame*.pt"):
        fd = os.open(path,os.O_RDONLY)
        try:
            os.posix_fadvise(fd,0,0,os.POSIX_FADV_DONTNEED)
        finally:
            os.close(fd)
    development = (times>=40)&(times<45)
    slab = z<64
    ages = times/REFERENCE
    calibrated = Calibration(np.arange(development.sum()),ages[development],
                             lines[development][:,slab],x[slab]).fit()
    frozen = zero_shot()
    for key in ("dc","means","sd","power","speed","tau_s","tau_st"):
        np.testing.assert_allclose(getattr(calibrated,key),getattr(frozen,key),rtol=1e-13,atol=1e-14)
    assert calibrated.boundary == archived["boundary"]
    obs = observations(lines,x)
    coeff = np.fft.rfft(lines,axis=-1)/256
    hold = times>=45
    whole = Cohort(np.flatnonzero(hold),ages[hold],coeff[hold],obs[:,hold],x,frozen)
    metric,lags = whole.estimate(diagnostics=True)
    reference = archived["cohorts"]["holdout"]
    error = []
    for actual,expected in zip(lags,reference["temporal"],strict=True):
        assert actual["lag"]==expected["lag"] and actual["pairs"]==expected["pairs"]
        for key in ("band","quadrature","rho","aggregation"):
            np.testing.assert_allclose(actual[key],expected[key],rtol=1e-12,atol=1e-13)
            error.append(float(np.max(abs(np.asarray(actual[key])-expected[key]))))
        for model in ("S","ST"):
            for key in ("band","rho","aggregation","crps","innovation_corr"):
                np.testing.assert_allclose(actual[model][key],expected[model][key],
                                           rtol=1e-12,atol=1e-13)
                error.append(float(np.max(abs(np.asarray(actual[model][key])-expected[model][key]))))
    expected = archived["summaries"]["holdout"]
    np.testing.assert_allclose(metric,[expected["S"],expected["ST"]],rtol=1e-12,atol=1e-13)
    np.testing.assert_allclose(whole.spatial_dns,reference["spatial_dns"],atol=1e-12)
    np.testing.assert_allclose(whole.spatial_model,reference["spatial_model"],atol=1e-12)
    return dict(frames=len(times),verified_frame_hashes=len(times),archive_index_sha256=t74.INDEX_HASH,
                native_ledger_sha256=t74.LEDGER_HASH,compared_holdout_lags=len(lags),
                archived_parameters_reproduced=True,archive_metrics_reproduced=True,
                max_comparison_error=max(error),holdout_metric_improvements=(metric[0]-metric[1]).tolist())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("receipt",type=Path)
    args=p.parse_args()
    args.receipt.write_text(json.dumps(validate(args.run),indent=2,allow_nan=False)+"\n")
