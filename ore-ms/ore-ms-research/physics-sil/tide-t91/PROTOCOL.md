# T91 protocol

Baseline `7c075e64fe300edc89c3578124123d31e169d431`. Replay the sealed T90
issue (R/G/B/LWIR codes 547/505/353/2400) through its explicit T87
provider before generating candidate observations. Use identical T89 target,
range, support and nominal homogeneous fog, at burden 0.5 for the
candidate simulator. Keep this synthetic scene recipe outside inference.
Preserve T90's cutoff at 1.000 s and issue sample delivery at 0.998 s.
Observed candidate sample end is 3.000 s, delivery 3.003 s, and decision
3.005 s. These are authored event times. Measure software ordering
separately. No simulated forecast arrival is declared without a qualified
T08 publication.

Predeclare two realizations for the bounded current-image software check.
Use NumPy seeds 9101 for the primary and 9102 for a target-absent negative
with the same background and atmosphere. No fitting or threshold selection.
Independent labels are a 3 × 3 target square at PF1 rows 11–13 and columns
15–17 for primary, and zero target support for the negative. Require exact
label agreement and center error ≤1 px for a correct primary proposal,
with no issue on the negative. Path admission requires exact center
correspondence to 1e−12 px and range to 1e−9 m. Preserve all frontend
outputs, including refusals or off-ray proposals. These gates apply only to
the software fixture.

Run actual M09 on the guarded issue and on the unchanged matched positive
control. Audit checkpoint input tensors and forecast output shape. There
is no location head, so checkpoint retraining to produce a location falls
outside the authorized scope. Select the separate PF1 raster adapter
explicitly. Invoke B01/B02 and isolated A01 with supported rays and frozen
thresholds. Keep labels separate. Use actual T08 to assess available primary
context. T90's scenario optical mapping and conditioned provider have no
authority under the retained nominal M08 T08 policy. Send no T90 product
as an admitted envelope. Exercise T54 off and missing branches using the
actual primary A01 row and retain the frozen path-mismatch control separately.
Stop before forecast-conditioned fusion if actual admission is unavailable.

Require independent fresh run receipts and the raster/candidate bytes to match
under two Python hash seeds. Exclude only measured monotonic software times
from byte parity. Report software compatibility separately from calibration.
