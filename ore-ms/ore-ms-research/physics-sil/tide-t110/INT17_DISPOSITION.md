# INT-17 definitive disposition

**FAIL on the frozen native cadence criterion.** INT-17 remains OPEN /
HOLD overall because the failure blocks the sealed observation/TF
route. Root cause is resolved for the pinned native timing path.

| Boundary | Direct result |
| --- | --- |
| Native step | Nominal 0.1 s is delivered as binary32 `0x3dcccccd`, or 100,000,001.490116119 ns. The new 34-step diagnostic matches both native accumulators to the exact step sum. |
| Published representation | Historical graph and ROS clocks tracked that biased value. Truncating each endpoint produces unequal **integer increments of +1 or +2 ns**, even with a constant native step. Thirteen and fourteen summed steps produce the historical R4 100,000,001 ns difference. |
| Accumulation and observation limits | The native bias is systematic and cumulative at +1.490116119 ns per step. Quantization of each endpoint is less than 1 ns. At the observed phase, 20 steps predict +29.802322 ns native and +30 ns wire excess. The fresh native diagnostic is not a 21-epoch ROS observation test. The current startup callback failure is separate. |

An integer-tick clock cannot legitimately relabel the measured state
as exact physical simulator time. The pinned single-step configuration
has no admissible exact-duration correction. Changing the underlying
physics time source exceeds T110 restrictions. The current
implementation fails the exact rule, and the next closure action
requires a Director decision on a route-scoped tolerance.

## Exact proposed amendment for separate approval

> For this pinned R4 native clock path only, retain 21 witnessed
> measurement epochs, one native step per bracket and the original
> render, publisher, recorder and TF association checks. Using unchanged
> raw integer ROS timestamps, require every adjacent interval to be
> within **2 ns absolute of 100,000,000 ns** and the tick-10 to tick-30
> interval to be within **30 ns absolute of 2,000,000,000 ns**.
> Bracket-local RGB/depth/reference-time and TF stamp association
> remains exact. Preserve the native-duration witness, unchanged raw
> stamps and all callback delivery/failure evidence. Apply this
> acceptance only to the named image and nominal physics configuration.

A 1 ns interval tolerance fails for the demonstrated representation.
The proposed bounds cover the constant native-step bias plus endpoint
truncation at this short window. They permit tolerance for a schedule
interval, not for timestamp equality, relabeling, host delivery or
long-running clock drift. **Closure test after separate approval**:
first requalify the single-publisher startup receipt, then rerun the
full 21-epoch sealed paired geometry/TF capture under the revised
route criterion. Until then the original FAIL stands.
