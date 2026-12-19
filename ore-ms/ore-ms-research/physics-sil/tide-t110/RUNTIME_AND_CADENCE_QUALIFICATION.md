# Runtime and cadence qualification

| Verification | Measured result | Disposition |
| --- | --- | --- |
| Platform and isolation | Existing RTX PRO 5000, Isaac 5.1 RC and exact R4 config image. New network-none worker failed during GPU initialization. Separate Kit processes on the existing container used a dedicated localhost ROS domain and scratch output. Operational simulator ID/start/restart state matched before and after. | **PASS** for bounded existing-container capability. Standalone isolated launch remains **FAIL** at preflight. |
| CPU timing and measured overhead | M11-R1 replay took 3.512 s measured compute and 143,552 KiB peak RSS. Fusion frontend p50/p95/p99 were 0.118/0.172/0.232 ms over 5,184 calls. T105 rerender host wall time was 69.234 s including Kit startup for 121 frames. | **PASS** for recorded scopes. **INCONCLUSIVE** for IS06 representative fleet overhead, full throughput and transport failure telemetry. |
| Frozen R4 native ROS startup | Three startup native events had the exact same binary32 duration. The worker stopped at NO_MATCHING_CLOCK_CALLBACK before the formal 21-epoch window. A zero process exit did not override the failed phase journal. | **INCONCLUSIVE** for fresh exact cadence. A current delivery failure is separate from the prior historical stamp interval. |
| Native accumulator diagnostic | 34 consecutive explicit steps, one witnessed event each. Both native clocks matched the fixed-step sum at all 34 snapshots. Host step-call intervals ranged 6.121–13.531 ms. | **PASS** for root-cause isolation. Host-call duration variability does not enter the native accumulator. This diagnostic did not exercise ROS publication. |
| Retained ROS representation | Recomputed all 12 retained callback stamps in the direct two-bracket diagnostic from native events. Historical R4 ticks 10/11 were 1,300,000,019 and 1,400,000,020 ns, with the 100,000,001 ns difference reproduced by native duration and endpoint truncation. | **FAIL** for frozen exact cadence. No new exact endpoint receipt was produced. |

The new startup failure does not support a broad claim about ROS
delivery quality. On the historical retained brackets, successful
clock deliveries already carried the biased native accumulator,
so scheduling, callback arrival and recorder behavior cannot explain
the historical numerical offset. [Native evidence](results.json)
