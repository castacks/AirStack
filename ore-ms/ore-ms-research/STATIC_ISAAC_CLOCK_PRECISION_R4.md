# Native Isaac clock precision at 10 Hz

1 December 2026 UTC. M11 / Phase IV / R4 / INT-17. **Disposition B — native platform limitation for the frozen single-physics-step, 10 Hz protocol on the pinned Isaac Sim 5.1 runtime.** The native writer passed. The cadence run failed at the first measured interval, and the geometry receipt remained gated. A repeat with the supported settings below cannot resolve the precision limit.

## Sealed observation

The source run at `d67d61f4472e342962c3f1918053b5a05d208e37` used Isaac Sim `5.1.0-rc.19+release.26219.9c81211b.gl`. Its retained evidence is under `/root/ore-ms-artifacts/r4-clock-delivery.wTnZhpew`. The source manifest SHA-256 is `053c15153b87d26bfa8cb8a6972e9d2f74f397d0c7664cce40a48dc26f49981d`. The frozen `cadence/cadence-result.json` still records `FAIL` and `NONEXACT_INTERVAL` at tick 11.

| Measured tick | Witnessed native step count | Native simulation time and graph timestamp (s) | Raw ROS timestamp (ns) | Matching callbacks retained |
| --- | ---: | ---: | ---: | ---: |
| 10 | 13 | 1.3000000193715096 | 1300000019 | 5 |
| 11 | 14 | 1.4000000208616257 | 1400000020 | 3 |

The observed interval was **100000001 ns** against the required **100000000 ns**. The 21-epoch window ended after its second measured epoch. The two-second endpoint was never sampled. Physics counts and native times stayed fixed during each zero-delta render and callback poll.

## Origin and propagation of the error

1. The packaged `World.step(render=False)` path calls the PhysX simulation interface with the Physics Context's step duration. The Physics Context sets an integer scene rate with `int(1.0 / dt)`, so the requested `0.1 s` config resolves to 10 steps per second. All 14 retained PhysX events, including setup, report `0.10000000149011612 s`. The callback value is exactly the IEEE 754 binary32 representation of `0.1`, bits `0x3dcccccd`, or `13421773 / 134217728 s`. The native callback is the first measured boundary with the nanosecond-scale error. [Packaged API documentation](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.api/docs/index.html) · [Post-step witness](static-isaac-geometry-r4/physics_witness_r4.py)
2. The tagged 5.1 Simulation Manager receives a `float` physics-event duration and adds it to two `double` accumulators. The two witnessed timestamps are exactly 13 and 14 copies of the recorded duration, and the binary64 accumulation introduces no additional error over the retained prefix. The native step already takes **100000001.490116119384765625 ns**. The graph reads the monotonic accumulator, and its output and the publisher input match that value at each render. The USD timeline playhead is separate and stayed fixed through the two measurement brackets. [Simulation Manager step callback](https://github.com/isaac-sim/IsaacSim/blob/v5.1.0/source/extensions/isaacsim.core.simulation_manager/plugins/isaacsim.core.simulation_manager/PluginInterface.cpp#L522-L545) · [Simulation Time node](https://github.com/isaac-sim/IsaacSim/blob/v5.1.0/source/extensions/isaacsim.core.nodes/nodes/OgnIsaacReadSimulationTime.cpp#L48-L71)
3. The ROS bridge multiplies each timestamp by `1e9` and truncates it to integer nanoseconds before filling the ROS seconds and nanoseconds fields. The scaled endpoint values are approximately `1300000019.3715096` and `1400000020.8616257` ns. Truncating each independently yields the sealed raw integers. Thus the final whole-nanosecond discrepancy appears at bridge encoding, from a time-step bias already present before publication. The subscriber retains the integer fields, and the cadence checker subtracts the accepted raw epochs exactly. Neither the executor nor arrival time enters the timestamp calculation. [Bridge conversion](https://github.com/isaac-sim/IsaacSim/blob/v5.1.0/source/extensions/isaacsim.ros2.bridge/library/backend/Ros2Message.cpp#L141-L149) · [ROS Time fields](https://github.com/ros2/rcl_interfaces/blob/jazzy/builtin_interfaces/msg/Time.msg) · [Cadence check](static-isaac-geometry-r4/explicit_clock_r4.py)

The offline recheck reproduced the bridge conversion and matched the retained wire callbacks for all 11 brackets. It also reproduced the native accumulators from the 14 recorded step durations using exact rational arithmetic. The matching upstream source explains the observed behavior on the recorded release candidate. Thirteen cadence and sealed-geometry tests passed, and all frozen M05–M08 package and experiment-plan hashes verified. The analysis evidence is under `/root/ore-ms-artifacts/r4-clock-precision.4edkp18r` with manifest SHA-256 `a92190629c27b415d4285d924e73cf22e288bce9c5ba2be6a835944ef4e746d4`.

## Configuration and retest decision

The adjacent binary32 values around 0.1 s correspond to **99999994.0395355224609375 ns** and **100000001.490116119384765625 ns**. Both differ from the required interval by more than 1 ns. With separate integer truncation at each endpoint, the integer difference differs from the unquantized interval by less than 1 ns. Binary64 multiplication and accumulation errors at the fresh-run time scale are far smaller than the 0.49 ns remaining margin. An alternative fixed binary32 step or a different epoch phase cannot satisfy even one exact 100 ms interval in this one-step protocol. Over 20 steps the observed step size gives about 29.8 ns of excess native time before bridge encoding.

| Supported configuration | Effect on the frozen protocol |
| --- | --- |
| Set the fixed physics rate with the scene attribute or step-size API | 10 Hz already selects the nominal 100 ms physics duration. Other integer rates change the duration. The binary32 adjacency bound also excludes a nearby input chosen through a floating-point API. |
| Faster physics with a slower render or publish rate | Isaac supports distinct rates. Grouping multiple native steps into each 100 ms epoch would violate the one-step and counter-invariance gates for the current brackets. |
| Timeline target rate, USD time codes, playback tick or physics-step trigger | These affect scheduling and graph execution. The existing publisher still reads the physics-driven Simulation Manager clock, whose measured bias exists before rendering or publication. |
| Reset-on-stop or frame-reference lookup | Reset selects a resettable accumulator fed by the same duration. A rational frame key looks up stored native time and still outputs a double. The two accumulators were equal at both measured endpoints. |

[Physics and rendering rates](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/physics/simulation_fundamentals.html) · [Publish-rate settings](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_publish_rate.html) · [Clock-reader inputs](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.nodes/docs/ogn/OgnIsaacReadSimulationTime.html)

A targeted live retest is unjustified on the pinned path. A retest would become meaningful if primary evidence identified a different supported native physics clock that preserves one independently witnessed step per bracket and supplies the required exact ROS epochs. This disposition is scoped to the pinned native path and frozen protocol.
