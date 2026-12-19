"""Native post-step and accumulator witness without a ROS delivery claim."""
import json
from pathlib import Path
import sys
from time import monotonic_ns


def run(stage,output):
    from isaacsim import SimulationApp
    from physics_witness_r4 import PostStepLog
    output.mkdir()
    app = SimulationApp({"headless":True,"renderer":"RaytracedLighting"})
    try:
        from isaacsim.core.api import World
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.core.simulation_manager.impl import acquire_simulation_manager_interface
        import omni.physx
        import omni.timeline
        import omni.usd
        if not omni.usd.get_context().open_stage(str(stage)):
            raise RuntimeError("Cannot open pinned R1 stage")
        app.update()
        world = World(physics_dt=.1,rendering_dt=.1,stage_units_in_meters=1.)
        witness = PostStepLog(output,omni.physx.get_physx_interface())
        world.reset()
        clock = acquire_simulation_manager_interface()
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        timeline.commit()
        with (output/"steps.jsonl").open("w") as stream:
            for i in range(34):
                before = witness.counters()[0]
                start = monotonic_ns()
                world.step(render=False)
                end = monotonic_ns()
                event = witness.latest()
                if not (event["sequence"]==before+1 and start<event["monotonic_ns"]<end):
                    raise RuntimeError("One-to-one physics witness missing")
                stream.write(json.dumps({"index":i,"event":event,"host_start_ns":start,"host_end_ns":end,
                    "manager_steps":SimulationManager.get_num_physics_steps(),
                    "simulation_time_s":SimulationManager.get_simulation_time(),
                    "monotonic_simulation_time_s":clock.get_simulation_time_monotonic()})+"\n")
                stream.flush()
    finally:
        app.close()


if __name__=="__main__":
    run(*(Path(a).resolve() for a in sys.argv[1:3]))
