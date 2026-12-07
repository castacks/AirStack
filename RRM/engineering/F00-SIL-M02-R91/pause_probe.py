"""Run-local EXP-001 diagnostic for the pinned paused launcher."""
import json
import os
from pathlib import Path
import runpy
import sys
import time

LAUNCH = Path("/isaac-sim/AirStack/simulation/isaac-sim/launch_scripts")
if os.environ.get("PLAY_SIM_ON_START") != "false":
    raise SystemExit("EXP-001 requires PLAY_SIM_ON_START=false")

sys.path.insert(0, str(LAUNCH))
import pegasus_app

create_app = pegasus_app.create_simulation_app
play_count = 0


def emit(event, **fields):
    print("EXP001 " + json.dumps(
        dict(event=event, monotonic_ns=time.monotonic_ns(), **fields),
        allow_nan=False,
    ), flush=True)


def saw_play(_event):
    global play_count
    play_count += 1
    emit("play", play_count=play_count)


def create_app_with_observer(*args, **kwargs):
    app = create_app(*args, **kwargs)
    # Kit must exist before importing its timeline. Keep the subscription alive.
    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    app_subscriptions.append(timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(
        int(omni.timeline.TimelineEventType.PLAY), saw_play
    ))
    emit("timeline_attached", playing=bool(timeline.is_playing()))
    return app


class ObservedPegasusApp(pegasus_app.PegasusApp):
    observed_world = None
    last_sample = None
    last_report_ns = 0

    def post_scene_prep(self, stage):
        prim = stage.GetPrimAtPath("/World/stage")
        emit("scene", requested=self.env_url, root_layer=stage.GetRootLayer().identifier,
             stage_prim_present=prim.IsValid())

    def post_step(self):
        from omni.isaac.core.world import World

        world = World.instance()
        if self.observed_world is None:
            self.observed_world = world
        state = (
            bool(self.timeline.is_playing()), float(self.timeline.get_current_time()),
            float(world.current_time), int(world.current_time_step_index),
            world is self.observed_world, play_count,
        )
        now = time.monotonic_ns()
        if state != self.last_sample or now - self.last_report_ns >= 1_000_000_000:
            emit("sample", playing=state[0], timeline_s=state[1], physics_s=state[2],
                 physics_step=state[3], same_world=state[4], play_count=state[5])
            self.last_sample = state
            self.last_report_ns = now


app_subscriptions = []
pegasus_app.create_simulation_app = create_app_with_observer
pegasus_app.PegasusApp = ObservedPegasusApp
runpy.run_path(str(LAUNCH / "example_one_px4_pegasus_launch_script.py"), run_name="__main__")
