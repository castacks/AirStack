"""Observe native state and events independently of the Replicator writer."""
import time

import carb
import omni.graph.core as og
import omni.physx
import omni.timeline
import omni.usd
from isaacsim.core.nodes.bindings import _isaacsim_core_nodes
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Tf, Usd


class Witness:
    def __init__(self, context, stage, product_path):
        self.stage = stage
        self.product_path = product_path
        self.settings = carb.settings.get_settings()
        self.timeline = omni.timeline.get_timeline_interface()
        self.resolver = _isaacsim_core_nodes.acquire_interface()
        self.events = []
        self.steps = 0
        self._render = context.get_rendering_event_stream().create_subscription_to_pop(self.on_render)
        self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self.on_change, stage)
        self._physics = omni.physx.get_physx_interface().subscribe_physics_step_events(self.on_step)

    def on_render(self, event):
        self.events.append({"ns": time.monotonic_ns(), "event": "render", "type": event.type,
                            "payload": {str(key): str(value) for key, value in event.payload.get_dict().items()}})

    def on_change(self, event, _sender):
        paths = [str(path) for path in event.GetChangedInfoOnlyPaths() if str(path).startswith("/Probe")]
        if paths:
            self.events.append({"ns": time.monotonic_ns(), "event": "usd_change", "paths": paths})

    def on_step(self, _dt):
        self.steps += 1

    def snapshot(self, keys, translation):
        dispatcher = og.get_node_by_path("/Render/PostProcess/SDGPipeline/PostProcessDispatcher")
        ref = [dispatcher.get_attribute(f"outputs:referenceTime{suffix}").get()
               for suffix in ("Numerator", "Denominator")] if dispatcher and dispatcher.is_valid() else None
        return {"ns": time.monotonic_ns(), "settings_store": {key: self.settings.get(key) for key in keys},
                "paused": not self.timeline.is_playing() and not self.timeline.is_stopped(),
                "usd_translation": list(translation.Get()),
                "usd_aa": {path: self.stage.GetPrimAtPath(path).GetAttribute("omni:rtx:post:aa:op").Get()
                           for path in (self.product_path, "/Render/OmniverseGlobalRenderSettings")},
                "native_hex": float(SimulationManager.get_simulation_time()).hex(),
                "physics_manager_count": SimulationManager.get_num_physics_steps(),
                "physics_events_seen": self.steps, "dispatcher_reference": ref}

    def resolve(self, ref):
        observed = self.resolver.get_sim_time_at_time(tuple(ref))
        return None if observed is None else float(observed).hex()
