"""EXP-001 prefix between the R95 asset-root hook and the R91 pause probe."""
import pegasus_app


class SceneOnlyPegasusApp(pegasus_app.PegasusApp):
    def __init__(self, *args, **kwargs):
        # The existing launcher passes these by keyword. The paused experiment
        # needs the original world and scene, without vehicle or sensor graphs.
        kwargs.update(drone_configs=(), enable_camera=False, enable_lidar=False)
        super().__init__(*args, **kwargs)


pegasus_app.PegasusApp = SceneOnlyPegasusApp
