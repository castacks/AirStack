"""EXP-002 prefix between the R97 diagnostic and unchanged R91 pause probe."""
import os
from pathlib import Path
import re
import time

import pegasus_app

r98_token = os.environ["RRM_CLOSE_TOKEN"]
if not re.fullmatch(r"[0-9a-f]{32}", r98_token):
    raise SystemExit("EXP-002 requires a fresh 32-character hex close token")
r98_request = Path(f"/tmp/rrm-exp002-{r98_token}.close")
if r98_request.exists():
    raise SystemExit("EXP-002 close request already exists")
if any(os.environ.get(key) != value for key, value in {
    "PLAY_SIM_ON_START": "false",
    "ISAAC_SIM_HEADLESS": "true",
    "ISAAC_SIM_LIVESTREAM": "false",
}.items()):
    raise SystemExit("EXP-002 requires the approved paused headless settings")

r98_create = pegasus_app.create_simulation_app


def r98_create_without_fast_shutdown():
    return r98_create(launch_config={"headless": True, "fast_shutdown": False})


class OrderlyCloseApp(pegasus_app.PegasusApp):
    def run(self):
        sample = self.post_step

        def sample_then_check_request():
            sample()
            if r98_request.is_file():
                print(f"EXP002 close_accepted monotonic_ns={time.monotonic_ns()}", flush=True)
                # PegasusApp.run then stops the timeline and calls SimulationApp.close().
                self.stop_sim = True

        self.post_step = sample_then_check_request
        return super().run()


pegasus_app.create_simulation_app = r98_create_without_fast_shutdown
pegasus_app.PegasusApp = OrderlyCloseApp
