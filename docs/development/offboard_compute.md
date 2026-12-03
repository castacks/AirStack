# Offboard Compute

Move inference or another HTTP API to a computer with the CPU, GPU, or memory
it needs. Each robot can use several named endpoints. Any subset of robots can
share an endpoint, and the same fleet can also have dedicated workers.
Offboard compute is opt-in. The fleet supplies URLs and deployment assignments,
and your client and server define the API.

## Configure a fleet

Add `offboard_compute` and per-robot `offboard_endpoints` in your
[fleet file](fleets.md). This example gives each robot its own detector and
lets both call a shared VLM. The VLM can be a server you already operate.

```yaml
# config/fleets/field_search.yaml
defaults:
  vehicle: quad_default
  stack: stacks/full_default

robots:
  robot_1:
    offboard_endpoints: {DETECTOR_URL: detector_1, VLM_URL: shared_vlm}
  robot_2:
    offboard_endpoints: {DETECTOR_URL: detector_2, VLM_URL: shared_vlm}

offboard_compute:
  workers:
    detector_1:
      host: compute-1
      compose: config/offboard/detector/compose.yaml
      ports: {OFFBOARD_API_PORT: 8200}
    detector_2:
      host: compute-2
      compose: config/offboard/detector/compose.yaml
      ports: {OFFBOARD_API_PORT: 8200}
  endpoints:
    detector_1: {worker: detector_1, url: "http://compute-1:8200"}
    detector_2: {worker: detector_2, url: "http://compute-2:8200"}
    shared_vlm: {url: "https://models.example.org/v1"}
```

The host label selects a launcher. Each URL must use an address and port
reachable **from the robot or ROS stack container that calls it**. Set the
plan's URL explicitly, using the API's expected base path. Use a short hostname
or deployment label for each worker host.

| Layout | Configuration |
| --- | --- |
| One server for the whole fleet | Give every robot the same endpoint name. Declare its worker once, or supply only a URL for an existing server. |
| One compute computer per drone | Reuse the same Compose file and port. Give each worker its own host and endpoint URL. |
| Several workers on one computer | Use the same host label and give each worker a distinct published port. Update the endpoint URLs to match. |
| Several APIs in one Compose project | Use one worker with multiple ports and let multiple endpoints reference it. |

## Bring your own server

The worker's `compose` file is a standalone Docker Compose project. It can
start a model server from an image or build it, mount weights and configuration,
configure GPUs, and define a health check. Use a distinct Compose service
identity per project by letting Compose name the containers. For a detector
with a single HTTP server, a template in your checkout could look like this.

```yaml
# config/offboard/detector/compose.yaml
services:
  detector:
    image: "${DETECTOR_IMAGE:?Set DETECTOR_IMAGE to your serving image}"
    ports:
      - "${OFFBOARD_BIND_IP:?Set the host field-network IP}:${OFFBOARD_API_PORT:?}:8200"
```

The image in this example has an entrypoint that listens on port 8200
inside the container. Adapt that entrypoint, image, mounts, and GPU settings
to your server. For the disaster-dataset detector, use the image and weights
needed by `search_baselines.detector_server`. The planner uses `DETECTOR_URL`
as its base URL and calls `/detect` and `/health` on it. Its VLM and ITM
clients can likewise consume `VLM_URL` and `ITM_URL`. A ROS-based mapper
that subscribes to topics belongs with the ROS stack or its module.

Worker paths are relative to the deployment checkout. You can add
`env_file: config/local/detector.env` to a worker to pass a host-local
Compose interpolation file explicitly. Supply values like `DETECTOR_IMAGE`
and `OFFBOARD_BIND_IP` in that file or in the host shell. The worker's
`ports` entries set the corresponding `*_PORT` variables when the launcher
calls Compose. Use those variables in your Compose port mappings to let the
planner catch duplicate declared ports on a host. Keep credentials in the
client's secret store or host-local Compose secrets.

## Plan and run

```bash
airstack offboard plan --fleet field_search
airstack offboard plan --fleet field_search --output /tmp/field-search-workers
```

The first command prints placements and the URLs assigned to each robot.
The second also writes one script per managed host. Use a new output directory
when regenerating. Copy the relevant script to each compute computer and make
its Compose file, build context, and referenced files available in the same
relative locations. The compute computer only needs Docker Compose and the
dependencies of your chosen server. Run the launcher from the deployment
checkout, or point `AIRSTACK_OFFBOARD_ROOT` at that directory.

```bash
# On compute-1, from the deployment checkout, after providing its local settings
bash /path/to/compute-1.sh config --quiet
bash /path/to/compute-1.sh up -d
bash /path/to/compute-1.sh ps
```

The launcher runs Compose once for each worker assigned to that host, with a
stable project name for each worker. Use `logs --tail 50` to inspect startup or
`down` to stop the projects. To target one project, use a command such as
`bash /path/to/compute-1.sh --worker detector_1 ps`. API-only endpoints have
no launcher.

Launch the robot stack with `airstack up --fleet field_search` and your usual
hardware or simulation options. The robot's AirStack shell exports each
configured `*_URL` for that robot, including for a split stack tenant. Have the
client read the corresponding variable or pass it to a ROS parameter from your
stack. The clients still decide how to handle request timeouts and unavailable
services.

To disable a managed worker, run `--worker detector_1 down` with its existing
launcher and set `enabled: false` on that worker. Replan and restart the
affected stack clients to apply the new URLs. A binding to a disabled worker
exports an empty string. An unmapped variable is left alone.

If a client cannot connect, check the exact URL in its AirStack shell, then
probe it from that same container. For the detector example, check
`curl --fail --max-time 5 "$DETECTOR_URL/health"` before sending a frame.
Check the worker's logs for model loading errors, and check the host port and
field-network firewall if the container is up but unreachable.
