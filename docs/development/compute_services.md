# Compute Services

Move inference or another HTTP API to a computer with the CPU, GPU, or memory
it needs. Each robot can use several named endpoints. Any subset of robots can
share an endpoint, and the same fleet can also have dedicated workers.
Compute Services are opt-in. The fleet supplies URLs and deployment assignments,
and your client and server define the API.

## How it fits with onboard and offboard profiles

AirStack's `offboard` Compose profile starts the ground station and
`robot-offboard`, which runs the offboard ROS stack entry once per robot.
`desktop_split` runs the onboard and offboard ROS services on the same
desktop. [Split fleet placement](fleets.md#split-placement-hosts) assigns
individual ROS stack entries to ground hosts through `hosts:`.

Compute Services define separate Compose projects for HTTP servers. One
project can serve several drones, and a dedicated compute computer can run
it with Docker Compose alone. A client can run in a full onboard stack or
in either half of a split stack. Both halves get the URLs for their robot
identity, so the client uses the same fleet assignment wherever it runs.
When a ground station also hosts a model, run its ROS services using the
usual profile and start the model project on that computer separately.

## How a ROS topic reaches a compute service

The ROS node that needs inference subscribes to the input topics and acts as
the HTTP client. It selects the messages it needs and encodes their data in
the format the API expects. The response goes back to that node, which can
publish a ROS result or consume the result directly.

```mermaid
flowchart LR
    camera["ROS camera topic"] --> client["ROS subscriber and HTTP client"]
    client -->|"HTTP request with image data"| worker["Compute service"]
    worker -->|"HTTP inference result"| client
    client --> result["ROS result topic or planner"]
```

For example, the disaster-dataset detector client gets an image from the
planner's ROS input and sends a base64 encoded PNG in JSON to `POST /detect`.
The server decodes the image and returns boxes and masks. The detector
receives image bytes through HTTP and needs no ROS connection. If your model
also needs data from depth, camera calibration, or odometry topics, have the
client subscribe to those topics and include the required fields, timestamps,
and frame IDs in the request. The client and server own the request schema.

The client can run onboard, or in an offboard ROS stack that already receives
the required topics. If those topics cross a split stack boundary, configure
that stack's ROS bridge to carry them. Compute Services supplies the API URL
and can deploy the server. The subscriber and request encoding are part of
your ROS node or a dedicated adapter.

## Configure a fleet

Add `compute_services` and per-robot `api_endpoints` in your
[fleet file](fleets.md). This example gives each robot its own detector and
lets both call a shared VLM. The VLM can be a server you already operate.

```yaml
# config/fleets/field_search.yaml
defaults:
  vehicle: quad_default
  stack: stacks/full_default

robots:
  robot_1:
    api_endpoints: {DETECTOR_URL: detector_1, VLM_URL: shared_vlm}
  robot_2:
    api_endpoints: {DETECTOR_URL: detector_2, VLM_URL: shared_vlm}

compute_services:
  workers:
    detector_1:
      host: compute-1
      compose: config/compute/detector/compose.yaml
      ports: {COMPUTE_SERVICE_PORT: 8200}
    detector_2:
      host: compute-2
      compose: config/compute/detector/compose.yaml
      ports: {COMPUTE_SERVICE_PORT: 8200}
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
# config/compute/detector/compose.yaml
services:
  detector:
    image: "${DETECTOR_IMAGE:?Set DETECTOR_IMAGE to your serving image}"
    ports:
      - "${COMPUTE_SERVICE_BIND_IP:?Set the host field-network IP}:${COMPUTE_SERVICE_PORT:?}:8200"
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
Compose interpolation file explicitly. The worker uses this file in place
of the AirStack checkout's `.env`. It can set its own `COMPOSE_PROFILES`
for services defined in the worker's Compose file. Supply values like
`DETECTOR_IMAGE` and `COMPUTE_SERVICE_BIND_IP` in that file or in the host shell.
The worker's `ports` entries set the corresponding `*_PORT` variables when the launcher
calls Compose. Use those variables in your Compose port mappings to let the
planner catch duplicate declared ports on a host. Keep credentials in the
client's secret store or host-local Compose secrets.

## Plan and run

```bash
airstack compute plan --fleet field_search
```

The plan prints placements and the URLs assigned to each robot. On a
compute computer with AirStack installed, select that computer's host label
to run its assigned projects on the local Docker engine.

```bash
airstack compute run --fleet field_search --host compute-1 -- up -d
airstack compute run --fleet field_search --host compute-1 --worker detector_1 -- ps
```

For a Docker-only computer, export a launcher for each managed host.

```bash
airstack compute plan --fleet field_search --output /tmp/field-search-workers
```

Use a new output directory when regenerating. Copy the relevant script to
each compute computer and make its Compose file, build context, and
referenced files available in the same relative locations. Run the launcher
from that deployment directory, or point `AIRSTACK_COMPUTE_ROOT` at it.

```bash
# On compute-1, from the deployment checkout, after providing its local settings
bash /path/to/compute-1.sh config --quiet
bash /path/to/compute-1.sh up -d
bash /path/to/compute-1.sh ps
```

Both commands run Compose once for each worker assigned to that host, with
the same stable project name for each worker. Use `logs --tail 50` to
inspect startup or `down` to stop the projects. To target one project, use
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
