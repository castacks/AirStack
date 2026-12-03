# Inference Servers

Run inference on a computer with the CPU, GPU, or memory it needs, or have
robots call an API that's already running. Each robot can use several named
endpoints. Robots can share a server, have dedicated servers, or mix both.
Inference server deployment is opt-in.

## How it fits with onboard and offboard profiles

AirStack's `offboard` Compose profile starts the ground station and
`robot-offboard`, which runs the offboard ROS stack entry once per robot.
`desktop_split` runs the onboard and offboard ROS services on the same
desktop. [Split fleet placement](fleets.md#split-placement-hosts) assigns
individual ROS stack entries to ground hosts through `hosts:`.

An inference server can serve several drones, and a dedicated computer can run
it with Docker Compose alone. A client can run in a full onboard stack or
in either half of a split stack. Both halves get the URLs for their robot
identity, so the client uses the same fleet assignment wherever it runs.
When a ground station also hosts a model, run its ROS services using the
usual profile and include the inference server in the fleet's host assignments.

## Start the fleet

Set each inference server's `host` in the fleet file to the short hostname
of the computer that should run it. Bring up the fleet as usual.

```bash
airstack up --fleet field_search
```

AirStack starts the enabled inference servers assigned to this computer
before starting the robot and simulator services. When a server defines a
Docker health check, AirStack waits for it to pass. Each robot gets the
endpoint URLs assigned to it in the fleet. For a dedicated inference computer,
run the same fleet file there and start just its servers.

```bash
# On a dedicated inference computer
airstack up --fleet field_search --inference-only
airstack down --fleet field_search --inference-only
```

Start servers on any dedicated computers before starting the fleet's ROS
clients. By default AirStack matches the machine's short hostname. Set
`AIRSTACK_INFERENCE_HOST` when the fleet uses a different label for that
machine. Use `airstack down --fleet field_search` to stop the fleet and that
computer's inference servers together.

## How a ROS topic reaches an inference server

The ROS node that needs inference subscribes to the input topics and acts as
the HTTP client. It selects the messages it needs and encodes their data in
the format the API expects. The response goes back to that node, which can
publish a ROS result or consume the result directly.

```mermaid
flowchart LR
    camera["ROS camera topic"] --> client["ROS subscriber and HTTP client"]
    client -->|"HTTP request with image data"| server["Inference server"]
    server -->|"HTTP inference result"| client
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
that stack's ROS bridge to carry them. The fleet supplies the API URL
and can deploy the server. The subscriber and request encoding are part of
your ROS node or a dedicated adapter.

## Configure a fleet

Add `inference` and per-robot `api_endpoints` in your
[fleet file](fleets.md). This example shares one detector on the computer
named `compute-1` and one VLM that is already running elsewhere.

```yaml
# config/fleets/field_search.yaml
defaults:
  vehicle: quad_default
  stack: stacks/full_default

robots:
  robot_1:
    api_endpoints: {DETECTOR_URL: detector, VLM_URL: shared_vlm}
  robot_2:
    api_endpoints: {DETECTOR_URL: detector, VLM_URL: shared_vlm}

inference:
  servers:
    detector:
      host: compute-1
      compose: config/inference/detector/compose.yaml
      ports: {INFERENCE_PORT: 8200}
  endpoints:
    detector: {server: detector, url: "http://compute-1:8200"}
    shared_vlm: {url: "https://models.example.org/v1"}
```

Each URL must use an address and port reachable **from the robot or ROS stack
container that calls it**. Use the server's LAN address or reachable DNS name
and the published port. Include a base path if the client expects one.

| Layout | Configuration |
| --- | --- |
| One server for the whole fleet | Give every robot the same endpoint name. Declare its server once, or supply only a URL for an existing server. |
| One compute computer per drone | Reuse the same Compose file and port. Give each server its own host and endpoint URL. |
| Several servers on one computer | Use the same host label and give each server a distinct published port. Update the endpoint URLs to match. |
| Several APIs from one server | Declare each published port and let multiple endpoints reference the server. |

## Define the API

Use whichever HTTP API your client and server agree on. The fleet sets the
base URL. The server code defines routes, request bodies and responses, and
the ROS client implements that contract. With a hosted API, use the provider's
contract and configure its key in the client environment or secret store.

For example, the disaster-dataset detector uses a custom `POST /detect`
request with a base64 image and detection settings in JSON. A separate VLM
client can send OpenAI-style requests to `/chat/completions`. Other clients
can use their own routes, input encodings, and responses. An endpoint with
only a `url` assigns an API that is already running. It creates no container.

## Bring your own server

The server's `compose` file tells Docker what to run. It specifies the serving
image, model weights, GPU settings, and any supporting containers. Let Compose
name the containers so multiple copies can run on one computer. For a detector
that runs in one container, a template in your checkout could look like this.

```yaml
# config/inference/detector/compose.yaml
services:
  detector:
    image: "${DETECTOR_IMAGE:?Set DETECTOR_IMAGE to your serving image}"
    ports:
      - "${INFERENCE_BIND_IP:?Set the host field-network IP}:${INFERENCE_PORT:?}:8200"
```

The image in this example has an entrypoint that listens on port 8200
inside the container. Adapt that entrypoint, image, mounts, and GPU settings
to your server. For the disaster-dataset detector, use the image and weights
needed by `search_baselines.detector_server`. The planner uses `DETECTOR_URL`
as its base URL and calls `/detect` and `/health` on it. Its VLM and ITM
clients can likewise consume `VLM_URL` and `ITM_URL`. A ROS-based mapper
that subscribes to topics belongs with the ROS stack or its module.

Server paths are relative to the deployment checkout. You can add
`env_file: config/local/detector.env` to a server to pass a host-local
Compose interpolation file explicitly. The server uses this file in place
of the AirStack checkout's `.env`. It can set its own `COMPOSE_PROFILES`
for services defined in the server's Compose file. Supply values like
`DETECTOR_IMAGE` and `INFERENCE_BIND_IP` in that file or in the host shell.
The server's `ports` entries set the corresponding `*_PORT` variables when the launcher
calls Compose. Use those variables in your Compose port mappings to let the
planner catch duplicate declared ports on a host. Keep credentials in the
client's secret store or host-local Compose secrets.

## Inspect or manage a single server

```bash
airstack inference plan --fleet field_search
airstack inference run --fleet field_search --host compute-1 --server detector -- ps
```

The plan prints placements and endpoint assignments. Run the second command
on `compute-1`. You can substitute `logs --tail 50` or `down` for `ps`.
For computers with Docker Compose alone, the optional
`airstack inference plan --fleet field_search --output <new-dir>` command
exports host launchers. Run each launcher from a directory containing its
Compose file and dependencies at the relative paths specified in the fleet.

Launch the robot stack with `airstack up --fleet field_search` and your usual
hardware or simulation options. The robot's AirStack shell exports each
configured `*_URL` for that robot, including for a split stack tenant. Have the
client read the corresponding variable or pass it to a ROS parameter from your
stack. The clients still decide how to handle request timeouts and unavailable
services.

To disable a managed server, set `enabled: false` and stop the existing
instance using the single-server command with `down`. Restart the affected
stack clients to apply the new URLs. A binding to a disabled server exports
an empty string. An unmapped variable is left alone.

If a client cannot connect, check the exact URL in its AirStack shell, then
probe it from that same container. For the detector example, check
`curl --fail --max-time 5 "$DETECTOR_URL/health"` before sending a frame.
Check the server's logs for model loading errors, and check the host port and
field-network firewall if the container is up but unreachable.
