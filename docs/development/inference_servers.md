# Inference Servers

An inference server exposes a model through an HTTP API. AirStack can start
the server on a computer in your fleet and give each robot the URL it should
call. You can run a detector on the drone, have several drones share a GPU
server on the ground, or point a client at an existing API. A fleet can mix
these setups.

## Setup

### Choose where the server runs

Add servers and endpoints to your [fleet file](fleets.md). For a server
AirStack should start, set `host` to the short hostname of the computer
that runs it. The hostname is independent of where the ROS client runs.

| Where the model runs | What to configure |
| --- | --- |
| On the drone | Set `host` to the drone computer's hostname. If each drone has its own server, give each server its own host and URL. |
| On a separate computer | Set `host` to that computer's hostname. Any robot can use the same endpoint to share the server. |
| At an existing API | Set the endpoint's `url`. Omit the `server` reference because the API is already running. |

If the host uses a different label in your fleet file, set
`AIRSTACK_INFERENCE_HOST` to that label on the machine running AirStack.
Use URLs that are reachable from the **container that calls the API**.
A LAN IP address or DNS name and the server's published port work for
clients on other machines.

### Configure the server and endpoint

This example uses `my_fleet`, as in [Your First Fleet](../getting_started/first_fleet.md).
`--fleet my_fleet` reads `config/fleets/my_fleet.yaml`. Substitute the name of
your fleet file, without the `.yaml` extension.

Both robots in this example share a detector on `compute-1` and a VLM at
an existing API. To run the detector on a drone, change the detector's
`host` and endpoint URL to that drone computer.

```yaml
# config/fleets/my_fleet.yaml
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

For a server you deploy yourself, its `compose` file tells Docker which image
to run and how to supply weights, GPU access, and ports. Here's a minimal
example for an image that listens on port 8200 inside the container.

```yaml
# config/inference/detector/compose.yaml
services:
  detector:
    image: "${DETECTOR_IMAGE:?Set DETECTOR_IMAGE to your serving image}"
    ports:
      - "${INFERENCE_BIND_IP:?Set the host field-network IP}:${INFERENCE_PORT:?}:8200"
```

Set `DETECTOR_IMAGE` and `INFERENCE_BIND_IP` on the host that runs the
server. You can put them in a local file and reference it with
`env_file: config/local/detector.env` in the server entry. Paths are relative
to the AirStack checkout. When several servers run on one computer, give
each a different published port and set the endpoint URL to match.

### Call the API from a ROS node

Put the client where the inference result is used. The fleet makes each
robot's API URLs available as environment variables to its ROS stack. Have
the client read the variable or pass it to the node as a launch parameter.

- **Onboard:** If a node on the drone uses the detections, have that node call
  `DETECTOR_URL` directly. The server can run on the drone or on the ground.
- **Offboard:** If a node in the offboard ROS stack uses the detections,
  have that node call `DETECTOR_URL`. Bridge the topics it needs from the
  drone if the node doesn't already receive them.

The client subscribes to the ROS topics it needs, encodes the data for the
HTTP request, and consumes or publishes the response. The fleet supplies
the URL. Your client and server define the route, input, and response.

For example, the disaster-dataset detector client takes an image from the
planner, sends it as a base64-encoded PNG in JSON to `POST /detect`, and
receives boxes and masks. A VLM client can call `/chat/completions` instead.
For hosted APIs, keep API keys in the client environment or secret store.

### Start and stop

Start the fleet with your usual hardware or simulator settings. AirStack
starts enabled inference servers assigned to the current host before moving
on to robot services. If a server has a Docker health check, AirStack waits
for it to pass.

```bash
airstack up --fleet my_fleet
airstack down --fleet my_fleet
```

On a dedicated inference computer, use `--inference` to target just that
host's inference servers. Run the `up` command there before starting the
ROS clients that call those servers.

```bash
airstack up --fleet my_fleet --inference
airstack down --fleet my_fleet --inference
```

## Inspect a server

Use `airstack inference plan --fleet my_fleet` to see the server placements
and robot URLs. To check a single server, run this on its host. You can
substitute `logs --tail 50` or `down` for `ps`.

```bash
airstack inference run --fleet my_fleet --host compute-1 --server detector -- ps
```

For a computer with Docker Compose alone, `airstack inference plan --fleet my_fleet --output <new-dir>`
exports host launchers. Run each launcher from a directory with the Compose
file and its dependencies at the paths specified in the fleet.

To disable a managed server, set `enabled: false` and stop it. Restart the
affected clients so they pick up the new endpoint settings. A binding to
a disabled server exports an empty URL. If a client can't connect, try
`curl --fail --max-time 5 "$DETECTOR_URL/health"` from the client container.
Check the server logs and published port if the endpoint doesn't respond.
