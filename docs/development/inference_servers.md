# Inference Servers

An inference server exposes a model through a network API, usually HTTP.
AirStack can start the server on a computer in your fleet and give each robot
the URL it should call. You can run a detector on the drone, have several drones share a GPU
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

### Try the starter server

AirStack builds and starts the server defined in your fleet. The starter
below runs a tiny CPU model behind an HTTP API. It gives you a working
example to copy and adapt. Servers run only when you add them to a fleet.

This example uses `my_fleet`, as in [Your First Fleet](../getting_started/first_fleet.md).
Substitute your own fleet filename and the hostname of the computer that
will run the server. Both robots below receive the same `MODEL_URL`.

```yaml
# config/fleets/my_fleet.yaml
defaults:
  vehicle: quad_default
  stack: stacks/full_default

robots:
  robot_1:
    api_endpoints: {MODEL_URL: demo_model}
  robot_2:
    api_endpoints: {MODEL_URL: demo_model}

inference:
  servers:
    demo_model:
      host: compute-1
      build: config/inference/starter
      port: 8000
```

Run these commands on the server host. The first command builds the starter
image and waits for it to be ready. The second returns
`{"prediction": 3.5}`.

```bash
airstack up --fleet my_fleet --inference
curl --fail http://127.0.0.1:8000/predict \
  -H 'Content-Type: application/json' \
  -d '{"features":[2,1]}'
```

AirStack publishes the chosen port and gives clients the URL
`http://compute-1:8000`. The server name serves as the endpoint name.
To customize the starter, copy `config/inference/starter`, update the
`build` path, and replace `predict()` in `server.py` with your model call.
Use the starter's Dockerfile to install the dependencies and include any
weights your model needs.

### Run your own server image

If you already have a container image that serves the model, use `image`
in place of `build`. AirStack starts the container. The image loads the
model and starts the HTTP server, which should listen on all container
interfaces.

```yaml
inference:
  servers:
    detector:
      host: compute-1
      image: registry.example.org/team/detector:v1
      port: 8200
```

Set `container_port` if the image listens on a different port internally.
For several servers on one host, use a different `port` for each server.
AirStack derives the URLs from those ports. Optional settings include
`command` for model arguments, `environment` for server settings, and
`gpu: 0` or `gpu: all` for NVIDIA GPU access. Use `bind` to publish the
port on a specific host IP.

Your server can use any HTTP API. If its client needs a path such as
`/v1`, or the host label differs from the DNS name clients use, provide
an explicit endpoint.

```yaml
inference:
  endpoints:
    detector: {server: detector, url: "http://192.168.1.10:8200/v1"}
    shared_vlm: {url: "https://models.example.org/v1"}
```

Use a `compose` file in place of `image` or `build` for deployments with
custom mounts, multiple containers, or other Docker options. With a custom
Compose file, declare the endpoint URL explicitly. An `env_file` is
optional if your server needs host-local settings.

### Choose TCP or UDP

AirStack publishes a TCP port by default and gives the robot an HTTP URL.
Set `protocol: udp` for a server that accepts UDP datagrams.

```yaml
inference:
  servers:
    detector:
      host: compute-1
      image: registry.example.org/team/udp-detector:v1
      port: 8200
      protocol: udp
```

Clients assigned to this server receive `udp://compute-1:8200`. The server
must listen on UDP, and the client must send the datagrams it expects.
The client also handles timeouts and any retries. The starter and existing
HTTP detector use TCP.
For a custom TCP protocol, use `protocol: tcp` and set an explicit
`tcp://host:port` endpoint URL. TCP and UDP servers can use the same port
number on a host. If you supply a custom Compose file, choose the port
protocol in that file and set the endpoint URL in the fleet.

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
request, and consumes or publishes the response. The fleet supplies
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
airstack inference run --fleet my_fleet --host compute-1 --server demo_model -- ps
```

For a computer with Docker Compose alone, `airstack inference plan --fleet my_fleet --output <new-dir>`
exports host launchers. If the fleet uses a build directory or custom
Compose file, keep it at the same relative path on the server host.

To disable a managed server, set `enabled: false` and stop it. Restart the
affected clients so they pick up the new endpoint settings. A binding to
a disabled server exports an empty URL. If a client can't connect, probe the
server's health URL from the client container.
Check the server logs and published port if the endpoint doesn't respond.
