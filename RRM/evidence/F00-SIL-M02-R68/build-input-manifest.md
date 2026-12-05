# RRM-C001-F00 — M02-SIL-R68 build-input manifest

**2026-12-05 UTC · Partial freeze, build withheld**

Starting revision `ad7c4b15bbe0dc252dc5c629c80701bdc5fae13c`, clean `ore_proj`. Host and Docker daemon architecture `x86_64`, target Linux/amd64. Docker daemon reported zero images and containers. PID 1 environment contained `OSMO_AIRSTACK_UP=false`.

| Verified input | Identity |
|---|---|
| Base reference | `docker.io/nvidia/cuda:13.0.2-base-ubuntu24.04` |
| Linux/amd64 child manifest | `docker.io/nvidia/cuda@sha256:605fb0c8acf8674e164d822da8a8521f3a655056e569f0899e72ae940e1fe7dc` |
| Base config | `sha256:c04d5b77a27ff92cdd123bb52bf4b4a5fb4ce7a3d4279c1c5acca425967b2766`, five manifest layers |
| Dockerfile SHA-256 | `d238c9ae9ee8c2338a7991b2b4efe40e7a564cd3a95411be818cb302f80960c4` |
| Desktop Compose SHA-256 | `f11af365baae3b9ea638dc1f2c4ce2ab325d6de550f7b39574d4e863b36c79d0` |
| Robot base Compose SHA-256 | `c7f4c0ebbd39011e06c3cfb7fb94b0ee411f5752ae493eea458a9d5fa86753ac` |
| Root Compose SHA-256 | `62ef4c714aeabbae3d19f9d700a4aa2b487e4bb51fbf2a69a933d63b30324c4d` |
| CLI SHA-256 | `a371375b9a0e806e9eb6b5704021b929bcda1beae6446be498941a0a3cc270d9` |
| Native robot interface Git tree | `e736fdba6f371998d7314ef5d735b690b6ba68ac` |
| MAVROS interface and guard Git tree | `e817ebf14f1d6e51c74bb8b7bc0465cf2b087e37` |
| Stock interface bringup Git tree | `cbbcc71114a4dcc26ce48becb1bbc1522075d96f` |
| Common ROS packages Git tree | `967424d19d079559f1821e3e9a9be21d65a1587e` |
| Full-default Git tree | `35dda0c20e5eb1165b5dd309b6693b026732f704` |
| R63 overlay Compose SHA-256 | `a98b3dd5e498a18b33cc2ac7867a0f480202be4749c7da77ed7bd4d73db51c6d` |
| R63 stage script SHA-256 | `2c7ba84f500d081480150669550af30b6651ecf38e8f395c78576838fa48cfbd` |
| M04B wrapper SHA-256 | `3fa1070b37d7fb684142457ad5429b6953418a76a3015350845945e7b7176efe` |

Both bounded `docker manifest inspect` commands against the base tag and its child digest succeeded. The tag response identified the Linux/amd64 child and the digest response returned Docker distribution manifest v2 with the config above. No layers were pulled. `docker compose config --format json robot-desktop` rendered context `/root/AirStack/robot/docker`, Dockerfile `./Dockerfile.robot`, `ROS_DISTRO=jazzy`, the mutable base tag, both standard desktop/cache tags, and no explicit platform. The digest is recorded for the conditional CLI override. All eight package entries selected from the M04A `SHA256SUMS` passed strict SHA-256 verification.

The R67 selection is the standard `bws` colcon build over the mounted `robot/ros_ws` plus mounted common packages, retaining the full-default launch closure. That stack declares no external modules. Checked-out submodule commits matched the parent gitlinks: RViz polygon tool `018c74644f1c1b96dde48b4bf118c3bcf0d70877`, VDB mapping `07cfb7b8e433cb31b339baae7380c0f990f65814`, VDB mapping ROS 2 `2d6d171c186cfbef8dbe8d17416e4f9618511db6`, and Pegasus `19c970b3e625d20866f23aa6d97e7920c58f4732` as a repository reference outside the robot build. The intended underlay is `/root/AirStack/robot/ros_ws/install`. Binary/package closure awaits a build.

## Unresolved mandatory inputs

| Input | Before-build stop evidence |
|---|---|
| Ubuntu Noble and ROS Jazzy apt packages | Both Dockerfile stages update moving apt feeds and install unversioned ROS desktop, MAVROS/extras, ros-dev-tools and colcon, plus wildcard TF and system dependencies. There is no enforced repository snapshot, full package version/hash lock or verified trusted key revision. The key fetch uses rosdistro master. Recording whatever versions happen to be current would leave the build consuming moving feeds. |
| Python and tooling | pip/setuptools and some direct dependencies have constraints. The recipe still resolves unpinned wheels and transitives and clones TPM's default branch. |
| External downloads | Foxglove desktop uses a latest deb, GeographicLib uses the MAVROS dataset downloader, and DDS Router uses a versioned repos URL without an enforced resolved import manifest. The stereo archive is already pinned in the recipe and its local patch SHA-256 is `9d7ad8da0b52586228605c486794e110ec38c951cdaece978a073e7f2969f87d`. |

CLI build and colcon were withheld before execution. There are no build logs or exit codes, output image or underlay identities, installed ROS inventory, or candidate compatibility results.
