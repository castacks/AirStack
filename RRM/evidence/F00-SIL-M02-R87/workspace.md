# RRM-C001-F00 — M02-SIL-R87 workspace inventory

Observed on 2026-12-06 UTC before staging, from the active workspace shell and the local Docker daemon.

| Check | Observation |
|---|---|
| Repository | `/root/AirStack`, clean `ore_proj`, R86 at `323bc6577b866926b0d7cfee4f47cd43e68f2ea2`. The local tracking ref and read-only `git ls-remote origin refs/heads/ore_proj` matched. |
| Predecessor directive | The supplied task references the F00-SIL-EXP-001 preparation directive. No independently versioned copy was found in the local branch, tracked RRM files, or local Git commit subjects. Its exact experiment launch and stop parameters could not be checked. |
| Workspace | Hostname `1b9e448c51d846f9-89f244f57bd24a25`, PID 1 `osmo_exec`, pod UID `bedae0dc-8136-4052-a2bf-32cfed5c8f24` from PID 1 cgroup. Workflow UUID, task attempt, worker/pool and outer image digest were unavailable from the inspected environment. |
| Docker | Default local context, socket `/var/run/docker.sock`, daemon ID `f9258f7e-68d7-41df-88f7-80b9872afa4d`, Engine 29.8.2, Compose 5.6.0, overlay2, NVIDIA default runtime, Docker root `/osmo/run/docker`. |
| Storage and GPU | Docker backing filesystem had 4.0 TiB free. Host exposed one RTX PRO 5000 Blackwell, `GPU-71edb8ba-b842-8a6d-0d22-b0a134970d1c`. |
| Initial runtime | Zero Docker containers, images, volumes and active Compose projects. Process command-name inventory found no Kit, Isaac Sim, PX4, MAVROS or ROS 2. |
| Startup selection | PID 1 and dockerd inherited `OSMO_AIRSTACK_UP=false`. The tracked entrypoint skips `./airstack.sh up` on that value. Root Compose static service selection was GCS, Isaac Sim and robot desktop. No project was active. |
| Retained paths | Prior R70 candidate, R78 scene, R79 alias staging, and R80/R81 episode paths were absent on entry. No prior episode or Stage D authorization was adopted. |
| Logs | PID 1 stdout was attached to a pipe and dockerd stdout to `/var/log/dockerd.log`. The OSMO CLI was unavailable in the workspace shell. Workflow/task log export and independent durable capture could not be verified. |

Evidence sources include `git status`, `git log`, `git ls-remote`, `/proc/1/{environ,cgroup,fd/1}`, `/proc/86/environ`, `ps`, `docker info`, `docker ps -a`, `docker image ls --digests`, `docker volume ls`, `docker compose ls -a`, `docker compose config --services`, `df` and `nvidia-smi -L`. Only the startup flag was read into the record from process environments.
