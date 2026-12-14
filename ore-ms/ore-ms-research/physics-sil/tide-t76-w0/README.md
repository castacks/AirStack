# T76-W0 | Program Director submission handoff

14 December 2026 UTC · Prepared for bounded T75B only. Awaiting PD workflow ID.

## PD action

Confirm exclusive whole-device scheduling with the pool operator. From the AirStack root containing this local change, use the [prepared request](t75b.yaml). The PD owns submission.

```bash
osmo workflow submit ore-ms/ore-ms-research/physics-sil/tide-t76-w0/t75b.yaml \
  --pool airstack --priority NORMAL \
  --set-env "SSH_PUB_KEY=$(cat ~/.ssh/id_ed25519.pub)"
```

Use the registered workspace registry access and your SSH public key. Return the workflow ID and scheduler isolation evidence. The pod clones the remote development branch, so transfer local-only work separately over SSH. Provision a current private ore_ms rclone config over SSH after startup. The previous Box credential yielded malformed configuration here. Keep tokens outside Git.

## What changed

The [repository default](../../../../osmo/workflows/airstack-dev.yaml) requests 16 CPUs, 64 GiB, an unspecified GPU and 8 hours. The [370 effective spec](370.redacted.yaml) preserves the actual command, images, credential mappings and environment except the public key. OSMO records effective parameters, leaving the original submitter's filename and literal shell invocation unknown.

Read-only `osmo workflow spec airstack-dev-370` and `osmo workflow query airstack-dev-370 --format-type json` identified UUID e5f8122f472249898990b3c78687e713, pool airstack, backend default, NORMAL priority, no tags, group airstack and privileged lead workspace. [370](https://airlab-share-01.andrew.cmu.edu/workflows/airstack-dev-370) ended FAILED_CANCELED at 16:29:53 UTC. The [snapshot](../../dashboard/PRESERVATION_20261214.md) remains provisional.

T75B keeps the pinned workspace image, branch ore-ms-orb-development, 10 CPUs, 48 GiB RAM and resource settings below. It installs rclone and runs only the SSH, Docker and clone stages. The observed image startup invokes AirStack unconditionally. The new wrapper stops before Nucleus setup and skips registry login, robot image tagging, Isaac and PX4. It omits the three application credential mappings. Local YAML parsing, shell syntax and startup extraction passed against the available entrypoint. Scheduler admission and live startup remain untested.

| Gate | Request or observation | Required on new allocation |
|---|---|---|
| GPU | 1 rtxpro5000, previously RTX PRO 5000 Blackwell | Verify scheduler UUID binding, exclusivity, no contention and pinned CUDA compatibility |
| Runtime | 1d execution timeout | Recompute remaining time at release, require at least 15 h |
| Scratch | 500 GiB ephemeral storage shared with workspace files | Verify private quota and reserve 110,000,000,000 bytes after setup |
| Archive | External Box, 697,612,921,442 bytes free via rclone about on 14 December | Confirm project write access and 100,000,000,000 bytes available, then verify production-like transfer and read-back within two hours |

## Codex after allocation

Apply [T75](../tide-t75/PROTOCOL.md) and [T75A release gates](../tide-t75a/README.md). Stop on missing evidence. Use bounded fixtures to check original scalar parity, full-state witnesses, CUDA RNG and checkpoint recovery, interruption replay, resolution and resource guards. Record the receipt and dashboard update locally. Scientific DNS requires separate PD authorization even after a pass.
