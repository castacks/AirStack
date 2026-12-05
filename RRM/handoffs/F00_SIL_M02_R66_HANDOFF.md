# RRM-C001-F00 — M02-SIL-R66

**2026-12-05 UTC · EXTERNAL ARTIFACT REQUIRED**

Predecessor RRM-C001-F00 — M02-SIL-R65 at `c4494486298dd9f297ba659ddf7d005c79f96c32`, verified on clean `ore_proj`.

## Provenance decision

R63 consistently pins Docker image/config ID `sha256:68e3c5506708dbbf027577bfa603299cd074f779382d26bf8d00a4164f01177d`. The image was locally available to R63's Jazzy qualification container, with networking disabled, the production entrypoint bypassed and device passthrough absent. R63 records no original registry association, image export or immutable registry manifest for that ID. R65 records the configured Compose tag `airlab-docker.andrew.cmu.edu/airstack/airstack:v0.20.8_robot-x86-64_dev`, a mutable reference with no verified link to the pin. A registry manifest digest addresses the descriptor that binds a config and layers. The config ID identifies the config itself. The historical and current cache configs in R65 are distinct images and create no discrepancy in R63's pin. [R63 qualification](../evidence/F00-SIL-M02-R63/qualification.txt) · [R65 evidence](../evidence/F00-SIL-M02-R65/image-access.txt)

The R43 export explicitly identifies config `sha256:d3580be0c6e27fbf0933ed41ac6ccf079074de842c3b834fa881b7822c5b544f`. The recorded R43 and R54 delivery paths for that export and the full frozen workspace remain absent. The retained M04A candidate archive contains a development install overlay. The retained R43 restoration archive covers only part of the operational workspace. Neither supplies the pinned image or the complete original underlay. [R43 delivery manifest](../engineering/F00-SIL-M02-R43/DELIVERY_MANIFEST.json) · [R54 delivery manifest](../engineering/F00-SIL-M02-R54/DELIVERY_MANIFEST.json) · [M04A archive scope](../engineering/F00-STARTUP-M04A/DEPLOYMENT_ROLLBACK_MANIFEST.md)

## Minimum artifact request

From the custodian of the R63 qualification image, obtain either a complete Docker-loadable export of the pinned image with its archive SHA-256 and provenance, or a read-accessible `repository@sha256:<manifest-digest>` whose Linux/amd64 manifest config descriptor equals the full R63 ID above. Verify the archive and config before load, or the manifest and config before pull, and compare the resulting local image ID to the pin. The current record supplies neither recovery input.

Supply the compatible original installed `robot/ros_ws` tree separately, with its provenance and hashes. It must resolve under `/root/AirStack/robot/ros_ws/install` and include `local_setup.bash`, the stock bringup packages and configuration, the original native executable, the MAVROS interface plugin and their runtime dependencies. Verify the original artifacts and Jazzy underlay before applying the R63 package overlay and resolving the selected `f00_m04b` entry. [Original artifact identities](../evidence/F00-SIL-M02-R43/original-native-restoration.json) · [R63 install and launch paths](F00_SIL_M02_R63_HANDOFF.md)

## F00 SIL startup gate

The local PID 1 hold remains `OSMO_AIRSTACK_UP=false`, and the local daemon reports zero containers and images. Installed M04A compatibility remains unverified. Actual workflow and daemon binding, exclusive SITL FCU/DDS routes, independent monitor and observer coverage, and bounded containment with verified restoration through a MAVROS stop overrun still precede a separate PD startup release. R66 made no registry requests or environment changes. All 29 F00 mappings, M01-SF01, historical evidence, protected files and RRM-transfer were preserved. [R61 lifecycle](F00_SIL_M02_R61_HANDOFF.md)
