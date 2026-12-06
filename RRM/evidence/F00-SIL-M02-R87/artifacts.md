# RRM-C001-F00 — M02-SIL-R87 artifact identity matrix

| Required item | Previously verified identity | R87 result |
|---|---|---|
| R70 robot development image | Linux/amd64 `sha256:445a1f62e4e098552651ed86ca4d6db233b12053d69fb1648211de3136e2b625` | Absent locally. Approved AirLab registry returned artifact-not-found for `v0.20.8_robot-x86-64_dev`. The amd64 manifest behind `cache_robot-x86-64_dev` has config digest `sha256:83d9c8b94e95975eb56abbc930055bc1d4712f56798849e7466f226409c9c421`. No exact export or digest is known. |
| Retained R70 underlay and M04A overlay | Underlay fingerprint `3ff9b4426e42e155fecb9b3b00a083dae79660fb2d0f8eafbb9539ddc4c20c4c`. M04A fingerprint `e7b5955f30756af056062dcfbfaa61c57cc36a4fa0bff247f326bf82c089d21b`. | Prior candidate path absent. No archive recorded in R70 or present in the inspected OSMO input locations. Exact underlay transfer requires its corresponding build and source trees to resolve the symlink install. |
| Isaac Sim | Linux/amd64 manifest `sha256:3e08f31c208fb5fd4435d782761f105289903d30debc8bdfaca92349ddb4a49d`, image ID `sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf` | Restored from the approved AirLab registry by digest. Local image ID, repository digest and platform matched. |
| Original Default Environment | AirLab Nucleus Isaac 5.1 Grid USD plus the three original textures. [Exact hashes](../F00-SIL-M02-R78/asset-closure.txt) | Restored at `/root/rrm-r87-scene.mlrFPUR9` from the approved Nucleus endpoint. All four hashes matched. Network-disabled OpenUSD resolved three textures. The matching OmniPBR module is in the image, with runtime Kit material resolution still open. |
| R79 Pegasus correction | Exact PX4 executable and alias bytes, 88 symlinks, verified by the tracked staging script. | Restored at `/root/rrm-r79-px4-uy49pz9p` with the unmodified R79 verifier. Executable, alias and link inventory matched. The PX4 executable was never invoked. |
| R74 interlock and R81 C/D release | Tracked implementations and profile overlays at R86. | Present, with the R81 held entrypoint observed in the static review render. Missing retained installs preclude full restored launch verification. |
| R82/R83 containment and observation | Tracked stop-scope, independent observer and rehearsal tooling. | Present. Historical inert-trial observations do not bind to this daemon. |
| R84 paused simulator | Tracked paused overlay with explicit Stage C profile. | Verified by static Compose configuration review. |

[Historical R70 image](../F00-SIL-M02-R70/candidate-image.txt) · [R70 install fingerprints](../F00-SIL-M02-R70/install-identities.json) · [Historical Isaac identity](../F00-SIL-M02-R77/image-identity.txt) · [R79 staging verifier](../../engineering/F00-SIL-M02-R79/stage_px4_bin.py)

[Restoration and final startup evidence](staging.txt)
