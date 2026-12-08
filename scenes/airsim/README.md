# AirStack scene packages

From the RAVEN directory, use `./RAVEN_setup.sh` to install ConstructionSite.
Pass a scene name to install a different environment. [RAVEN setup](https://github.com/castacks/RAVEN#setup)

The packages are hosted in
`omniverse://airlab-nucleus.andrew.cmu.edu:443/Public/AirStack/Stages/airsim/`.
To download manually, sign in as `guest` with password `guest` and download the
desired scene folder. [AirLab Nucleus Navigator](https://airlab-nucleus.andrew.cmu.edu/omni/web3/)

Place the package contents in `AirStack/scenes/airsim/<Scene>/`. The package
folder for RetroNeighborhood is `Neighborhood`.

```text
AirStack/scenes/airsim/ConstructionSite/
  AirStackScenes.sh
  AirStackScenes/
  Engine/
  iris-rig.json
  iris.glb
  raven-scene.json
```

Keep the launcher and simulator executable. From the RAVEN directory,
run `./launch_raven.sh --env ConstructionSite`.
