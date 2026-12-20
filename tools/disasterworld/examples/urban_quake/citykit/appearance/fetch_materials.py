"""Cache only the maps used by the NVIDIA materials in maps.json.

Python 3.9+. Downloads are subject to NVIDIA's Omniverse terms.
https://docs.omniverse.nvidia.com/ov/latest/common/NVIDIA_Omniverse_License_Agreement.html
"""

from pathlib import Path

if __package__:
    from . import vendor_cache
else:
    import vendor_cache


# Both packs include the same Omniverse terms notice under different filenames.
LICENSE_SHA256 = "d928c749badf35ef34c8df57ee012cc1ae7c9e8f62cb04bf8092db114424e841"
LICENSES = {"Base": "Base_Materials_NVD", "vMaterials": "vMaterials_2_4_0_NVD"}


LEGACY = {"Brick_Wall_Red", "clinker"}


def main():
    catalog = vendor_cache.catalog("maps.json")
    parser = vendor_cache.parser_for(__doc__)
    parser.add_argument("--surfaces", nargs="+", choices=sorted(catalog["surfaces"]),
                        help="Choose individual surfaces. Defaults to current finishes. Select Brick_Wall_Red or clinker to open older trials.")
    for pack in catalog["packs"]:
        parser.add_argument(f"--{pack.lower()}-archive", type=Path, help=f"Use a local {pack} ZIP.")
    args = parser.parse_args()
    selected = args.surfaces or [name for name in catalog["surfaces"] if name not in LEGACY]
    files = {pack: {} for pack in catalog["packs"]}
    for surface in selected:
        for entry in catalog["surfaces"][surface].values():
            # The first path is canonical in the NVIDIA ZIP. Others are aliases
            # used by earlier extracted copies of the material library.
            name = entry["paths"][0]
            pack = {"Base": "Base", "vMaterials_2": "vMaterials"}[name.split("/")[0]]
            files[pack]["Materials/" + name] = entry["sha256"]
    count = sum(map(len, files.values()))
    for pack, hashes in files.items():
        if not hashes:
            continue
        hashes[f"PACKAGE-LICENSES/{LICENSES[pack]}-license.txt"] = LICENSE_SHA256
        entries = [{"local": path, "member": path, "sha256": sha} for path, sha in hashes.items()]
        archive = getattr(args, pack.lower() + "_archive")
        try:
            vendor_cache.prepare(catalog["packs"][pack], entries, args.out, archive, args.verify_only)
        except vendor_cache.ERRORS as exc:
            parser.error(str(exc))
    print(f"Verified {count} maps in", args.out.resolve() / "Materials")


if __name__ == "__main__":
    main()
