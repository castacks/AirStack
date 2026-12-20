"""Cache seven NVIDIA Residential props and their texture maps.

Python 3.9+. Downloads are subject to NVIDIA's Omniverse terms.
https://docs.omniverse.nvidia.com/ov/latest/common/NVIDIA_Omniverse_License_Agreement.html
"""

from pathlib import Path

if __package__:
    from . import vendor_cache
else:
    import vendor_cache


def main():
    parser = vendor_cache.parser_for(__doc__)
    parser.add_argument("--archive", type=Path, help="Use a local Residential ZIP.")
    args = parser.parse_args()
    try:
        pack = vendor_cache.catalog("Residential.manifest.json")
        vendor_cache.prepare(pack["archive"], pack["files"], args.out, args.archive, args.verify_only)
    except vendor_cache.ERRORS as exc:
        parser.error(str(exc))
    print("Verified NVIDIA furniture in", args.out.resolve() / "Assets/ArchVis/Residential")


if __name__ == "__main__":
    main()
