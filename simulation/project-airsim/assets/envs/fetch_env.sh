#!/usr/bin/env bash
# Fetch and extract a Project AirSim pre-built (packaged UE5) environment into
# simulation/project-airsim/assets/envs/<Name>/. Idempotent — skips when the
# environment's launcher (<Name>/<Name>.sh) already exists.
#
# Usage: fetch_env.sh [env]
#        fetch_env.sh --name <env>     # print the env's directory name and exit
#        fetch_env.sh --launcher <env> # print the env's launcher path and exit
#        fetch_env.sh --list           # print the catalog keys and exit
#   env (default: blocks) — see --list for release and AirLab package keys.
#
# Environments come from the Project AirSim GitHub release named by
# PROJECT_AIRSIM_RELEASE (default v1.1.0). Large environments are published
# as byte-split parts (<zip>.001, <zip>.002, ...) that are concatenated before
# extraction. Every downloaded part is verified against the SHA-256 digest
# GitHub publishes for the release asset; a mismatch aborts.
#
# Environments are fetched at first launch rather than baked into the image:
# they carry Epic/third-party asset terms, and they are 0.9–3.3 GB each.

set -euo pipefail

RELEASE="${PROJECT_AIRSIM_RELEASE:-v1.1.0}"
VERSION="${RELEASE#v}"
REPO="iamaisim/ProjectAirSim"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENVS_DIR="${ENVS_DIR:-$SCRIPT_DIR}"

declare -A NUCLEUS_PACKAGES=(
    [abandoned-city]=AbandonedCity
    [abandoned-factory]=AbandonedFactory
    [chemical-plant]=ChemicalPlant
    [construction-site]=ConstructionSite
    [downtown-west]=DowntownWest
    [fire-academy]=FireAcademy
    [military-base]=MilitaryBase
    [modern-city-downtown]=ModernCityDowntown
    [retro-neighborhood]=Neighborhood
    [shipyard]=Shipyard
    [snowy-village]=SnowyVillage
    [warehouse-day]=warehouse-day
    [warehouse-night]=warehouse-night
)

catalog() {
    if [[ -n "${NUCLEUS_PACKAGES[$1]:-}" ]]; then
        echo "airlab/${NUCLEUS_PACKAGES[$1]} nucleus"
        return
    fi
    # key → directory name / asset base name / number of split parts (0 = single zip)
    case "$1" in
        blocks)             echo "Blocks 0" ;;
        landscapemountains) echo "LandscapeMountains 0" ;;
        neighborhood)       echo "Neighborhood 2" ;;
        cityenviron)        echo "CityEnviron 2" ;;
        *) return 1 ;;
    esac
}

# SHA-256 digests GitHub publishes for the v1.1.0 Linux assets
# (gh api repos/iamaisim/ProjectAirSim/releases/tags/v1.1.0 → .assets[].digest).
# Other releases are verified against the live API digest instead.
known_digest() {
    case "$1" in
        Blocks-Linux-1.1.0.zip)             echo b2632f3749791ce407ba1520136d28547e8a4116fbe49b082a65076f37fd627a ;;
        LandscapeMountains-Linux-1.1.0.zip) echo 39072741e86bce4ffcfa84f5e8a3e530f2d8af606e42a1360fa15e08c2137cee ;;
        Neighborhood-Linux-1.1.0.zip.001)   echo a9281509cf8ac92d7aa00ed07f939f62eec95d31f7714681d05667a7e9a9556b ;;
        Neighborhood-Linux-1.1.0.zip.002)   echo 1e15609e4ddf5fcdd4683c453123e357ed26a3f973505851c67c8bdd467cf439 ;;
        CityEnviron-Linux-1.1.0.zip.001)    echo fb4d1db03e38a13dab0403c606509724da630de63073948ebbe921aba1bc611a ;;
        CityEnviron-Linux-1.1.0.zip.002)    echo 813e870b51fb50a835ec1c7d0a817ab98a86b765cfc43fa46cf3f9f0494101e8 ;;
        *) echo "" ;;
    esac
}

api_digest() {
    # Fallback for releases without a pinned table: ask the GitHub API.
    curl -fsSL "https://api.github.com/repos/$REPO/releases/tags/$RELEASE" \
        | python3 -c 'import json,sys; a={x["name"]:(x.get("digest") or "") for x in json.load(sys.stdin)["assets"]}; print(a.get(sys.argv[1],"").removeprefix("sha256:"))' "$1"
}

if [ "${1:-}" = "--list" ]; then
    mapfile -t keys < <(printf '%s\n' "${!NUCLEUS_PACKAGES[@]}" | sort)
    echo blocks landscapemountains neighborhood cityenviron "${keys[@]}"
    exit 0
fi
NAME_ONLY=""
LAUNCHER_ONLY=""
ORIGIN_ONLY=""
if [ "${1:-}" = "--name" ]; then
    NAME_ONLY=1
    shift
elif [ "${1:-}" = "--launcher" ]; then
    LAUNCHER_ONLY=1
    shift
elif [ "${1:-}" = "--origin" ]; then
    ORIGIN_ONLY=1
    shift
fi
ENV_KEY="${1:-blocks}"
read -r NAME PARTS < <(catalog "$ENV_KEY") || {
    echo "unknown Project AirSim environment: $ENV_KEY (choose: $("$0" --list))" >&2
    exit 2
}
if [ -n "$NAME_ONLY" ]; then
    echo "$NAME"
    exit 0
fi

DEST="$ENVS_DIR/$NAME"

if [ "$PARTS" = nucleus ]; then
    if [ -n "$LAUNCHER_ONLY" ]; then
        echo "$DEST/AirStackScenes.sh"
    elif [ -n "$ORIGIN_ONLY" ]; then
        python3 "$SCRIPT_DIR/fetch_nucleus.py" --origin "$DEST"
    else
        python3 "$SCRIPT_DIR/fetch_nucleus.py" "$DEST" \
            --cache "${AIRSTACK_NUCLEUS_CLIENT_DIR:-$ENVS_DIR/.cache/nucleus-client/2.72.1}"
    fi
    exit
fi
if [ -n "$ORIGIN_ONLY" ]; then
    echo "No package spawn metadata for $ENV_KEY" >&2
    exit 2
fi

# Packaged environments do not share one layout (Blocks: Blocks.sh at the
# zip root; Neighborhood: a Neighborhood-Linux-<ver>/ wrapper holding
# AirSimNH.sh). The launcher's file name is recorded in <Env>/.launcher at
# extraction; <Name>.sh is the fallback for environments extracted earlier.
launcher_path() {
    if [ -f "$DEST/.launcher" ]; then
        echo "$DEST/$(cat "$DEST/.launcher")"
    else
        echo "$DEST/$NAME.sh"
    fi
}
if [ -n "$LAUNCHER_ONLY" ]; then
    launcher_path
    exit 0
fi

# The packaged env runs as the container's non-root `pas` user, whose uid
# need not own these (bind-mounted, host-owned) files: make them readable and
# the launcher + engine binaries executable instead of chown-ing host files.
# Zip extraction does not always preserve exec bits, so this runs on every
# call, not only after a download.
fix_permissions() {
    chmod -R a+rX "$DEST"
    chmod a+x "$(launcher_path)"
    find "$DEST" -path '*/Binaries/Linux/*' -type f -exec chmod a+x {} + 2>/dev/null || true
}

if [ -f "$(launcher_path)" ]; then
    fix_permissions
    echo "$NAME already present in $DEST"
    exit 0
fi

ZIP="$NAME-Linux-$VERSION.zip"
if [ "$PARTS" -eq 0 ]; then
    ASSETS=("$ZIP")
else
    ASSETS=()
    for k in $(seq 1 "$PARTS"); do ASSETS+=("$(printf '%s.%03d' "$ZIP" "$k")"); done
fi

mkdir -p "$ENVS_DIR"
TMP="$(mktemp -d "$ENVS_DIR/.fetch-$NAME.XXXXXX")"
trap 'rm -rf "$TMP"' EXIT

for asset in "${ASSETS[@]}"; do
    echo "Downloading $asset ($RELEASE)..."
    curl -fL --retry 3 "https://github.com/$REPO/releases/download/$RELEASE/$asset" -o "$TMP/$asset"
    want="$(known_digest "$asset")"
    [ -z "$want" ] && want="$(api_digest "$asset" || true)"
    if [ -z "$want" ]; then
        echo "WARNING: no published SHA-256 for $asset — skipping verification" >&2
    else
        got="$(sha256sum "$TMP/$asset" | cut -d' ' -f1)"
        if [ "$got" != "$want" ]; then
            echo "ERROR: SHA-256 mismatch for $asset (got $got, want $want)" >&2
            exit 1
        fi
        echo "Verified $asset"
    fi
done

if [ "$PARTS" -ne 0 ]; then
    echo "Joining ${#ASSETS[@]} parts..."
    cat "${ASSETS[@]/#/$TMP/}" > "$TMP/$ZIP"
    rm -f "${ASSETS[@]/#/$TMP/}"
fi

echo "Extracting to $DEST..."
mkdir -p "$TMP/extract"
unzip -q "$TMP/$ZIP" -d "$TMP/extract"
SRC="$TMP/extract"
# Lift a single wrapper directory (e.g. Neighborhood-Linux-1.1.0/).
if ! compgen -G "$SRC/*.sh" > /dev/null; then
    shopt -s nullglob dotglob
    entries=("$SRC"/*)
    shopt -u nullglob dotglob
    if [ "${#entries[@]}" -eq 1 ] && [ -d "${entries[0]}" ]; then
        SRC="${entries[0]}"
    fi
fi
# The launcher: <Name>.sh if present, else the only top-level *.sh.
if [ -f "$SRC/$NAME.sh" ]; then
    LAUNCHER="$NAME.sh"
else
    mapfile -t scripts < <(cd "$SRC" && ls -1 *.sh 2>/dev/null)
    if [ "${#scripts[@]}" -ne 1 ]; then
        echo "ERROR: $ZIP: cannot identify the environment launcher (top-level .sh files: ${scripts[*]:-none})" >&2
        exit 1
    fi
    LAUNCHER="${scripts[0]}"
fi
rm -rf "$DEST"
mv "$SRC" "$DEST"
echo "$LAUNCHER" > "$DEST/.launcher"
fix_permissions
echo "Ready: $DEST/$LAUNCHER"
