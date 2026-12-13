#!/usr/bin/env bash
# Preserve one immutable output tree, then re-read every indexed byte from Box.
set -euo pipefail
out=$1
remote=$2
receipts=$3
cd "$out"
find . -type f ! -path './artifacts.sha256' -print0 | LC_ALL=C sort -z |
    xargs -0 -r sha256sum > artifacts.sha256
awk '{sub("^\\./","",$2); print $2}' artifacts.sha256 > "$receipts/archive-files.txt"
printf 'artifacts.sha256\n' >> "$receipts/archive-files.txt"
rclone copy "$out" "$remote" --files-from-raw "$receipts/archive-files.txt" \
    --immutable --transfers 8 --checkers 12 --retries 4 --log-file "$receipts/upload.log"
rclone check "$out" "$remote" --files-from-raw "$receipts/archive-files.txt" \
    --one-way --checkers 12 --combined "$receipts/box-check.txt" --log-file "$receipts/check.log"
rclone cat "$remote/artifacts.sha256" | cmp artifacts.sha256 -
rclone lsf "$remote" --recursive --files-only | LC_ALL=C sort > "$receipts/remote-files.txt"
LC_ALL=C sort "$receipts/archive-files.txt" | cmp - "$receipts/remote-files.txt"
export T71_BOX_ARCHIVE="$remote"
verify_t71_archive_member() {
    set -euo pipefail
    local expected=$1 name=${2#./} actual attempt
    for attempt in 1 2 3; do
        if actual=$(rclone cat "$T71_BOX_ARCHIVE/$name" --tpslimit 3 --retries 1 --low-level-retries 5 |
                       sha256sum | cut -d' ' -f1) && [[ "$actual" == "$expected" ]]; then
            printf 'PASS  %s  %s\n' "$actual" "$name"
            return 0
        fi
        sleep 10
    done
    printf 'FAIL  %s\n' "$name"
    return 1
}
export -f verify_t71_archive_member
xargs -r -n 2 -P 4 bash -c 'verify_t71_archive_member "$@"' bash < artifacts.sha256 \
    > "$receipts/readback-sha256.txt"
test "$(wc -l < artifacts.sha256)" -eq "$(grep -c '^PASS ' "$receipts/readback-sha256.txt")"
date -u +%FT%TZ > "$receipts/verified-utc.txt"
for name in readback-sha256.txt verified-utc.txt; do
    rclone copyto --immutable "$receipts/$name" "${remote%/run}/verification/$name"
    rclone cat "${remote%/run}/verification/$name" | cmp "$receipts/$name" -
done
