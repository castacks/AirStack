#!/usr/bin/env bash
# Audits consume the completed history only. Preservation also runs after a failed audit.
set -euo pipefail
stage=$1
out=$2
remote=$3
here=$(cd "$(dirname "$0")" && pwd)
t69="$here/../tide-gpu-qualification/t69-production"
while ! test -s "$out/exit-status.txt"; do sleep 15; done
cd "$out"
if [[ "$(cat exit-status.txt)" == 0 && -s terminal.pt ]]; then
    for task in export checkpoint science dynamics; do
        rc=0
        case "$task" in
            export) python3 "$t69/audit_native.py" "$out" 40 60 > independent-export-audit.json || rc=$? ;;
            checkpoint) python3 "$here/checkpoint.py" "$out" > independent-checkpoint-audit.json || rc=$? ;;
            science) python3 "$t69/science_audit.py" "$out" 40 60 > independent-science-audit.json || rc=$? ;;
            dynamics)
                work=$(mktemp -d "$stage/dynamics-XXXXXXXX")
                ln -s "$out/terminal.pt" "$work/ckpt_t00060.00.pt"
                cp config_snapshot.yaml "$work/"
                timeout --kill-after=10s 180s python3 "$stage/overlay/experiments/phase_ext/eval_dynamics_ext.py" "$work" > dynamics-stdout.txt || rc=$?
                if [[ -s "$work/dynamics_ext.json" ]]; then
                    mkdir dynamics-audit
                    cp "$work/dynamics_ext.json" dynamics-audit/
                fi
                ;;
        esac
        printf '%s %s\n' "$task" "$rc" >> audit-status.txt
    done
    rc=0
    python3 "$here/summary.py" "$out" > scientific-summary.json || rc=$?
    printf 'summary %s\n' "$rc" >> audit-status.txt
else
    printf 'incomplete execution; audit of complete window not applicable\n' > audit-status.txt
fi
bash "$here/preserve.sh" "$out" "$remote" "$stage"
