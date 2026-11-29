"""Future explicitly released single-trial observer; no invocation during R29."""
import argparse
from pathlib import Path
from truth_recorder import bounded_json, observe, contract_check


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--directory',required=True)
    p.add_argument('--activate-once',action='store_true')
    args=p.parse_args()
    if not args.activate_once:p.error('Explicit --activate-once and separate PD release required')
    d=Path(args.directory);c=bounded_json(d/'contract.json');contract_check(c)
    if not c['timing']['decision'].startswith('PD:'):p.error('PD-bound latency/operational decision required')
    for name in ('capture.json','progress.json','abort.json','watchdog-result.json','watchdog-armed.json',c['base']['capture_id']+'.jsonl'):
        if (d/name).exists():p.error('New unique trial directory required; no overwrite/retry')
    observe(d,c,enable_once=True)


if __name__=='__main__':main()
