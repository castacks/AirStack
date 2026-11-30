"""Offline consistency checks for the R44 handoff; no network or runtime API.

Does not certify owner authority, remote publication/access or a live target.
"""
import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ENG = ROOT / 'RRM/engineering/F00-SIL-M02-R44'
EV = ROOT / 'RRM/evidence/F00-SIL-M02-R44'


def read(path):
    return json.loads(path.read_text())


def check(condition, message):
    if not condition:
        raise ValueError(message)


def main():
    checks = []
    request = read(ENG / 'PUBLICATION_REQUEST.json')
    delivery = read(ROOT / 'RRM/engineering/F00-SIL-M02-R43/DELIVERY_MANIFEST.json')
    ack = read(ENG / 'PUBLICATION_ACK.UNRECEIVED.json')
    check(request['state'] == 'PREPARED_NOT_SENT' and request['delivered'] is False
          and request['delivery_reference'] is None, 'FALSE_DELIVERY_CLAIM')
    check(ack['state'] == 'NO_ACKNOWLEDGMENT_RECEIVED'
          and ack['publication_completed_utc'] is None, 'FALSE_ACK_CLAIM')
    checks.append('Unsent request and absent acknowledgment represented explicitly')

    check(len(request['artifacts']) == 4, 'ARTIFACT_SET')
    by_path = {p['local_source']: p for p in request['artifacts']}
    for payload in delivery['local_payloads']:
        item = by_path[payload['path']]
        check(item['sha256'] == payload['sha256'] and item['bytes'] == payload['bytes'], 'R43_PAYLOAD_CHANGED')
    current = read(EV / 'local-payload-recheck.json')['checks']
    for item in current:
        path = item['path']
        expected = by_path[path]
        check(item.get('actual_sha256', item['sha256']) == expected['sha256']
              and item['bytes'] == expected['bytes'], 'INPUT_HASH_MISMATCH')
    checks.append('Four handoff artifact identities agree with actual R44 hash recheck and R43 manifest')

    buckets = read(EV / 'buckets.stdout.txt')
    configured = buckets['buckets'][request['configured_project_bucket']]
    check(configured['path'] == request['configured_project_storage_uri'], 'DESTINATION_MISMATCH')
    check(request['project_uuid'] in configured['description'], 'PROJECT_ASSOCIATION')
    check(request['published_dataset_reference'] is None and request['dataset_version'] is None
          and request['destination_owner_confirmation_required'] is True
          and request['named_owner'] is None, 'UNSUPPORTED_AUTHORITY_OR_PUBLICATION')
    checks.append('Real project bucket is distinguished from unconfirmed custody and absent publication')

    text = (EV / 'datasets-airstack-bucket.stdout.txt').read_text()
    catalog = json.loads(text[text.index('{'):])
    check(catalog['datasets'] == [], 'CATALOG_CHANGED_REASSESS')
    check(request['target_workflow_uuid'] is None and request['target_owner_principal'] is None,
          'INVENTED_TARGET_BINDING')
    check(request['startup_hold'] == {'OSMO_AIRSTACK_UP': 'false', 'AUTOLAUNCH': 'false'}, 'HOLD_DELTA')
    check(request['operational_authorization'] is False, 'UNAUTHORIZED_OPERATION')
    checks.append('Empty visible catalog, unassigned target and effective hold requirements preserved')

    with (ENG / 'ADMISSION_GATES.csv').open(newline='') as stream:
        gates = list(csv.DictReader(stream))
    check([g['gate_id'] for g in gates] == ['A' + str(i) for i in range(1, 9)], 'MISSING_ADMISSION_CONDITION')
    check(all(g['evidence'] and g['required_before_admission'] for g in gates), 'UNTRACEABLE_GATE')
    check(not any(g['status'] == 'PASS' for g in gates), 'UNSUPPORTED_LIVE_PASS')
    checks.append('All eight operational admission conditions retain evidence and unresolved live actions')

    with (ROOT / 'RRM/engineering/F00-SIL-M02-R43/REQUIREMENT_DISPOSITION.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames
        prior = list(reader)
    with (ENG / 'REQUIREMENT_DISPOSITION.csv').open(newline='') as stream:
        now = list(csv.DictReader(stream))
    check(len(prior) == len(now) == 29 and all(a == {k: b[k] for k in fields} for a, b in zip(prior, now)),
          'HISTORICAL_MAPPING_DELTA')
    checks.append('All 29 prior mapping, acceptance and evidence fields unchanged')

    sources = read(EV / 'authority-and-input-sources.json')['source_sha256']
    for name, digest in sources.items():
        check(hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, 'SOURCE_CHANGED:' + name)
    check(read(EV / 'result-summary.json')['status'] == 'BLOCKED — ARTIFACT OWNER ACTION', 'FALSE_READY_CLAIM')
    checks.append('Authority/input source hashes and decisive blocked status consistent')
    print(json.dumps({'checks_passed': len(checks), 'checks': checks,
                      'scope': 'Offline handoff consistency only; no live publication, owner, lifecycle or requirement qualification'}, indent=2))


if __name__ == '__main__':
    main()
