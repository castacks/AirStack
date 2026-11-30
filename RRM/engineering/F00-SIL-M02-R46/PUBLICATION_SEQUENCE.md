# Exact next publication sequence — NOT EXECUTED

Reuse R43/R44 four-file checksummed package unchanged. Proposed **new** dataset name: `airstack_osmo_dataset/rrm-f00-r43-51ec72d14a3a`, publication tag `r43`. This is an explicitly proposed destination, not a claim of an allocated or published version. Avoid a mutable tag as the final workflow input; record and pin the actual returned numeric/immutable version. Bucket qualification is mandatory because the configured default is different.

1. Outside R46scope, securely provision/configure bucket-scoped storage credentials and actual endpoint/region for this publishing context through the OSMO dataset/object-storage access-administration function. The installed CLI supports DATAcredentials with endpoint/access-key fields, but no `credential set`, local credential write or ACLoperation was performed. Future workflow consumption requires its own matching DATAcredential/access context; registering a server-side credential alone does not prove current local CLI profile resolution. Do not grant admin roles merely to bypass403introspection.
2. Recheck current auth and read-only permissions, recording UTC, identity projection and exit/error result without secrets:

```text
OSMO_CONFIG_FILE_DIR=/osmo/login/config /osmo/usr/bin/osmo dataset check airstack_osmo_dataset/rrm-f00-r43-51ec72d14a3a --access-type READ
OSMO_CONFIG_FILE_DIR=/osmo/login/config /osmo/usr/bin/osmo dataset check airstack_osmo_dataset/rrm-f00-r43-51ec72d14a3a --access-type WRITE
```

A non-AWS bucket-only check cannot settle PutObject; use an authorized effective-policy response if available, otherwise one bounded real publication is the minimum mission-relevant write proof. No proof is inferred from an empty listing or bucket read-write configuration.

3. Verify all four file sizes and SHA256 against unchanged `RRM/engineering/F00-SIL-M02-R44/PUBLICATION_REQUEST.json`, already rechecked in R46. Under **separate narrow PD authorization**, from `/root/AirStack`, execute exactly one dataset upload:

```text
OSMO_CONFIG_FILE_DIR=/osmo/login/config /osmo/usr/bin/osmo dataset upload --processes 1 --threads 2 airstack_osmo_dataset/rrm-f00-r43-51ec72d14a3a:r43 /tmp/rrm-r43-delivery/robot-d3580be0.verified.docker.tar /tmp/rrm-r43-delivery/f00-workspace-cdb2591cc.tar.gz RRM/evidence/F00-SIL-M02-R37/rrm-matched-r37-linux-x86_64.tar.gz RRM/evidence/F00-SIL-M02-R43/rrm-r43-release-review.tar.gz
```

Expected side effects: authenticated dataset-version create POST, backend object/multipart writes, manifest/checksum/finalization records, tag assignment and local transfer progress. No ACLmodification, registry push, workflow creation, simulation or instrumentation activation is part of this command. No overwrite/delete/resume/update/retry is implicitly approved. A failed transfer may leave a PENDING version or multipart objects: preserve exact returned identifiers/phase; stop and seek narrowly scoped cleanup/resume authority. Do not conceal partial publication or delete historical evidence. Transfer concurrency1x2 is an administrative bound, not a F00criterion; obtain explicit duration/disk/network and failure/cleanup budget before publication.

4. Record actual returned immutable version/reference and completion UTC. Use `osmo dataset info airstack_osmo_dataset/rrm-f00-r43-51ec72d14a3a --format-type json` and `osmo dataset inspect <actual-returned-version-reference> --format-type json`, plus READcheck on that real reference. Never put a guessed version in evidence. Confirm all four objects/bytes/expected SHA256 and an approved download/readback; directory checksum/ETag is not automatically the SHA256 of each archive. No signed object URLs or credential values in committed output.
5. For the separately assigned held workflow: bind its actual submitting/input-download principal and DATAendpoint credential; configure the returned version as an OSMOinput, preserve bothfalse hold flags, then verify received object bytes before any load/start. Target creation/load/access binding is not authorized here. A successful publication in recovered-5does not demonstrate future target access. Retain R44admission/lifecycle conditions and no physical/control path; no R45general owner referral is required to answer this technical access question.

## Narrow PD request

Authorize secure bucket-specific credential/profile/endpoint configuration for this publishing context, followed (after successful read-only checks or documented bucket-check limitations) by one exact four-artifact dataset-version upload and readback verification under an explicit bounded transfer/failure budget. Exclude ACLchanges, broad admin grants, workflow/hold/runtime operations and pushes. If credential provisioning is a separate administrator action, request only that technical action first. R46performs neither configuration nor publication.
