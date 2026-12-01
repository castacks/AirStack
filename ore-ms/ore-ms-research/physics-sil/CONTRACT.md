# Native RGB attenuation evidence contract

Adapter inputs are native renderer capture artifacts and separately recorded witnesses. This contract defines the export required from a later separately authorized run. The repository ships no positive native radiometry fixture. [Test rationale and acquisition](README.md) · [Machine-readable plan](plan.json)

## Shared setup directory

| File | Required content |
| --- | --- |
| `setup.json` | `schema` equal to `native-grey-absorption-path-length-v1`, `origin` equal to `native_isaac_rtx`, `length_unit` equal to `m`, `stage_meters_per_unit` equal to `1`, `format` equal to `rgba16f-le-HWC`, `shape_hwc` equal to `[25,33,4]` and `signal_unit` equal to `linear-renderer-unit`. Provide `runtime_sha256`, `stage_sha256`, `acquisition_sha256`, and a distinct `witness_sha256` for the witness implementation. Identify `session`, `render_product` and the fixed nonempty `attenuation_state`. `receipts` maps each of the three receipt filenames below to the SHA-256 of its bytes. |
| `stage.usda` | Exact root layer bytes pinned by `stage_sha256`. Use a self-contained stage or retain every resolved dependency and digest in the native settings receipt. |
| `runtime-identity.json`, `acquisition-source.json`, `witness-source.json` | Raw runtime identity record and separate capture/witness code manifests, pinned by `runtime_sha256`, `acquisition_sha256` and `witness_sha256` respectively. Retain the referenced code and complete provenance records. |
| `native-settings.json` | `producer` equal to `native_rtx`, matching `runtime_sha256` and `attenuation_state`, and `effective_settings` containing versioned native setting readback. Include the measured basis for `homogeneous_absorption_only`, `unprocessed_linear_color` and `native_update_verified`, which all must be true. |
| `geometry-witness.json` | `witness_sha256`, `reference_m`, `holdout_m`, and a nonempty `supporting_files_sha256` map of separate geometry records by bundle-relative pathname. Record camera pose, surveyed target intersections and the depth convention independently of color. |
| `radiometry-witness.json` | `witness_sha256`, `source_isolation_qualified: true`, and `transmission_bounds` with nonnegative values in dimensionless transmission for `linearity`, `source_leakage`, `drift` and `geometry_and_format`. Their sum must be ≤0.005. Include a nonempty `supporting_files_sha256` map of supporting controls and raw preflight records by bundle-relative pathname. |

SHA-256 values use 64 lowercase hex digits. `runtime_sha256` pins a runtime identity record with exact image, build and extension versions. `acquisition_sha256` and `witness_sha256` identify the distinct capture and witness implementations. Retain these implementations and their readback/transcript artifacts alongside the recordings for independent review. Hash consistency constrains byte identity. The original artifacts and independent custody substantiate the scientific provenance.

## Separate 5 m reference and 10 m holdout directories

Each directory carries a `manifest.json` with `role` equal to `reference` or `holdout`, `setup_sha256` equal to the hash of the raw shared `setup.json`, matching `origin`, `session` and `render_product`, and a `files` map. `files` contains exactly the two ledgers and the 16 raw frames for that length, keyed by relative pathname with hashes.

- `frames.json` is an array with one entry per frame. Required fields are `id` (unique alphanumeric ASCII string), `block` (0–3), `state` (`clear_off`, `clear_on`, `fog_off` or `fog_on`), `attenuation_state` (`clear` for the clear rows, otherwise the locked setup state), `sequence` (native witness ordinal), `packet_reference` (two nonnegative integers), and `native_time_hex` (canonical Python `float.hex()` of the observed native binary64 seconds). Match the state to an actual committed native update, independently of the display label or capture order.
- `witness.json` has the same association fields, and adds `witness_sha256`, `committed_state_verified: true` and `fresh_render_verified: true` from a separate state/frame observation path. An associated reference must be unique for every frame across both bundles. The 16 holdout witness ordinals must follow the reference. A static timeline may retain one native timestamp across multiple distinct, verified state/render updates. Preserve its exact value; do not round it or use it to infer R4 epochs.
- `frames/<id>.rgba16f` contains 6,600 uncompressed payload bytes in little-endian half-float, row-major `height × width × RGBA`. The adapter selects Green from row 12, column 16, with zero-based indexing. The pinned installation must qualify this export's layout and linearity with known controls before using it. Retain saturation, clipping, and stray-signal checks in the radiometry witness. The adapter refuses malformed or nonfinite/saturated center values.

Both ledgers are required even if the renderer holds simulation time fixed. Native timestamp equality is paired with exact frame identity and separately verified effective state. A ROS header timestamp, config value, assumed update or exposure inferred from frame order cannot substitute for those witnesses.

## Invocation after authorized acquisition

```sh
python3 compare.py lock /evidence/setup /evidence/reference /evidence/prediction-lock.json
# Acquire or release the sealed holdout only after the reference-only prediction is locked.
python3 compare.py compare /evidence/setup /evidence/reference /evidence/prediction-lock.json --holdout /evidence/holdout
```

The first command has no holdout input and uses exclusive creation for the lock. Preserve its bytes and custody before opening the holdout. The second verifies the lock by replaying the reference-only calculation, then scores the disjoint holdout. CLI exit codes for comparison are 0 for PASS, 1 for FAIL and 2 for NOT YET TESTABLE. An unauthorized or unqualified acquisition cannot yield a scientific verdict from unit-test data. [Comparison source](compare.py)
