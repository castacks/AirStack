# M11-SIL-T48 independent PALM reference acquisition

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 ·
predecessor `f929bcbe5` · branch `ore-ms-orb-development`.

**DATA NOT ESTABLISHED — 0/6 qualifying histories.** The published D12
record has the exact native probe and short-lag support. Its instantaneous
members span only about 90 s and describe sequential output from the
exposed D12 history. No additional record was identified with the same
grid and forcing, 600 s of continuous source-on data, and independent
turbulent initialization or forcing provenance. [Frozen T47 protocol](../independent-tail-persistence/PROTOCOL.md)

## Evidence acquisition register

| Source identifier | Access, provenance and disposition | Eligible histories |
|---|---|---:|
| NIRD RDA/Sigma2 v1 DOI `10.11582/2024.00142`, object collection UUID `2f530182-5748-4344-8190-24638fa31e37` | Retrieved and hashed the full 2,567-file manifest, directory summary and author RO-Crate. All listed data members are NetCDF. The D12 folder has 466 members, comprising 450 instantaneous pieces in six sections and 16 average/profile files. Checked the exact probe and time joins from original header and coordinate byte ranges. The publication's dataset supplement (Appendix C) and archive metadata describe case directories divided into time sections. No separate run or forcing ledger is listed. The public route supplied metadata, with no qualifying native scalar packet. [Publisher inventory](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/table_of_contents_10.11582_2024.00142.csv) · [Author metadata](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/dataset_metadata_10.11582_2024.00142.json) · [Publication and supplement](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/dynamics-of-concentration-fluctuations-within-passive-scalar-plumes-in-a-turbulent-neutral-boundary-layer/97A549E39AD0A9EC711296DBBF7B2E4B) |
| Catalogue mirror B2FIND `3135e7c7-86e4-543a-a42a-48a015b1f20f` and COMTESSA grant `670462` | The mirror refers to the same Sigma2 release. The project outputs and targeted searches for the D12 case name, authors and related run ledgers identified related studies but no second matching accession or public restart/forcing ledger. [B2FIND record](https://b2find.eudat.eu/dataset/3135e7c7-86e4-543a-a42a-48a015b1f20f) · [COMTESSA outputs](https://cordis.europa.eu/project/id/670462/results/it) |
| Other high-resolution Sigma2 groups and 2020 grid convergence study DOI `10.1007/S10546-020-00537-6` | Other high-resolution groups change source diameter or elevation. Related 12.5 mm groups `intres_fnl_12mm`, `lowres_fnl_12mm` and `minres_fnl_12mm` vary resolution and have directory windows within nominal 120–300 s. Different grids and truncated windows cannot supply matching independent D12 histories. No alternate qualifying raw accession was identified through the convergence paper. [Convergence methods](https://link.springer.com/article/10.1007/S10546-020-00537-6) · [Archive group summary](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/summary_contents_10.11582_2024.00142.csv) |
| `AMT_radiation` and author Zenodo `3898174` | The linked UV-camera/SO₂ archive provides camera-case simulation snapshots and radiative transfer inputs/outputs. The small author README matched the publisher MD5. It identifies the snapshot series by the camera configurations. No matched D12 probe, steady-source span or independent pedigree is documented. The 6.13 GB LES ZIP was left at source. [Author archive metadata](https://zenodo.org/api/records/3898174) · [Article and data availability](https://amt.copernicus.org/articles/13/3303/2020/) |
| Local ORE-MS checkout and Box `ore-ms/ore-ms-research`, `ore-ms/backups` | Compared tracked PALM provenance and the retained prior D12 readbacks. Read-only Box listings covered 519 research and 1,658 backup filenames. No directly identified D12 run ledger, independent-history record or matched native probe export surfaced. Box scope is filename-level discovery across these two visible trees. Contents of unrelated backup bundles were outside the search. [T33 field readback](../atmospheric-flow-evidence/README.md) · [T34 prior exposure](../d12-width-forecast/README.md) · [T46 replay scope](../palm-replay-live/T46_SINGLE_GPU_REPLAY.md) |

## What the original D12 headers establish

The earlier 120–150 s and 150–180 s directories contain average/profile
files only. Each instantaneous directory has 75 time-slice files with
parent-local indices 1–18,750. The first and last member of each section
bind to the same `higres_fnl_12mm` case through their PALM titles and NCO
source history. Native coordinate axes match across all 12 inspected
edges and contain `(3.198046875, 0.39921875, 0.15234375) m` to storage
precision. The scalar header records float32 and kg/m³ and the time axis
uses native simulation seconds.

| PALM section | First native time (s) | Last native time (s) |
|---|---:|---:|
| .06 | 180.0008225 | 195.0000765 |
| .07 | 195.0008225 | 210.0000815 |
| .08 | 210.0008535 | 225.0003245 |
| .09 | 225.0010765 | 240.0001815 |
| .10 | 240.0009435 | 255.0003175 |
| .11 | 255.0010645 | 270.0001195 |

The five joins fall between 0.746 and 0.772 ms. Within the inspected
edge members, native steps range from 0.706 to 1.175 ms. The edge
timestamps span 89.999297 s. The range reader verified 84 HTTP 206
responses totaling 662,502 bytes, retaining exact object identities,
ETags and range hashes. Publisher MD5 values refer to full NetCDF
members and were recorded without whole-file verification. Only file
headers and coordinate arrays were inspected. No scalar series was
extracted.

NCO selection and native joins demonstrate continuity of the public
output. The published duration fails T47 even before any judgment about
within-run lag eligibility. Previously exposed D12 samples and T46's
three replayed revisions cannot add fresh histories. The original
request remains for each independent setup and restart lineage,
post-equilibration source-on interval, point coordinate and encoding,
and full timestamp support at each frozen 25 ms pair endpoint. No
qualifying record has been located behind an access barrier.

## Recommended next action

Seek Program Director approval for one **existence and access inquiry**
to Massimo Cassiani, the dataset author listed at `mc@nilu.no` in the
publisher's RO-Crate. The request below is for approval. It has not
been sent. [Publisher author record](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/dataset_metadata_10.11582_2024.00142.json)

> **Subject — Archived independent D12 PALM histories**
>
> We are checking whether six independently evolved realizations of
> the published D12 neutral plume already exist outside the public
> `10.11582/2024.00142` output. If they do, could you share accession
> IDs or an access route and a run ledger identifying the distinct
> initialization or forcing histories and source-on/equilibration
> times? We need only a contiguous 600 s native-time `s_yz` record
> per run at `(3.198046875, 0.39921875, 0.15234375) m`, with original
> timestamps and encoding, matching D12 grid/forcing/solver
> configuration, and parent file identifiers and hashes. A compact
> author export or read access would be sufficient. This inquiry is
> limited to existing runs.

## Evidence and scope

Original manifests, the Zenodo record and verified author README,
D12 edge header receipts and timestamp vectors, and the bounded Box
listings are retained outside Git at `/root/ore-ms-artifacts/t48/`.
The checked evidence manifest SHA-256 is
`70b92a59f1634fac90f5a2be72c27fe52550e690c360ef7d047cc2bf71d89a89`.
No qualifying scalar packet exists in this acquisition. The T47
protocol SHA-256 remains
`521aaac3b1f289267d93938ae223b827b128f6d597260d15f5039e93411f1446`.
T48 ran no scorer or simulation. M11/WP04 V02/V06 and M05-R06
realization provenance retain their T47 assignments. Existing M11
scientific findings and acceptance dispositions remain in force.
[Scientific status](../../M11_SCIENTIFIC_STATUS.md)
