# airstack-dev-370 preservation receipt

14 December 2026 UTC · [Machine-readable receipt](preservation-20261214.json)

The OSMO record at 2026-12-14 16:16:30 UTC reported **RUNNING** for UUID
`e5f8122f472249898990b3c78687e713`. The scheduled deadline was **17:56:52 UTC**,
with **1 h 40 min 21 s** remaining at observation. Isaac and PX4 were running
at closeout. No logger, simulation or workflow control command was issued.

## PX4 active recording

The open file was `/tmp/tmpywggpy_1/log/2026-12-13/18_08_56.ulg`, held by host PX4 PID
31723 on descriptor 9. The two files below cover
byte offsets zero through 18,678,578,618. Both transfer
files matched independent Box SHA-256 read-back, exact byte counts and
bounded rereads from the same active inode.

| Artifact | Bytes | SHA-256 |
|---|---:|---|
| `live-prefix.ulg` | 18,531,827,849 | `559481423490dca03c09ec4bb926164e1ec846bbad9091eaf4c124586031666d` |
| `live-tail.bin` | 146,750,770 | `27db873ff138197e1c8a1c04397435308ece44f4264ae353cc8ef22daa7cac70` |
| Exact concatenation in file order | 18,678,578,619 | `aa7773650e98a92dff43c7db35cc48ba9d697af164149184ca6ec1c6fa2652bc` |

The initial prefix had 167,672,058 complete framed ULog
records and 0 trailing incomplete bytes.
The framing check did not decode telemetry. For reconstruction, concatenate
`live-prefix.ulg` followed by `live-tail.bin` and check the combined digest.
This is a **provisional live snapshot** through the cutoff
`2026-12-14T16:16:00.042221+00:00`. The continuing tail, any buffered
records and final logger closure still require authorized preservation.
At closeout the same file contained 7,654,691 additional bytes beyond the cutoff.
[PX4 Box folder](https://app.box.com/folder/447209269966)

## Research evidence

| Artifact | Bytes | SHA-256 |
|---|---:|---|
| `T74-T75A-tracked-evidence.tar.gz` | 689,073 | `bdfb766004f1adcf798e149418b318cff6bc6ee31dbffc02ac05d5d0107b1caf` |
| `T75A-raw-fixtures.tar` | 4,199,075,840 | `fc0c7a75d5d3fc9b1ef033d0b04dc4797375e2deb22d2217ca70c8e0129c3548` |
| `evidence-source-revision.txt` | 41 | `42ebcafa8a0db602ff0a800ab57ece1a5b6400b8399e9caba87d36df895a6b8b` |
| `workspace-inventory.txt` | 2,158 | `c72845efc5fc1ea7eef385d3857d4d59db7b3f7c95937ea55e574961352a795b` |
| `operations-snapshot.tar.gz` | 38,741 | `77bdaaf32f4a4fd989629a0e0cb8597080d5ca3eb3de8b403a92af925a5e64cf` |

The raw fixture archive includes T75A's full and reduced CPU grids,
uninterrupted and restarted outputs, step journals, checkpoint digests
and injected partial writes. The tracked evidence archive contains T74,
T75 and T75A reports, code and results, the M08 configuration, scientific
status and the dashboard at `e4d8832f257205b456cb030af1b43c9d6d1bae45`.
Every new evidence file and its checksum index matched a separate Box
read-back. The parent folder also contains the Isaac runtime log snapshot,
archive roster checks and workflow observation. [Research Box folder](https://app.box.com/folder/447210052722) · [Preservation parent folder](https://app.box.com/folder/447206284204)

The T69 and T71 Box indexes matched their historical digests, all 220 and
230 indexed objects respectively appeared in the remote roster, and both
terminal checkpoints matched a fresh streamed SHA-256. The T71 frames
restored in workspace scratch duplicate the T71 archive. The publisher
ZIP is already in T71 provenance. The named raw fixtures and active ULog
were the unique research and recording artifacts identified in this
workspace inventory. Data written to the live ULog beyond the final
snapshot remains at risk on expiration. [T69 Box archive](https://app.box.com/folder/446733148180) · [T71 Box archive](https://app.box.com/folder/446736911841)
