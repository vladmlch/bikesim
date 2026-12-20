# Rear-pedal support evidence (BikeSim, read-only)

This standalone diagnostic targets the native recording schema at
[391bde0](https://github.com/vladmlch/bikesim/tree/391bde032129948affbd0a55ed151dee2611a057).
It does not alter a writer, executable, model, simulation setting or policy.
It asks the exact owner-local `bike-recording` executable to open the sealed
recording, and emits one small JSON summary. Standard library only, Python
3.11+. Exit 0 means the read and evidence checks worked, **not** that the
ride passed any acceptance suite. Exit 2 means the input/read was rejected.

## Run

```sh
python3 -B tools/diagnostics/rider-support/support_audit.py "$SEALED_RUN_DIR" \
  --reader "$PINNED_BIKE_RECORDING" --reader-sha256 "$EXPECTED_READER_SHA256" \
  --manifest-sha256 "$EXPECTED_MANIFEST_SHA256" \
  --episode 0 --first 8 --last 15 --dt 0.005
```

Set the episode ID, range and dt from independent evidence specific to the
recording; the example values are illustrative. To inspect one interval,
use the same number for both range bounds. That cannot establish an
earlier crossing. Pin the two expected SHA-256 values from independent
provenance, not from the untrusted input at time of use. Keep the executable
and dependencies trusted, use canonical local paths and run on an immutable
owner-local recording, after the writer finished. A WAL, file changes during
the read, absent or duplicate physics ID, missing clock, an inconsistent
recorded dt, a discontinuity, or a truncated reader result reject. Actual
incoming/outgoing timestamps are used; time is not inferred from step ID.
Limit: 4096 intervals per read. Keep results local if they are sensitive.

The only SQL sent to the reader is a fixed SELECT scoped by decimal
nonnegative integers; no arbitrary query is accepted. The official reader
does the sealed manifest/payload, schema and native read-only checks. The
script adds pre/post identity checks but is not a security sandbox for an
untrusted executable or a live writer.

| Output | Exact source and meaning |
|---|---|
| `frame_press` | `channel_rider.rear_pedal_press_n`, a force on the rider along +Z of the **bike frame**, not world vertical. |
| `rear_pedal_minus6` | Rear pedal **only** on the selected range. Presence on every row is required for PASS or to assert the first crossing of the range. Exactly −6 N passes; any observed value below −6 N is a counterexample even when other rows are absent. An incomplete range can prove FAIL by a witness, not the earliest crossing or a whole-ride verdict. |
| `local_attachment_normal` | The period-close reconstructed wrench in `channel_rider.attachment_samples['foot_rear'].normal_n`; it is local +Z of the foot only for a proven spindle recording. No fallback to a global projection, no zero fill, no replacement of the official sample by the related `rider_welds` vector. MISSING means an incomplete local lane, not zero motion/force or separation. |
| `strict_recording` | Read official tags from `channel_model_status.attachment_violations` and independently show declared strict mode and effective spindle normal bounds where the sealed episode summary provides the required values. An absent tag cannot supply a missing sample or budget. An absent flag is not false and an absent bound is not zero. No second diagnostic strict engine and no claim that the absence of `foot_rear` tags establishes an acceptable ride. |

Resolved episode values are projected narrowly, not unsealed or substituted
from a default profile. Normal minima and maxima can be signed; published
normal bounds and stop mode do not encode all model gates. The diagnostic
outputs measurements and own start/end timestamps for the range endpoints,
plus the first ID at each fully covered minimum.
No full trace export. The source distinguishes incoming time from the end
time attached to a runtime monitor failure.

## Verification

```sh
cd tools/diagnostics/rider-support
python3 -B -m unittest -v
```

The test rig exercises the Python entry point with a synthetic
`bike-recording sql` stand-in including pin/WAL rejection, and checks
coverage, duplicates, phase continuity, exact threshold, metadata and local
absence. It does not certify the C++ reader or a physical trajectory. A
matching-version DuckDB synthetic SQL check is a separate proof.

To audit a specific recorded reaction, bind the episode and selected range to
an independently known native build, configuration and source. A discussion
about earlier controller inputs or probe accelerations needs separate,
phase-matched evidence. They cannot be recovered from this query.
