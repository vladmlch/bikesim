# Independent post-run audit

The experiment takes a fresh, empty output directory. Reserve separate private run and evidence directories; run once with umask 077 so the files have mode 0600. A caller may retain the child's exact stdout in `run/native.log`, its terminal status as `rc=0 seconds=<wall_seconds_to_4_decimal_places>` in `run/native.rc`, and the child's raw files under `run/evidence`. List all 13 evidence leaves in `run/output.sha256`, one lowercase SHA-256, two spaces, and a basename per line. Only use the success envelope after the child has exited normally; preserve any failure as-is. The script is read-only and refuses a missing or invalid receipt.

`python3 -B audit_motor_match.py /canonical/matched/run /canonical/original/R2/run`

The second input is the exact original R2 terminal recording, verified by its archived output index. It is not read by the native test and does not provide commands or state. The audit compares A's full recorded physical projection on the same four intervals, both delivered torque traces, matching donor hashes, measured pedal and motor work, contact reserves, and native validity. The native diagnostic can emit a failure file rather than a successful evidence set.
