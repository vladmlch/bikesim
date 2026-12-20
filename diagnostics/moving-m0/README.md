# Moving M0 support lead: accepted intervals

Stdlib only, Python 3.11+. This command reads tab-separated rows emitted from
native accounting, never an endpoint dump or a detached controller solve.
Supply the TSV SHA and exact extent from the producer receipt. Keep the
executable, source, model, configuration, run ID and terminal result in that
receipt. The reader verifies the passed SHA and a complete phase-consistent
table; it does not authenticate the producer by inspecting TSV columns.

```sh
python3 -B diagnostics/moving-m0/moving_lead.py "$NATIVE_TRACE" \
  --sha256 "$EXPECTED_TSV_SHA256" --phase accounted_interval \
  --first "$FIRST_ACCEPTED_ID" --last "$LAST_ACCEPTED_ID" --dt 0.00125 \
  --min-lead 5 --min-vx 0.10 --min-crank-rate 1 \
  --consecutive 3 --max-gap 96 --control-steps 4
cd diagnostics/moving-m0 && python3 -B -m unittest -v
```

These command values describe the declared experiment, not defaults. Pin
changed limits before observing results. To claim a first event, use the whole
declared search prefix. An optional signed local normal cutoff can be set for
each foot if preregistered; its absence is not a positive-support claim.

## Table and zero-crossing rule

One header and one line per consecutive accepted interval:

* `interval_id,start_s,end_s`: actual start/end from the same
  `PhysicalSampleData`, with adjacent clocks agreeing.
* `root_vx,crank_phase_rad,crank_rate_rad_s`: incoming state from that
  interval. Locate the DOFs from the model. An inspection on a later
  endpoint cannot supply these fields.
* `front_frame_n,rear_frame_n,saddle_frame_n`: signed frame +Z reaction from
  `rider_welds`. For a pin saddle there is no flat-pad implicit substitute.
  `front_local_n,rear_local_n,saddle_local_n` and corresponding `*_gap_m`
  are same-interval `attachment_samples` keys `foot_front,foot_rear,saddle`.
  Left/right foot axes differ from the frame axis. A negative signed normal is
  meaningful even with a closed spindle constraint, and is not world vertical.
  Full per-step projection requires capture detail on every compared row.
* `grip_left_pull_n,grip_right_pull_n`: native solved pull magnitudes, not
  world vertical hand forces. Optional extras are listed in the reader.
  A boolean in this wire is 0 or 1. Blank optional/missing reaction fields
  remain missing, never filled with zero. A missing contact value on a moving
  candidate row results in `INCOMPLETE_CONTACT_EVIDENCE`.

The program computes `D = front_frame_n - rear_frame_n` exactly from decimal
text using rational arithmetic. It selects the first pair of opposite robust
flanks. Each must reach the registered margin for consecutive rows, with at
most the registered gap between them. The motion and requested contact
qualification apply throughout the bracket, not just at its ends. Within it
the crossing is the first row strictly into the opposite sign. Exact zero
stays neutral. The detection interval completes the final robust flank and can
occur later. The program returns the two signed flank measurements,
the crossing row, and a clock-only prior-or-same re-evaluation candidate.
Check the latter with the native observer: an advancing controller call
after refresh, not a held row or initialization/probe.

Native source on
[`f7ba4408`](https://github.com/vladmlch/bikesim/tree/f7ba4408f863aebbe708e011b28ebd488d82bccf):
`native/src/runtime/step.cpp:795-828,1697-1699,2197-2209,2240-2246`;
`native/src/runtime/accounting.cpp:225-244,720-750`;
`native/src/runtime/research.cpp:612-620`.

## Comparing the detached experiment

The stock short-run producer can emit a second two-row TSV at the actual
recompute source selected on the accepted table. Use its terminal receipt;
a partial/nonzero run cannot supply a pair verdict.

```sh
python3 -B diagnostics/moving-m0/moving_pair_readback.py \
  --accepted "$NATIVE_TRACE" --accepted-sha256 "$EXPECTED_TSV_SHA256" \
  --probe "$DETACHED_TRACE" --probe-sha256 "$EXPECTED_PROBE_SHA256" \
  --last "$LAST_ACCEPTED_ID" --native-rc "$PRODUCER_RC"
```

This adapter binds the stock run's declared initial index, dt, period and
lead-selection rule. It matches the real due interval and its *incoming*
time and velocities to the chosen accepted crossing, then tests the labelled
pair's shared prepared-state hash, equal request and nonzero vs zero
rider actuation. The twin-arm state hash comes from one common source;
the CLI cannot independently prove the producer cloned it or left other
actuators unchanged. The native producer source and terminal receipt supply
those assertions.  Compare active/neutral at the same M0 entry and prepared
owner state. Prove a matching source generation/clock, model/provider and
complete causal input, only the stated actuator intervention, and no advance.
Report both signed frame loads, both foot normals and contact observations.
Compute `D_active - D_neutral` only from these two solutions at one state.
Do not treat the neutral result and a later accepted force as two solutions
at one state. Agreement of direction may support an immediate contribution,
not causation for the accepted trajectory reversal. The Darwin-specific
`m0-phase-capture/capture_gate.py` is neither used nor opened up for this run.

## Pose companion readback

The companion native producer emits the original support TSV again plus a
26-position/26-velocity table and the joint name/index table. First require a
successful terminal receipt, byte-identical complete support TSV, and the same
source state hash at the observed due tick. Then project only the chosen
state rows:

```sh
python3 -B diagnostics/moving-m0/moving_pose_readback.py \
  --accepted-original "$ORIGINAL_TRACE" --accepted-rebuilt "$COMPANION_TRACE" \
  --accepted-sha256 "$EXPECTED_ORIGINAL_SHA" --pose "$POSE_TRACE" \
  --pose-sha256 "$EXPECTED_POSE_SHA" --catalog "$JOINT_CATALOG" \
  --catalog-sha256 "$EXPECTED_CATALOG_SHA" --due-sha256 "$ACTUAL_DUE_STATE_SHA" \
  --expected-due-sha256 "$ORIGINAL_DUE_STATE_SHA" --native-rc "$COMPANION_RC" \
  --last "$LAST_ID" --first-selected "$FIRST_SELECTED" --last-selected "$LAST_SELECTED"
```

This checks catalog bijectivity and the complete row/clock join, then crosschecks
crank and world-root X fields against the incoming support TSV. Do not equate
changes in the world-axis root-coordinate difference with the longitudinal
displacement in a rotating bike frame. Angles are joint coordinates. The
first model violation is sticky; the count of false model-valid bits is not
a count of distinct violations. Results remain diagnostics of the selected
native trajectory, not cross-platform, source-restart, road or physical
acceptance validation.
