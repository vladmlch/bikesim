# M0 phase capture packet gate

Standalone, standard library only (Python 3.11+). This is a **consumer of an
owner-sealed future observation**, not an instrumented BikeSim executable, a
capture producer, a cold-restore codec, or a numerical comparison. It asks for
no new solve, launches no programs, does no native initialization, and neither
reads nor writes an original BikeSim recording.

```sh
python3 -B diagnostics/m0-phase-capture/capture_gate.py "$PRIVATE_PACKET" \
  --authority-sha256 "$INDEPENDENT_APPROVED_CAPTURE_SHA256"
cd diagnostics/m0-phase-capture
python3 -B -m unittest -v
```

The packet directory is canonical, owner-only 0700, with single-link regular
0600 leaves. The operator supplies an expected authority digest **from a
previously verified capture receipt**, never by hashing the candidate and then
auto-accepting it. Authority pins every named leaf. The JSON is written in UTF‑8
and cannot contain duplicate fields. Numeric state and force values use 16
lowercase hex digits of an IEEE-754 binary64 bit pattern (big-endian spelling,
independent of file host byte order); timestamps and the signs of zeros in
matched phases remain distinguishable. Use the artificial factory in
`test_capture_gate.py` solely as a schema example. Fixtures are rejected unless
explicitly enabled, and even then return `fixture_contract_only`. A packet with
native provenance can at most return `owner_packet_bound_only`: one never gets
a physics or Mac pass as a result of running this reader.

## Scope of the first producer

Use the normal `NativeResearchRuntime::advance_control` route for a new
observation on the exact ARM64 Mac recipe, not `probe_inputs` or the cold golden
entry point. Reserve a bounded owned capture sink before advancing. Reuse an
explicit NULL-by-default, private per-runtime pointer if implementing a producer;
no global hook, no CLI or archive schema change in this proposal. No recording,
allocation, model serialization, external reads, throwing callbacks, or new
solver action inside the opted-in live phase callbacks: copy pre-sized typed
ranges to a separate buffer, set an explicit incomplete flag on overflow,
serialize only from the detached owner after the original pass. Measure observer
off/on parity separately before using a new observation as evidence. Compare all
causal output for the prefix, not merely selected displays.

| Observer point on `25ec2048` (product equals `391bde0`) | Actual witness |
|---|---|
| `step.cpp:1248–1249,1504–1534` | On a normal advancing, noninitializing real control tick only, after the existing `refresh_forward` and before `compute`. Capture exact `RiderCommand`, availability, recovery flag, and optional sensed crank torque (null differs from zero), resolved controller variant, ordered force input and `mjSTATE_INTEGRATION`. Distinguish M0 from legacy and M2K2. |
| `spindle_controller.cpp:1901–1953` | Inside the already executing M0 detached branch, capture actual ordered candidate `ctrl/qacc` after each existing solver call, with same source time, not a second run and not a cache hit renamed as a solve. Require the producer to retain candidate/limiter labels outside the gate when that comparison is sought. |
| `step.cpp:1535–1543` + `spindle_controller.cpp:2084–2117` | Each live advancing interval from source to target: ordered planned torque and whether recomputed or held; separately copy the actual post-`write` actuator vector. The held plan stays the same, but its delivered torque can change through current-velocity constraints. Do not equate any other actuator with the held rider plan. |
| `step.cpp:1591–1593,1726–1776` | Final pre-integration input after the final force write, staged attachment preparation and before the *existing* engine call. Capture model/asset identity and typed state+forces here. The earlier full refresh at 1548 may be followed by extra resistance or ideal-speed ctrl, so its arena does not automatically solve this exact final force. Bind the real path selected by freshness and the seven input bit comparisons at `1185–1216`; a stale cache is full engine step. |
| `step.cpp:1777–1791,1828–1842,1950–1955` | Bind the solved interval (incoming ID/time plus actual end time) and copy solved force/acceleration and efc identity/rows before settlement/endpoint forward changes the view. Independent producer must bind the actual MuJoCo ID of the rear spindle connect to the owner model, not simply choose three rows. |
| `runtime.cpp:701–734` and `research.cpp:277–291,360–383` | Publish phase witness only after true accounted/consumed row and ordinary recorder seal are independently verified. Cursor and a raw step are not proof of accounting. A physically invalid row can still be recorded/acknowledged; preserve its `model_valid` bit separately in the result. No extra flush, fake ack or direct step to satisfy this validator. |

Two phase MJB leaves are the **effective** model at the observation, preserving
mutable brake and transmission settings, not the setup model or final
golden model by default. Archive them from a same-owner immutable copy or
equivalent reviewed exact owner snapshot, outside live callbacks. The two
prepared leaves are the producer's versioned phase-specific exact read sets
(engine skip caches and options plus relevant M0/step owner state); the gate
only pins those bytes and rejects substituting another phase. It does not
decode/restore a raw `mjData` arena or assume a portable prepared-state format.
`mjSTATE_INTEGRATION` is checked in
[MuJoCo 3.12.0 bit order](https://github.com/google-deepmind/mujoco/blob/3.12.0/src/engine/engine_support.c#L137-L247);
it covers history, warmstart, actuator state, generalized/Cartesian forces,
active equalities, mocap and user state, not the prepared caches or BikeSim
owners. The current native wrapper rejects plugins; the gate scopes to that.

Configuration and applied tape are the retained same-run owner assets (which
may be separately reconstructed only with a documented exact owner join).
`native-identity.json` binds source-baseline plus compiled effective source
digest, effective Git tree OID, native binary, actually loaded MuJoCo and FP/numerics provider receipt,
observer identity and thread FPCR. The gate checks shape and provenance pins,
not whether a passive owner lied, whether the opaque prepared bytes are a
complete native read-set, whether force vector values really sum to the native
accumulator, or whether the underlying DB contains the asserted rows. Force
qualification is `named_lane_shapes_only`. V1 requires the complete summary
and its pin in the manifest; a summary writer failure is a packaging HOLD,
not model invalidity. Before blessing the authority, the operator uses the native
read-only reader against the actual sealed database and verifies UUID,
generation, config/recipe, ordered force lanes and recorded phases. Keep
original archived data, authority, and any newly instrumented run distinct.

If original bytes are unavailable, if the capture has an unsupported rider
variant, no actual existing detached M0 probes, no real held source, no active
rear connect at both phases, incomplete owner read sets, no live Mac provider
identity, or no genuine normal recorded row acknowledgment, report the exact
HOLD. Never generate a retroactive packet from q/v or another platform. The
prepared leaves still need an independently reviewed native producer and
same-snapshot proof before even one replay is warranted.
