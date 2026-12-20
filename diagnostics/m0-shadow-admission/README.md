# M0 shadow admission at four due ticks

Source-only native diagnostic for the `welded_pinned` Linux x86-64 fixture. The opt-in observer copies the incoming controller state and the ordered old/new plan before the stock `ControlClock::hold`. A later witness ties the same tick to the actual post-write force input and solver branch. All alternate solves and the plan/terms/coast transaction use detached storage after the ordinary run. The ordinary runtime never receives the selected shadow vector. No saddle, foot, or grip law is replaced.

## Source and build

Use branch tip `da321a5e278288934d0767317c26ede5fba1ee91` (tree `02cfb19ae2dbade7420600e5f3c92ad7b5a029c1`) or a descendant containing the moving diagnostic files. The production/fixture source for the test is `f7ba4408f863aebbe708e011b28ebd488d82bccf`. Follow the [moving diagnostic recipe](../moving-m0/native-runner/README.md) to prepare the authentic Linux x86-64 provider, regenerated headers and object closure. Its original `runtime+step.cpp.o` and `diag-moving-pose.cpp.o` are not used in the shadow link.

1. In a new work directory, extract `native/src` and the fixture from the full base commit with `git archive`. Use `git apply --check` and then apply `shadow-step.diff` inside that extracted tree. This is the cumulative test-only patch; don't also apply `moving-step-observer.diff` there. The patched `native/src/runtime/step.cpp` SHA-256 is `9a11407bfba10088f42bcab675392d22dd1ee352d2a7405a2881e70c65bb0110`.
2. With GCC 14.2 and the moving recipe's repository warning flags, `-std=c++23 -O0 -D_GLIBCXX_ASSERTIONS -ffp-contract=off -fno-fast-math -ffunction-sections -fdata-sections` and measured x86 provider defines, compile the patched Step TU with `-DBIKE_MOVING_M0_WITNESS=1 -DBIKE_SADDLE_HOLD_WITNESS=1` and the new diagnostic main as a separate TU. Add both source-only diagnostic directories to the headers, along with the pinned SDK/provider and generated include directories. This shadow `step.cpp` is a private build input, not a patch to the repository's normal target.
3. Link the new Step and main with the retained object closure listed in the [moving pose roster](../moving-m0/native-runner/link-roster-pose.txt), excluding `runtime+step.cpp.o` and `diag-moving-pose.cpp.o`: 78 retained objects and 2 new ones. Use the same `libmujoco.so.3.12.0` and `libscipy_openblas64_-61654e39.so`, runtime library paths and link flags from the moving recipe. The separate transaction test can be built with the native `io/hash.cpp` object and `-I native/src -I diagnostics/m0-shadow-admission`; it does not link MuJoCo or execute a ride.

## One native test

With `ELF` set to the just-built shadow executable, `FIXTURE` set to the extracted `tests/fixtures/bootstrap/welded_pinned`, and `DIAG` set to this directory:

```sh
umask 077
out=$(mktemp -d)
"$ELF" "$FIXTURE" "$out/accepted.tsv" "$out/pose.tsv" "$out/saddle.tsv" \
  "$out/effort.tsv" "$out/due.tsv" "$out/pair.tsv" "$out/joint.tsv" \
  "$out/attachment.tsv" "$out/tradeoff.tsv" "$out/power.tsv" "$out/selection.tsv" \
  "$out/selected.tsv" "$out/negatives.tsv" "$out/authority-plans.tsv" \
  "$DIAG/fraction-roster.tsv"
```

The caller roster is an external diagnostic input, not a product constant. It requests a stock-only anchor at #12 and one trial at #16, #20 and #24. Plan fractions come from that file; the diagnostic makes at most seven detached forward calls and no detached integration. `AUTHORITY_MISMATCH` is distinct from a measured `NO_FEASIBLE`; neither publishes into the diagnostic ledger. The executable emits up to four selected packets into diagnostic storage, never into the live controller. It does not interpret `NO_FEASIBLE` as a statement about unmeasured plans.

The previous ordinary data reference is the header and first 28 accepted/pose rows of the earlier native trajectory (35 ms, not the entire 370 ms trace). Expected hashes for the same provider/fixture are `76752d93e62b007d5978e05e8bdd645e2bc110561c18f3895fc817604be73745` for `accepted.tsv` and `bce90b915bf6a6323cd31d1edcc76a7dc16edebc81ba02fefba88839effbe15e` for `pose.tsv`. The old traces are post-run oracles, not inputs. #16 onward in the stock course retains its original model-invalid flag. A feasible detached candidate is not a subsequent simulated trajectory or a road result.
