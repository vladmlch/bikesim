# Moving M0: accepted foot loads and a same-call intervention

The native experiment starts with the public BikeSim `welded_pinned` fixture
from commit `f7ba4408f863aebbe708e011b28ebd488d82bccf`. It advances
`NativeRideRuntime` with a constant 30 N·m rider request. The accepted
trace and the two no-integration probes are different products.

- `diag-moving-v2.cpp` records real accepted intervals and selects the
  first predeclared moving transfer (5 N/3 rows on either flank, forward
  0.1 m/s, crank 1 rad/s, at most 96 intervening rows; horizon 1,280).
  It forks the actual pre-compute M0 input at the due tick into two owned
  models and data. Only `RiderCommand.enabled` changes. It saves the same
  integration SHA, actual control count and pedal reactions for both.
- `diag-moving-pose.cpp` repeats the same recipe capped at 296 accepted
  intervals and exports 26 qpos + 26 qvel per interval, names and the model
  validity fields. It contains no detached solver experiment. Verify its
  accepted TSV byte-for-byte against the first run, and its due state SHA
  against the first probe's SHA, before interpreting pose data.
- `moving-step-observer.diff` is a test-only overlay in a disposable copy.
  The observer is called immediately before the real M0 `compute` when
  `BIKE_MOVING_M0_WITNESS` is defined. It retains copies and does not write
  the live object. The three capture slots are two recent ticks and one
  retained crossing candidate. The overlay is not a production patch.

## Build from public pins

Linux x86-64, GCC 14.2.0, GNU binutils, Git/tar, Python 3.12. This is a
headless C++ diagnostic link, not the CMake product configuration.
Prepare the previous stock M0 objects with the public recipe in
`diagnostics/production-m0/README.md` (omit its `--run`), or use its
locally retained build artifacts. The profile keeps the full repository GCC
warning/required flags. The x86 numeric projections are measured for the
same provider, not copied from the ARM platform.

Set `REPO` to a Git checkout containing the commit above, `HANDOFF` to this
source directory, and `OLD_M0` to the earlier build output. Set
`MUJOCO_ROOT` to the directory containing its `include/` tree and
`libmujoco.so.3.12.0`. Set `NUMPY_PROVIDER` to a directory with
`numpy313/numpy.libs/`, `rapidjson-git/include/`, and
`tomlplusplus-git/include/` from the exact artifacts in the earlier recipe.
Use a provider layout that resolves all linked gfortran/quadmath files.

```sh
export OLD_M0 MUJOCO_ROOT NUMPY_PROVIDER
f7=f7ba4408f863aebbe708e011b28ebd488d82bccf
fixture=tests/fixtures/bootstrap/welded_pinned
work=$(mktemp -d)
mkdir "$work/stock" "$work/objects" "$work/logs"
git -C "$REPO" archive "$f7" CMakeLists.txt native/src \
  native/cmake/BikeCompilerPolicy.cmake "$fixture" | tar -xf - -C "$work/stock"
cp "$HANDOFF/"{diag-moving-v2.cpp,diag-moving-pose.cpp,moving_observer.hpp,compile-moving.py,compile-moving-step.py,link-moving.py,link-moving-pose.py} "$work/"
(cd "$work/stock" && git apply --check "$HANDOFF/moving-step-observer.diff" \
  && git apply "$HANDOFF/moving-step-observer.diff")
# The earlier retained build has this roster. For a build from build.py,
# derive it from its known object trees before starting these commands.
if ! test -f "$OLD_M0/link-object-roster-v3.txt"; then
  (cd "$OLD_M0" && find objects debug-objects -maxdepth 1 -name '*.o' -printf '%p\n' |
    LC_ALL=C sort > link-object-roster-v3.txt)
fi
(cd "$work" && \
 python3 -B compile-moving.py && \
 python3 -B compile-moving-step.py runtime/step.cpp && \
 python3 -B compile-moving.py runtime/native_contacts.cpp contact/tabulated_radial.cpp \
   diag-moving-v2.cpp diag-moving-pose.cpp && \
 python3 -B link-moving.py b && python3 -B link-moving-pose.py pose && \
 cmp link-roster-b.txt "$HANDOFF/link-roster-b.txt" && \
 cmp link-roster-pose.txt "$HANDOFF/link-roster-pose.txt")
```

The code reads model and clock metadata through the production loader.
Use the same model blob (`9357dd440f78cc6b0d1aa30123296a79289758017c52b63c3f5410f69faeef22`),
MuJoCo library (`bd3f702ace8a31e1046f746880387858a981d11b01772a55ebef48ffd55ea5b8`),
and OpenBLAS (`6cad8d2ad994ddc43d2ccdb0fb5d9458373ff1b87ef7ff420f2f94406eb8f082`).
Inspect `ldd` for actual image resolution before running:

```sh
(cd "$work" && mkdir observed pose &&
 OPENBLAS_NUM_THREADS=1 ./moving-b "stock/$fixture" observed/accepted.tsv observed/probe.tsv &&
 OPENBLAS_NUM_THREADS=1 ./moving-pose "stock/$fixture" pose/accepted.tsv pose/pose.tsv pose/joints.tsv &&
 cmp observed/accepted.tsv pose/accepted.tsv)
```

Compare the two strings in `observed/probe.tsv`'s `state_sha256` column
with the `DUE` line printed by the pose run. Do not equate admitted runtime
intervals with success under a strict validity policy, and do not compare
a zero-time response to a different interval's reaction.
