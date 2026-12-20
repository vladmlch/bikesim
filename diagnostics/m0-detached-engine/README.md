# Detached one-frame MuJoCo check

This standalone synthetic program uses only the official MuJoCo **3.12.0** C API
and a standard C++23 compiler. It does not import BikeSim models, configurations
or traces. It performs no integration, calls no `mj_step`, and writes no files.

## Run (Linux x86-64)

Set `MUJOCO_ROOT` to an independently verified extracted official MuJoCo 3.12.0
Linux x86-64 SDK, and `MUJOCO_LIB` to the absolute path of its verified
`libmujoco.so.3.12.0` (either in the SDK directory or in its `lib/` subdirectory).
Run in a disposable directory containing this source:

```sh
c++ -std=c++23 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion \
  -Werror -fno-fast-math -ffp-contract=off -isystem "$MUJOCO_ROOT/include" \
  detached_connect.cpp "$MUJOCO_LIB" \
  -Wl,-rpath,"${MUJOCO_LIB%/*}" -o detached_connect
./detached_connect
```

The program checks header/library versions; verify the SDK archive's integrity
separately. No install or special compiler runtime is required beyond what the
selected SDK and the C++ compiler support.

## What is checked

- A two-body point equality has three live `mjCNSTR_EQUALITY` rows and no contacts.
  A full `mj_forward` prepares position/velocity caches at a nonzero pose, rate,
  and time. Copies use `mj_copyData` and share only this immutable synthetic model.
- Two copies with identical controls run
  `mj_forwardSkip(m, d, mjSTAGE_VEL, 1)`. The solved `qacc`, constraint type/id,
  three constraint multipliers, generalized reaction and actuator forces match
  bit-for-bit between those copies. No call advanced time, position or velocity,
  and the source's observed inputs, cache and solve stay unchanged.
- A third copy has the same pre-solve values except for one actuator command.
  Both bodies' x accelerations and the live x reaction of the point equality must
  change. This is a counterexample to reconstructing a solve from just q/v.

The acceleration and reaction magnitudes are synthetic observations, not
calibration or engine goldens across platforms. The program does not establish
coverage across solver configurations, use of cloned mutable models, resumption
from a recording, or reproducibility of any BikeSim/Mac frame.
