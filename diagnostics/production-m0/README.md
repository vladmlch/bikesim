# BikeSim production M0, one state and two commands

A native Linux x86-64 diagnostic, not the CMake product build. The program loads
the public `welded_pinned` bootstrap from exact commit
`25ec20483aa885640cfd6edacaf7359a3cdcd805`. It calls the production codecs,
`SpindleController(M0)::compute/write`, the production engine wrappers and
`EqualityReactions`. The two independent model/data/controller owners receive
the same input state and 12 N·m request; only the rider-enable flag differs.
Both solves measure the actual equality force along the frame-up axis and the
rear foot-up axis. There is no accepted runtime interval or `mj_step`.

## Build and run

Use GCC 14.2.0, GNU binutils, Git, tar and Python 3.12+. Locate these public inputs:

- Official [MuJoCo 3.12.0](https://pypi.org/project/mujoco/3.12.0/) cp313 Linux
  x86-64 wheel, SHA-256 `7ec16ce408871a0a9157cc556958ab66cd34db9fc1dccd3ef07717170163a4e0`.
  Extract its header tree and core library; no Python package needs to run.
- Official [NumPy 2.5.2](https://pypi.org/project/numpy/2.5.2/) cp313 Linux x86-64
  wheel. Extract the three linked files from its `numpy.libs` directory and keep
  them together. The recipe checks each file's independent SHA-256 and exact
  ILP64 exports. The compiler switches for interpolation and NaN multiplication
  were measured with the same provider on Linux x86-64; the NaN experiment
  covers its measured quiet-NaN inputs, and that operation is outside this rig.
- Clean Git checkouts of RapidJSON
  [24b5e7a](https://github.com/Tencent/rapidjson/tree/24b5e7a8b27f42fa16b96fc70aade9106cf7102f)
  and toml++ [v3.4.0](https://github.com/marzer/tomlplusplus/tree/v3.4.0).
  The recipe checks header trees and the headers explicitly pinned by BikeSim.

```sh
python3 diagnostics/production-m0/build.py \
  --repo . --out /absolute/path/to/new-output \
  --mujoco-root "$MUJOCO_ROOT" --mujoco-lib "$MUJOCO_LIB" \
  --numpy-libs "$NUMPY_LIBS" --rapidjson "$RAPIDJSON_CHECKOUT" \
  --tomlplusplus "$TOMLPLUSPLUS_CHECKOUT" --run
```

Use `--preflight` instead of `--run` to verify the inputs without creating output, or omit `--run` for build only. The output directory must not exist. No network
operations, installs, or tracked tree writes are performed by the recipe.
The five optimized objects and the Debug dependency objects retain the same
project GCC warnings, stack limits and floating-point prerequisites. GCC
14.2.0 Release optimization emits `-Werror=null-dereference` in the stock
state codec; the same codec compiles with Debug optimization and all warnings
still enabled. The mixed diagnostic build is not a Release or platform
qualification. A second run on a different architecture does not establish
parity with an actual recorded frame.
