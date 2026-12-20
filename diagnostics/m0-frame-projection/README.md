# M0 acceleration projection check

Standalone diagnostic algebra for the spindle controller's estimated leg
support. It separates the contribution of the leg's own acceleration
coordinates from the rest of the mass-matrix coupling, and holds the
acceleration term separate from the change in actuator torque. It is not a
model, a physics step, a rider controller, or a solved attachment reaction.

Run the portable synthetic check with a C++23 compiler and Python 3:

```sh
cd diagnostics/m0-frame-projection
out=$(mktemp -d)
c++ -std=c++23 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror \
  -fno-fast-math -ffp-contract=off m0_projection_test.cpp -o "$out/check"
python3 -B m0_projection_oracle.py "$out/check"
```

The Python Fraction implementation computes differences between independent
absolute estimates. Four positive cases cover the signed result, reversal,
zero and a contribution from other coordinates with the selected leg's
acceleration unchanged. Ten negatives check dimensions, DOF identity,
non-finite inputs, arithmetic overflow and incomplete mass-product output.

To interpret real data, both rows must come from the same authorized
model, incoming state, axis, DOF indexing and exact assembled frame. The
mass operator must be unchanged throughout the comparison. The estimated
projection is not the measured force. Matching this diagnostic alone does
not qualify an M0 command, prove contact, or certify a BikeSim build.
