"""Independent exact rational oracle for synthetic projection and rejection."""
from fractions import Fraction as Q
import subprocess
import sys

M = [
    [8, 1, 0, 0, 1, 0], [1, 9, 0, 0, 1, 2],
    [0, 0, 7, 2, 0, 1], [0, 0, 2, 8, 0, 1],
    [1, 1, 0, 0, 9, 2], [0, 2, 1, 1, 2, 10],
]
a = [1, -2, 3, 0, 3, 2]
b = [3, -1, 5, -1, -1, 6]
t = [1, 4, 0, 2, 5, -1]
u = [3, 1, 0, 2, 5, -1]
bias = [7, 6, 5, 4, 3, 2]  # arbitrary, cancels in each comparison
legs = [((4, 1), (Q(1, 2), -2)), ((0, 3), (-1, Q(3, 2)))]

# Independent expression: subtract two *absolute* projections. The
# implementation computes the difference first, then the mass product.
def estimate(motion, torque, leg):
    ids, gains = leg
    return sum(g * (bias[i] + sum(c * x for c, x in zip(M[i], motion)) - torque[i])
               for i, g in zip(ids, gains))

def expected(before, after, prior, final, leg):
    idx, _ = leg
    initial = estimate(before, prior, leg)
    return [
        estimate(after, prior, leg) - initial,
        estimate([v if i in idx else before[i] for i, v in enumerate(after)],
                 prior, leg) - initial,
        estimate([before[i] if i in idx else v for i, v in enumerate(after)],
                 prior, leg) - initial,
        estimate(before, final, leg) - initial,
    ]

if len(sys.argv) != 2:
    raise SystemExit("usage: m0_projection_oracle.py path/to/executable")
def run(case):
    return subprocess.run([sys.argv[1], case], capture_output=True, text=True,
                          timeout=5, check=False)

cases = [
    ("baseline", a, b, t, u),
    ("swap", b, a, u, t),
    ("zero", a, a, t, t),
    ("other-only", a, [b[0], a[1], b[2], b[3], a[4], b[5]], t, u),
]
for case, before, after, prior, final in cases:
    r = run(case)
    if r.returncode or r.stderr:
        raise SystemExit(f"{case}: unexpected failure")
    actual = [[Q(y) for y in row.split()] for row in r.stdout.splitlines()]
    expected_rows = [expected(before, after, prior, final, leg) for leg in legs]
    if actual != expected_rows or any(row[0] != row[1] + row[2] for row in actual):
        raise SystemExit(f"{case}: inconsistent rows: {actual} != {expected_rows}")
    if case == "other-only" and not (actual[0][1] == 0 and actual[0][2] != 0):
        raise SystemExit("cross-coordinate case is not discriminating")
    print(case, "pass", actual)
negatives = (
    "bad-width", "bad-address", "negative-address", "duplicate-address",
    "bad-gamma", "bad-a", "bad-tau", "overflow", "incomplete", "nonfinite-result",
)
for case in negatives:
    r = run(case)
    if (r.returncode, r.stdout, r.stderr) != (3, "", "invalid-projection\n"):
        raise SystemExit(f"{case}: missing exact fail-before-output")
    print(case, "rejected")
print("PASS: 4 exact positive oracles + 10 targeted negatives; synthetic only")
