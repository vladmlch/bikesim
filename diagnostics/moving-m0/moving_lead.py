#!/usr/bin/env python3
"""Read back one phase of a moving BikeSim run; never launch a simulation."""
import argparse
import csv
from decimal import Decimal
from fractions import Fraction
import hashlib
import io
import json
from pathlib import Path
import re
import sys

PHASE = "accounted_interval"
REQUIRED = """interval_id start_s end_s root_vx crank_phase_rad crank_rate_rad_s
front_frame_n rear_frame_n front_local_n rear_local_n front_gap_m rear_gap_m
saddle_frame_n saddle_local_n saddle_gap_m grip_left_pull_n grip_right_pull_n""".split()
OPTIONAL = """front_tire_load_n rear_tire_load_n motor_torque_nm shift_active saddle_would_separate
front_actual_teeth rear_actual_teeth shaft_torque_nm""".split()
NONNEGATIVE = {"front_gap_m", "rear_gap_m", "saddle_gap_m", "grip_left_pull_n",
               "grip_right_pull_n", "front_tire_load_n", "rear_tire_load_n"}
MAY_BE_ABSENT = {"front_local_n", "rear_local_n", "front_gap_m", "rear_gap_m",
                 "saddle_frame_n", "saddle_local_n", "saddle_gap_m",
                 "grip_left_pull_n", "grip_right_pull_n"}
CLOCK_TOL = Fraction(1, 10**12)
MAX_ROWS = 1600
MAX_BYTES = 2 << 20


class Denied(ValueError):
    pass


def need(ok, code):
    if not ok:
        raise Denied(code)


def number(value):
    need(type(value) is str and len(value) <= 64
         and re.fullmatch(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]{1,2})?", value),
         "numeric-lane")
    d = Decimal(value)
    need(-40 <= d.as_tuple().exponent <= 20 and abs(d) <= 10**12, "numeric-domain")
    return Fraction(d)


def index(s):
    need(type(s) is str and re.fullmatch(r"(?:0|[1-9][0-9]{0,8})", s), "interval-id")
    return int(s)


def load_rows(body, first, last, dt):
    need(0 <= first <= last and 1 <= last - first + 1 <= MAX_ROWS, "extent")
    need(CLOCK_TOL < dt / 1024 and 0 < dt <= 1, "dt-domain")
    need(len(body) <= MAX_BYTES and body.endswith(b"\n"), "trace-size-or-framing")
    reader = csv.reader(io.StringIO(body.decode("utf-8"), newline=""), delimiter="\t", strict=True)
    header = next(reader, [])
    need(len(set(header)) == len(header) and all(k in REQUIRED + OPTIONAL for k in header)
         and all(k in header for k in REQUIRED), "trace-columns")
    prior_end = None
    rows = []
    for line in reader:
        need(len(line) == len(header) and first + len(rows) <= last, "row-width-or-extent")
        raw = dict(zip(header, line))
        idx = index(raw["interval_id"])
        need(idx == first + len(rows), "nonconsecutive-interval")
        row = dict(interval_id=idx)
        for k, s in raw.items():
            if k == "interval_id":
                continue
            if s == "" and (k in MAY_BE_ABSENT or k in OPTIONAL):
                row[k] = None
            elif k in ("saddle_would_separate", "shift_active"):
                need(s in ("0", "1"), "boolean-lane")
                row[k] = (s == "1")
            elif k in ("front_actual_teeth", "rear_actual_teeth"):
                row[k] = index(s)
                need(0 < row[k] <= 200, "gear-domain")
            else:
                row[k] = number(s)
                if k in NONNEGATIVE:
                    need(row[k] >= 0, "negative-gap-or-pull")
        a, b = row["start_s"], row["end_s"]
        need(0 <= a < b and abs((b-a) - dt) <= CLOCK_TOL
             and (prior_end is None or prior_end == a), "physical-clock")
        prior_end = b
        row["frame_lead_n"] = row["front_frame_n"] - row["rear_frame_n"]
        rows.append(row)
    need(len(rows) == last - first + 1, "missing-interval")
    return rows


def event(rows, min_lead, min_vx, min_rate, consecutive, max_gap,
          min_front_local=None, min_rear_local=None, control_steps=4):
    need(min_lead > 0 and min_vx > 0 and min_rate > 0
         and 1 <= consecutive <= 32 and 0 <= max_gap <= 128 and 1 <= control_steps <= 128, "selection-domain")
    need(all(x is None or isinstance(x, Fraction) for x in (min_front_local, min_rear_local)),
         "local-bound-type")
    runs, eligibility, movement, missing = [], {}, 0, 0
    for row in rows:
        eligible = row["root_vx"] >= min_vx and abs(row["crank_rate_rad_s"]) >= min_rate
        if eligible:
            movement += 1
        have = all(row[k] is not None for k in MAY_BE_ABSENT)
        if eligible and not have:
            missing += 1
        local_ok = have and (min_front_local is None or row["front_local_n"] >= min_front_local) and (
            min_rear_local is None or row["rear_local_n"] >= min_rear_local)
        eligibility[row["interval_id"]] = (eligible and local_ok, row)
        d = row["frame_lead_n"]
        sign = ((1 if d >= min_lead else -1) if abs(d) >= min_lead else 0) if eligible and local_ok else 0
        if sign and runs and runs[-1]["s"] == sign and runs[-1]["last"]["interval_id"] == row["interval_id"] - 1:
            runs[-1]["last"] = row
            runs[-1]["length"] += 1
        elif sign:
            runs.append(dict(s=sign, first=row, last=row, length=1))
    if missing:
        return dict(status="INCOMPLETE_CONTACT_EVIDENCE", eligible_motion=movement, missing=missing)
    eligible = [r for r in runs if r["length"] >= consecutive]
    # Order fixed by source interval. A short same-sign run is not a robust
    # flank. When a recent robust flank is too far away, no transition is made.
    for a, b in zip(eligible, eligible[1:]):
        left, right = a["last"]["interval_id"], b["first"]["interval_id"]
        if a["s"] == b["s"] or right-left-1 > max_gap:
            continue
        if not all(eligibility[i][0] for i in range(left, right+1)):
            continue
        cross = next(i for i in range(left+1, right+1)
                     if eligibility[i][1]["frame_lead_n"] * b["s"] > 0)
        return dict(status="LEAD_REVERSAL", eligible_motion=movement, missing=0,
                    from_flank=a["last"], to_flank=b["first"], crossing=eligibility[cross][1],
                    detect_interval=right + consecutive - 1, min_run=consecutive,
                    due_clock_candidate=cross - cross % control_steps)
    return dict(status="NO_EVENT", eligible_motion=movement, missing=0)


def sha256(body, expected):
    need(type(expected) is str and re.fullmatch(r"[0-9a-f]{64}", expected), "digest-shape")
    need(hashlib.sha256(body).hexdigest() == expected, "trace-digest-mismatch")


def output(value):
    # JSON values remain decimal strings; no rounding the observed binary64
    # serialization or the computed signed lead through a second float.
    if isinstance(value, Fraction):
        n = value.numerator
        q = value.denominator
        a = b = 0
        while q % 2 == 0:
            q //= 2
            a += 1
        while q % 5 == 0:
            q //= 5
            b += 1
        k = max(a, b)
        need(q == 1 and k <= 40, "decimal-encoding")
        n *= 2**(k-a) * 5**(k-b)
        digits = str(abs(n)).rjust(k+1, "0")
        whole, frac = (digits[:-k], digits[-k:].rstrip("0")) if k else (digits, "")
        return ("-" if n < 0 else "") + whole + ("." + frac if frac else "")
    if isinstance(value, dict):
        return {k: output(v) for k, v in value.items()}
    return value


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trace", type=Path)
    p.add_argument("--sha256", required=True, help="digest from producer terminal receipt")
    p.add_argument("--phase", required=True, choices=[PHASE], help="read the native accounting phase only")
    for key in ("first", "last", "consecutive", "max-gap", "control-steps"):
        p.add_argument("--" + key, required=True, type=int)
    for key in ("dt", "min-lead", "min-vx", "min-crank-rate"):
        p.add_argument("--" + key, required=True)
    p.add_argument("--min-front-local")
    p.add_argument("--min-rear-local")
    args = p.parse_args()
    try:
        with args.trace.open("rb") as stream:
            body = stream.read(MAX_BYTES+1)
        sha256(body, args.sha256)
        rows = load_rows(body, args.first, args.last, number(args.dt))
        report = event(rows, number(args.min_lead), number(args.min_vx),
                       number(args.min_crank_rate), args.consecutive, args.max_gap,
                       None if args.min_front_local is None else number(args.min_front_local),
                       None if args.min_rear_local is None else number(args.min_rear_local), args.control_steps)
        report.update(schema="bikesim-moving-support-lead/v1", phase=args.phase,
                      first=args.first, last=args.last, trace_sha256=args.sha256, rows=len(rows),
                      min_lead_n=args.min_lead, min_vx_mps=args.min_vx,
                      min_crank_rate_rad_s=args.min_crank_rate, max_gap_rows=args.max_gap,
                      control_steps=args.control_steps, min_front_local_n=args.min_front_local,
                      min_rear_local_n=args.min_rear_local, crank_phase_scope="as_recorded")
        print(json.dumps(output(report), sort_keys=True))
    except Denied as exc:
        print("moving trace rejected: " + str(exc), file=sys.stderr)
        return 2
    except (ValueError, UnicodeError, OSError, csv.Error):
        print("moving trace rejected: unreadable-or-malformed", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
