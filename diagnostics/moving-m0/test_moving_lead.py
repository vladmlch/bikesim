#!/usr/bin/env python3
"""Readback contract tests: generated rows only, no BikeSim engine."""
from decimal import Decimal
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import moving_lead as audit


def row(i, lead="0", **edits):
    row = dict(interval_id=i, start_s=str(Decimal(i)/800), end_s=str(Decimal(i+1)/800),
               root_vx=".7", crank_phase_rad=".33", crank_rate_rad_s="3.1",
               front_frame_n=str(Decimal(30)+Decimal(lead)), rear_frame_n="30",
               front_local_n="25", rear_local_n="30", front_gap_m="0",
               rear_gap_m=".00001", saddle_frame_n="121", saddle_local_n="120",
               saddle_gap_m=".00002", grip_left_pull_n="4", grip_right_pull_n="5")
    row.update(edits)
    return row


def rows_for(leads, first=20):
    return [row(i, x) for i, x in enumerate(leads, first)]


def payload(rows, order=None):
    columns = audit.REQUIRED if order is None else order
    lines = ["\t".join(columns)]
    lines.extend("\t".join(str(r[k]) for k in columns) for r in rows)
    return ("\n".join(lines)+"\n").encode()


def result(rows, first=20, bridge=96, **limits):
    real = audit.load_rows(payload(rows), first, first+len(rows)-1, Fraction(1,800))
    return audit.event(real, 5, Fraction(1,10), 1, 3, bridge, **limits)


class TestReader(unittest.TestCase):
    def setUp(self):
        self.trace = rows_for(["5", "6", "5", ".01", "0", "-.01", "-5", "-6", "-5"])

    def test_selects_first_sign_crossing_not_detect_row(self):
        r = result(self.trace)
        self.assertEqual(r["status"], "LEAD_REVERSAL")
        self.assertEqual(r["from_flank"]["interval_id"], 22)
        self.assertEqual(r["crossing"]["interval_id"], 25)
        self.assertEqual(r["to_flank"]["interval_id"], 26)
        self.assertEqual(r["detect_interval"], 28)
        self.assertEqual(r["due_clock_candidate"], 24)

    def test_lead_math_exact_and_local_normals_distinct(self):
        self.trace[6].update(front_local_n="-13.00", rear_local_n="5.000")
        r = audit.output(result(self.trace))
        self.assertEqual(r["to_flank"]["frame_lead_n"], "-5")
        self.assertEqual(r["to_flank"]["front_local_n"], "-13")
        self.assertEqual(r["to_flank"]["rear_local_n"], "5")
        self.assertEqual(r["crossing"]["frame_lead_n"], "-0.01")

    def test_hold_moving_missing_contact_never_no_event_or_positive(self):
        self.trace[3]["rear_local_n"] = ""
        self.assertEqual(result(self.trace)["status"], "INCOMPLETE_CONTACT_EVIDENCE")

    def test_no_bridge_across_stationary_row_or_wrong_cadence(self):
        for lane, value in (("root_vx", "0"), ("crank_rate_rad_s", ".9")):
            with self.subTest(lane=lane):
                trace = [r.copy() for r in self.trace]
                trace[4][lane] = value
                self.assertEqual(result(trace)["status"], "NO_EVENT")

    def test_transient_single_crossing_not_a_reversal(self):
        self.assertEqual(result(rows_for(["5", "6", "7", "-10", "0", "7", "6", "6"]))["status"], "NO_EVENT")

    def test_96_row_bridge_is_inclusive(self):
        for n in (96,97):
            with self.subTest(n=n):
                trace = rows_for(["5"]*3 + ["0"]*n + ["-5"]*3)
                expected = "LEAD_REVERSAL" if n==96 else "NO_EVENT"
                self.assertEqual(result(trace)["status"], expected)

    def test_registered_local_floor_does_not_change_axis(self):
        self.assertEqual(result(self.trace, min_front_local=Fraction(26))["status"], "NO_EVENT")
        self.assertEqual(result(self.trace, min_front_local=Fraction(25))["status"], "LEAD_REVERSAL")

    def test_reverse_direction_supported(self):
        r = result(rows_for(["-5", "-6", "-7", "0", ".5", "6", "5", "7"]))
        self.assertEqual(r["status"], "LEAD_REVERSAL")
        self.assertEqual(r["crossing"]["interval_id"],24)

    def test_endpoint_phase_cannot_be_forged_by_row_time(self):
        for k, v in (("start_s", ".04"), ("end_time", ".04")):
            with self.subTest(k=k):
                trace = [r.copy() for r in self.trace]
                if k == "end_time":
                    trace[2]["end_s"] = v
                else:
                    trace[2][k] = v
                with self.assertRaisesRegex(audit.Denied, "physical-clock"):
                    result(trace)

    def test_missing_original_or_duplicate_row_fails(self):
        for tr in (self.trace[1:], self.trace[:2]+self.trace[1:]):
            with self.assertRaisesRegex(audit.Denied,"nonconsecutive-interval"):
                result(tr)

    def test_invalid_nonfinite_and_fake_pull(self):
        for name, value in (("root_vx","NaN"),("grip_right_pull_n","-4"),("rear_gap_m","-1e-4")):
            with self.subTest(name=name):
                trace = [r.copy() for r in self.trace]
                trace[2][name] = value
                with self.assertRaises(audit.Denied):
                    result(trace)

    def test_exact_decimal_output_without_cancellation(self):
        for value in ("-0.01","12.2001","0.125","0.2","39","0","-21.4","0.123456789012345678901234567890"):
            with self.subTest(value=value):
                self.assertEqual(Decimal(audit.output(audit.number(value))),Decimal(value))

    def test_cli_shape_and_exact_receipt_sha(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d)/"trace.tsv"
            b = payload(self.trace)
            f.write_bytes(b)
            digest = hashlib.sha256(b).hexdigest()
            argv = [sys.executable,"-B",audit.__file__,str(f),"--phase",audit.PHASE,
                    "--sha256",digest,"--first","20","--last","28","--dt","0.00125",
                    "--min-lead","5","--min-vx",".1","--min-crank-rate","1","--consecutive","3",
                    "--max-gap","96","--control-steps","4"]
            p = subprocess.run(argv,check=True,capture_output=True)
            data = json.loads(p.stdout)
            self.assertEqual(data["trace_sha256"],digest)
            self.assertEqual(data["crossing"]["interval_id"],25)
            f.write_bytes(b+b"\n")
            p=subprocess.run(argv,capture_output=True)
            self.assertEqual((p.returncode,p.stdout),(2,b""))
            self.assertIn(b"trace-digest-mismatch",p.stderr)


if __name__ == "__main__":
    unittest.main()
