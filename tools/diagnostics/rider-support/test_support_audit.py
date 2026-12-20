#!/usr/bin/env python3
"""Synthetic evidence only. No MuJoCo, production database or native writer."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import support_audit as audit


def row(i=32):
    return dict(episode_id=0, interval_id=i, start_s=i / 200,
                end_s=(i + 1) / 200, dt_s=0.005, frame_present=True,
                frame_n=-6.0, local_present=True, local_kind="foot",
                local_n=12.0, tags_present=True, tags=[],
                mode_json='"spindle"', strict_json='true',
                weld_min_json='-1050', weld_max_json='null', pedal_min_json='20')


def envelope(rows):
    return dict(rows=rows, limit=len(rows), truncated=False, has_more=False,
                columns=list(audit.COLUMNS))


class AuditTest(unittest.TestCase):
    def run_rows(self, rows):
        return audit.analyze(envelope(rows), 0, 32, 33, 0.005)

    def test_exact_threshold_pass_and_axes_distinct(self):
        rows = [row(), row(33)]
        result = self.run_rows(rows)
        self.assertEqual(result["rear_pedal_minus6"]["status"], "PASS")
        self.assertEqual(result["frame_press"]["min_n"], -6.0)
        self.assertEqual(result["local_attachment_normal"]["min_n"], 12.0)
        self.assertEqual(result["strict_recording"]["normal_budget"]["min_n"], -1050.0)

    def test_one_ulp_below_boundary_fails_even_within_attachment_budget(self):
        rows = [row(), row(33)]
        rows[1]["frame_n"] = math.nextafter(-6.0, -math.inf)
        result = self.run_rows(rows)
        self.assertEqual(result["rear_pedal_minus6"]["status"], "FAIL")
        self.assertEqual(result["rear_pedal_minus6"]["first_below_interval"], 33)
        self.assertEqual(result["frame_press"]["min_interval"], 33)
        self.assertEqual(result["frame_press"]["selected_rows"][1]["start_s"], 0.165)
        self.assertEqual(result["local_attachment_normal"]["selected_rows"][1]["end_s"], 0.17)
        self.assertEqual(result["strict_recording"]["foot_tagged_rows"], 0)

    def test_missing_local_does_not_replace_with_frame_or_zero(self):
        rows = [row(), row(33)]
        rows[1].update(local_present=False, local_kind=None, local_n=None,
                       tags=['foot_rear:unobservable_attachment_wrench'])
        result = self.run_rows(rows)
        self.assertEqual(result["local_attachment_normal"]["status"], "MISSING")
        self.assertIsNone(result["local_attachment_normal"]["min_n"])
        self.assertEqual(result["strict_recording"]["foot_tagged_rows"], 1)
        self.assertEqual(result["rear_pedal_minus6"]["status"], "PASS")

    def test_missing_frame_does_not_pass_acceptance(self):
        rows = [row(), row(33)]
        rows[1].update(frame_present=False, frame_n=None)
        result = self.run_rows(rows)
        self.assertEqual(result["rear_pedal_minus6"]["status"], "UNDETERMINED")
        self.assertIsNone(result["frame_press"]["min_n"])

    def test_duplicate_and_missing_physical_id_rejected(self):
        for rows in ([row(), row()], [row()], [row(), row(34)]):
            with self.subTest(rows=len(rows)), self.assertRaises(audit.Invalid):
                self.run_rows(rows)

    def test_discontinuous_and_wrong_dt_rejected(self):
        for key in ("start_s", "end_s", "dt_s"):
            rows = [row(), row(33)]
            rows[1][key] += 0.005
            with self.subTest(key=key), self.assertRaises(audit.Invalid):
                self.run_rows(rows)

    def test_nonfinite_and_non_boolean_presence_rejected(self):
        for key, value in [("frame_n", math.inf), ("local_n", math.nan),
                           ("frame_present", 1), ("local_kind", "grip"),
                           ("tags_present", 0), ("frame_present", False)]:
            rows = [row(), row(33)]
            rows[1][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(audit.Invalid):
                self.run_rows(rows)

    def test_absence_propagates_independently_for_mode_flags_and_budget(self):
        rows = [row(), row(33)]
        for r in rows:
            r.update(weld_min_json=None, weld_max_json=None,
                     strict_json=None, tags_present=False, tags=None)
        result = self.run_rows(rows)
        self.assertIsNone(result["strict_recording"]["normal_budget"])
        self.assertIsNone(result["strict_recording"]["stop_on_model_violation"])
        self.assertIsNone(result["strict_recording"]["foot_tagged_rows"])

    def test_null_weld_min_uses_recorded_pedal_min_and_signed_max(self):
        rows = [row(), row(33)]
        for r in rows:
            r.update(weld_min_json='null', weld_max_json='99', pedal_min_json='20')
        result = self.run_rows(rows)
        self.assertEqual(result["strict_recording"]["normal_budget"],
                         dict(min_n=20., max_n=99., min_source="pedal_min_normal_n"))

    def test_limit_flags_and_configuration_drift_rejected(self):
        rows = [row(), row(33)]
        for flag in ("has_more", "truncated"):
            value = envelope(rows)
            value[flag] = True
            with self.subTest(flag=flag), self.assertRaises(audit.Invalid):
                audit.analyze(value, 0, 32, 33, 0.005)
        rows[1]["mode_json"] = '"weld"'
        with self.assertRaises(audit.Invalid):
            self.run_rows(rows)

    def test_acceptance_failure_kept_if_other_rows_missing(self):
        rows = [row(), row(33)]
        rows[0]["frame_n"] = -7.0
        rows[1].update(frame_present=False, frame_n=None)
        result = self.run_rows(rows)
        self.assertEqual(result["rear_pedal_minus6"]["status"], "FAIL")
        self.assertIsNone(result["rear_pedal_minus6"]["first_below_interval"])
        self.assertEqual(result["rear_pedal_minus6"]["witness_interval"], 32)

    def test_foot_normal_absence_can_be_proved_only_from_sample(self):
        rows = [row(), row(33)]
        for r in rows:
            r.update(mode_json=None)
        result = self.run_rows(rows)
        self.assertEqual(result["local_attachment_normal"]["axis"], "as_recorded_mode_unproven")
        self.assertIsNone(result["strict_recording"]["normal_budget"])


class EntrypointTest(unittest.TestCase):
    def test_pins_and_wal_before_reader_dispatch(self):
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            reader = root / "synthetic-reader"
            expect = envelope([row(), row(33)])
            reader.write_text("#!" + sys.executable + "\n"
                              "import sys\n"
                              "assert len(sys.argv)==8 and sys.argv[1]=='sql'\n"
                              "assert sys.argv[3:5]==['--json','--limit']\n"
                              "assert sys.argv[5:7]==['2','--query']\n"
                              "assert \"'foot_rear'\" in sys.argv[7]\n"
                              "print(" + repr(json.dumps(expect)) + ")\n")
            reader.chmod(0o700)
            manifest = root / "manifest.json"
            manifest.write_text('{"synthetic_fixture_not_a_native_seal":true}\n')
            (root / "run.duckdb").write_bytes(b"synthetic; intercepted at executable boundary")
            pin = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
            cmd = [sys.executable, "-B", str(Path(audit.__file__).resolve()), str(root),
                   "--reader", str(reader), "--reader-sha256", pin(reader),
                   "--manifest-sha256", pin(manifest), "--episode", "0",
                   "--first", "32", "--last", "33", "--dt", "0.005"]
            ok = subprocess.run(cmd, check=True, capture_output=True)
            self.assertEqual(json.loads(ok.stdout)["rear_pedal_minus6"]["status"], "PASS")
            manifest.write_text("changed")
            bad = subprocess.run(cmd, capture_output=True)
            self.assertEqual((bad.returncode, bad.stdout), (2, b""))
            with self.subTest("wal"):
                cmd[cmd.index("--manifest-sha256")+1] = pin(manifest)
                (root / "run.duckdb.wal").touch()
                bad = subprocess.run(cmd, capture_output=True)
                self.assertEqual((bad.returncode, bad.stdout), (2, b""))
                self.assertIn(b"WAL", bad.stderr)


if __name__ == "__main__":
    unittest.main()
