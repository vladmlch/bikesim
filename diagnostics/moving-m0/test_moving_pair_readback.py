#!/usr/bin/env python3
"""Probe join tests: sample data only."""
from fractions import Fraction
import unittest

import moving_lead as lead
import moving_pair_readback as pair
from test_moving_lead import rows_for, payload


def fixtures():
    src = rows_for(["5", "6", "5", ".01", "0", "-.01", "-5", "-6", "-5"])
    rows = lead.load_rows(payload(src),20,28,Fraction(1,800))
    event = lead.event(rows,5,Fraction(1,10),1,3,96,control_steps=4)
    due = src[4]
    a = dict(phase=pair.PHASE,branch="enabled",due_interval="24",cross_interval="25",
             time_s=due["start_s"],root_vx=due["root_vx"],crank_rate_rad_s=due["crank_rate_rad_s"],
             state_sha256="b"*64, drive_request_nm="13", nonzero_rider_ctrl="6",
             front_frame_n="21",rear_frame_n="30",front_local_n="25",rear_local_n="29")
    n = dict(a,branch="disabled",nonzero_rider_ctrl="0",front_frame_n="40",front_local_n="38")
    return rows,event,a,n


def raw(a,n):
    return ("\t".join(pair.FIELDS)+"\n"+"\n".join("\t".join(r[k] for k in pair.FIELDS) for r in (a,n))+"\n").encode()


class TestPair(unittest.TestCase):
    def run_pair(self, args):
        rows,event,a,n=args
        return pair.read_pair(raw(a,n),rows,event,4,Fraction(1,10),Fraction(1))

    def test_exact_delta_only_within_pair(self):
        r=self.run_pair(fixtures())
        self.assertEqual((r["accepted_lead_change_n"],r["due_active_minus_neutral_lead_n"]),(-10,-19))
        self.assertTrue(r["same_direction"])
        self.assertEqual(r["active"]["front_local_n"],25)

    def test_no_claim_when_pair_effect_points_other_way(self):
        data=fixtures()
        data[3]["front_frame_n"]="12"
        self.assertFalse(self.run_pair(data)["same_direction"])

    def test_differing_source_state_digest_rejected(self):
        data=fixtures()
        data[3]["state_sha256"]="a"*64
        with self.assertRaisesRegex(lead.Denied,"probe-common-input"):
            self.run_pair(data)

    def test_end_time_is_not_precompute_input_clock(self):
        data=fixtures()
        for row in data[2:]:
            row["time_s"]="0.03125"
        with self.assertRaisesRegex(lead.Denied,"probe-input-accepted-join"):
            self.run_pair(data)

    def test_held_step_cannot_pass_as_due(self):
        data=fixtures()
        for row in data[2:]:
            row["due_interval"]="25"
        with self.assertRaisesRegex(lead.Denied,"probe-source-tick"):
            self.run_pair(data)

    def test_toggling_label_without_actuator_delivery_fails(self):
        data=fixtures()
        data[3]["nonzero_rider_ctrl"]="7"
        with self.assertRaisesRegex(lead.Denied,"missing-actuation-contrast"):
            self.run_pair(data)


if __name__ == "__main__":
    unittest.main()
