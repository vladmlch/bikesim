#!/usr/bin/env python3
"""Test the phase and pose catalog join with invented rows."""
from fractions import Fraction
import unittest

import moving_lead as l
import moving_pose_readback as p
from test_moving_lead import rows_for, payload


def tables():
    joints = [*p.JOINTS, *(f"extra{i}" for i in range(26-len(p.JOINTS)))]
    meta=[f"{k}\t{i}\t{i}" for i,k in enumerate(joints)]
    trail=rows_for(["5","7","-5"],0)
    ps=[]
    for i,a in enumerate(trail):
        q=["0"]*26
        v=["0"]*26
        v[joints.index("root_x")] = a["root_vx"]
        q[joints.index("crank_spin")] = a["crank_phase_rad"]
        v[joints.index("crank_spin")] = a["crank_rate_rad_s"]
        q[joints.index("rider_root_pitch")] = f"0.0{i}"
        ps.append([str(i),a["start_s"],a["end_s"],*q,*v, "1" if i==0 else "0",
                   "" if i==0 else "1", "" if i==0 else "foot_rear.normal"])
    return meta,trail,ps


def trial(meta,trail,ps):
    joints=p.joint_catalog(("name\tqpos_adr\tqvel_adr\n"+"\n".join(meta)+"\n").encode())
    accepted=l.load_rows(payload(trail),0,2,Fraction(1,800))
    raw=("\t".join(p.POSE_KEYS)+"\n"+"\n".join("\t".join(r) for r in ps)+"\n").encode()
    return p.posture(raw,accepted,joints,0,2)


class TestPose(unittest.TestCase):
    def test_retained_invalid_row_and_model_relative_state(self):
        r=trial(*tables())
        self.assertEqual(r["model_invalid_rows"],2)
        self.assertEqual(r["first_violation"]["interval"],1)
        self.assertEqual(r["selected"][2]["pelvis_relative_pitch_coordinates"]["q"],Fraction(2,100))

    def test_no_missing_or_duplicate_axis_mapping(self):
        m,a,q=tables()
        m[-1]="extra99\t0\t25"
        with self.assertRaisesRegex(l.Denied,"joint-address-coverage"):
            trial(m,a,q)

    def test_endpoint_clock_substitution_fails(self):
        m,a,q=tables()
        q[1][1]=q[1][2]
        with self.assertRaisesRegex(l.Denied,"pose-clock-or-phase"):
            trial(m,a,q)

    def test_posture_velocity_must_match_declared_incoming_source(self):
        m,a,q=tables()
        q[1][3+26]="0"
        with self.assertRaisesRegex(l.Denied,"pose-incoming-witness"):
            trial(m,a,q)

    def test_first_native_violation_is_sticky(self):
        m,a,q=tables()
        q[2][-2]="2"
        with self.assertRaisesRegex(l.Denied,"first-violation-drift"):
            trial(m,a,q)


if __name__=="__main__":
    unittest.main()
