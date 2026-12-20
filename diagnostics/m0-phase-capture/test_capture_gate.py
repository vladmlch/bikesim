#!/usr/bin/env python3
"""Synthetic byte fixtures; no model, writer, or simulator is launched."""
import copy
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import capture_gate as gate


def bits(x):
    return struct.pack(">d", x).hex()


def sha(b):
    return hashlib.sha256(b).hexdigest()


def jb(x):
    return (json.dumps(x, separators=(",", ":"), sort_keys=True) + "\n").encode()


def setup(due=24, target=27):
    n = bits(1.0)
    z = bits(0.0)
    t = lambda i: bits(i/200)
    ru = "8367b9b7-698e-4dc5-86aa-ec1792b81cb9"
    lanes = [{"name": "rider_interfaces", "f64": [n, z]},
             {"name": "rider_joint_envelope", "f64": [z, z]}]
    binary = {k: ("fixture only, not a model: " + k).encode()
              for k in gate.ASSETS if not k.endswith(".json")}
    manifest = dict(run_id=ru, sealed=True, database="run.duckdb", schema_version=1,
                    report_status="complete", report_error=None, row_counts={"physics": target+1},
                    file_sha256={"run.duckdb": "3"*64, "summary.md": "4"*64})
    binary["recording-manifest.json"] = jb(manifest)
    binary["resolved-config.json"] = jb(dict(fixture=True))
    binary["control-tape.json"] = jb(dict(fixture=True))
    binary["native-identity.json"] = jb(dict(source_revision="25ec20483aa885640cfd6edacaf7359a3cdcd805",
        effective_tree_oid="9"*40, source_build_sha256="b"*64, executable_sha256="e"*64, mujoco_sha256="a"*64,
        provider_manifest_sha256="d"*64, observer_sha256="c"*64, platform="synthetic", fpcr="0"*16))
    def snap(i):
        return dict(qfrc_applied=[n,z], xfrc_applied=[z]*6, ctrl=[z], act=[], time=t(i),
                    qpos=[n,z], qvel=[z,n], warmstart=[z,z],
                    integration=[t(i), n,z, z,n, z,z, z, n,z, *([z]*6), n])
    entry = snap(target)
    refresh = {k: entry[k] for k in gate.ACC_KEYS}
    packet = dict(run_uuid=ru, episode=0, generation=2, backend="m0", phases=list(gate.PHASES),
        model_dimensions=dict(nq=2,nv=2,nu=1,na=0,nbody=1,neq=1,nhistory=0,nmocap=0,nuserdata=0,integration_width=17), rear_connect_id=0,
        m0_after_refresh=dict(interval=due, model_sha256=sha(binary["model-at-m0.mjb"]),
            prepared_sha256=sha(binary["prepared-at-m0.bin"]), advance=True, initializing=False, input=snap(due),
            command=dict(mean_crank_torque_nm=z,enabled=True,torso_lean_rad=z,pelvis_pitch_rad=z,
                pelvis_offset_m=None,use_saddle=True,crank_target_phase_rad=None,crank_target_rate_rad_s=z,
                crank_reposition=False,step_dt=bits(.02),support_available=[True]*4,pedal_recovery=True,weld_crank_torque_nm=z),
            force_lanes=lanes, native_probes=[dict(ordinal=0, phase="existing_m0_detached", time=t(due), ctrl=[n], qacc=[z,n])]),
        command_write_chain=[dict(interval=i, mode="recomputed" if i==due else "held", time=t(i),
            held_plan=[dict(name="knee",torque=n)],ctrl_after_write=[bits(1.0/(1+i-due))]) for i in range(due,target+1)],
        before_engine_step=dict(interval=target, model_sha256=sha(binary["model-at-step.mjb"]),
            prepared_sha256=sha(binary["prepared-at-step.bin"]), input=entry, force_lanes=lanes,
            posvel_fresh=True, acc_refresh_inputs=refresh, engine_path="fresh_skip"),
        solved_before_endpoint=dict(interval=target, start=t(target), end=t(target+1), model_sha256=sha(binary["model-at-step.mjb"]),
            engine_path="fresh_skip", qacc=[z,n], qfrc_actuator=[z,z], qfrc_constraint=[z,n], actuator_force=[z],
            efc_rows=[dict(ordinal=i,type=0,id=0,efc_force=n) for i in range(3)]),
        accounted_recorded=dict(interval=target, start=t(target), end=t(target+1),
            database_sha256=manifest["file_sha256"]["run.duckdb"], feedback_manifest_sha256=sha(binary["recording-manifest.json"]),
            normal_archive_row=True, acked=True, model_valid=True, rear_press=bits(-8.), rear_local=None,
            named_force_lanes=lanes))
    authority = dict(schema="bikesim-m0-phase-packet/v1",capture_kind="synthetic-fixture",run_uuid=ru,
                     episode=0,generation=2,control_steps=4,due=due,target=target,dt=bits(.005))
    return binary, packet, authority


def stage(d, mutate=None, due=24, target=27):
    data, packet, a = setup(due, target)
    if mutate:
        mutate(data, packet, a)
    data["capture.json"] = jb(packet)
    a["assets"] = {name: sha(b) for name,b in data.items()}
    for k,b in {**data,"authority.json":jb(a)}.items():
        with (d/k).open("xb") as f:
            f.write(b)
        (d/k).chmod(0o600)
    return sha(jb(a))


class GateTest(unittest.TestCase):
    def assert_rejection(self, code, mutate):
        with tempfile.TemporaryDirectory() as name:
            d = Path(name)
            digest = stage(d, mutate)
            with self.assertRaisesRegex(gate.Denied, code):
                gate.verify(d,digest,True)

    def test_cli_fixture_default_denied_explicit_fixture_only(self):
        with tempfile.TemporaryDirectory() as name:
            d = Path(name)
            digest = stage(d)
            arg = [sys.executable,"-B",gate.__file__,name,"--authority-sha256",digest]
            rejected = subprocess.run(arg, capture_output=True)
            self.assertEqual((rejected.returncode,rejected.stdout),(2,b""))
            accepted = subprocess.run([*arg,"--accept-fixture"], check=True, capture_output=True)
            result=json.loads(accepted.stdout)
            self.assertEqual((result["status"],result["command_mode"]),("fixture_contract_only","held"))
            self.assertFalse(result["native_engine_replayed"])

    def test_due_equal_target_path_is_valid(self):
        with tempfile.TemporaryDirectory() as name:
            d=Path(name); digest=stage(d,target=24)
            self.assertEqual(gate.verify(d,digest,True)["command_mode"],"recomputed")

    def test_real_held_reclip_may_change_delivered_ctrl(self):
        with tempfile.TemporaryDirectory() as name:
            d=Path(name); digest=stage(d)
            self.assertEqual(gate.verify(d,digest,True)["status"],"fixture_contract_only")

    def test_cross_model_attachment_rejected(self):
        self.assert_rejection("phase-model", lambda _,p,a: p["before_engine_step"].update(model_sha256="a"*64))

    def test_source_on_target_held_tick_rejected(self):
        self.assert_rejection("m0-not-at-source", lambda _,p,a: p["m0_after_refresh"].update(interval=a["target"]))

    def test_dropped_held_step_rejected(self):
        self.assert_rejection("missing-command-chain",lambda _,p,a:p["command_write_chain"].pop(1))

    def test_explicit_held_plan_change_rejected(self):
        self.assert_rejection("held-plan-divergence",
                              lambda _,p,a:p["command_write_chain"][2]["held_plan"][0].update(torque=bits(-1.0)))

    def test_probe_does_not_count_as_advancing_m0(self):
        self.assert_rejection("m0-is-probe",lambda _,p,a:p["m0_after_refresh"].update(advance=False))

    def test_warmstart_is_required_and_finite(self):
        self.assert_rejection("state-input-shape",lambda _,p,a:p["before_engine_step"]["input"].pop("warmstart"))
        self.assert_rejection("finite-binary64",lambda _,p,a:p["before_engine_step"]["input"].update(warmstart=["7ff8000000000000", bits(0.)]))

    def test_full_integration_vector_and_actual_command_dt_required(self):
        self.assert_rejection("vector-width",lambda _,p,a:p["before_engine_step"]["input"].update(integration=[bits(0.)]))
        self.assert_rejection("m0-command-clock",lambda _,p,a:p["m0_after_refresh"]["command"].update(step_dt=bits(.005)))

    def test_normal_full_step_and_changed_force_resolve_are_admitted(self):
        for result in ("full_step", "skip_resolve"):
            with self.subTest(path=result), tempfile.TemporaryDirectory() as name:
                def make(data,p,a):
                    pre = p["before_engine_step"]
                    if result=="full_step":
                        pre.update(posvel_fresh=False,acc_refresh_inputs=None)
                    else:
                        pre["acc_refresh_inputs"]["qfrc_applied"]=[bits(2.),bits(0.)]
                    pre["engine_path"]=result
                    p["solved_before_endpoint"]["engine_path"]=result
                d=Path(name); digest=stage(d,make)
                self.assertEqual(gate.verify(d,digest,True)["status"],"fixture_contract_only")

    def test_signed_zero_uses_real_input_bits(self):
        pre = lambda p: p["before_engine_step"]["input"]
        self.assert_rejection("integration-projection-mismatch",lambda _,p,a:pre(p).update(ctrl=[bits(-0.)]))
        def both(_,p,a):
            pre(p)["ctrl"] = [bits(-0.)]
            pre(p)["integration"][7] = bits(-0.)
        self.assert_rejection("step-path-mismatch",both)

    def test_inactive_connect_cannot_be_a_closed_foot_witness(self):
        self.assert_rejection("rear-connect-inactive",lambda _,p,a:p["before_engine_step"]["input"]["integration"].__setitem__(16,bits(0.)))

    def test_foot_constraint_identity_and_ack_rejected(self):
        self.assert_rejection("rear-connect-row-proof",lambda _,p,a:p["solved_before_endpoint"]["efc_rows"][2].update(type=1))
        self.assert_rejection("missing-accepted-ack",lambda _,p,a:p["accounted_recorded"].update(acked=False))

    def test_physically_invalid_but_recorded_and_acked_row_is_admitted(self):
        def changed(_,p,a):
            p["accounted_recorded"]["model_valid"] = False
        with tempfile.TemporaryDirectory() as name:
            d=Path(name); digest=stage(d,changed)
            result=gate.verify(d,digest,True)
            self.assertEqual(result["status"],"fixture_contract_only")
            self.assertIs(result["reported_model_valid"],False)
            self.assertEqual(result["force_qualification"],"named_lane_shapes_only")
        self.assert_rejection("official-row-model-status-missing",
                              lambda _,p,a:p["accounted_recorded"].update(model_valid=0))

    def test_absence_from_complete_archive_is_not_model_invalidity(self):
        def by(status):
            def change(data,p,a):
                m=json.loads(data["recording-manifest.json"])
                m.update(**status)
                data["recording-manifest.json"]=jb(m)
                p["accounted_recorded"]["feedback_manifest_sha256"]=sha(data["recording-manifest.json"])
            return change
        self.assert_rejection("summary-not-complete",by(dict(report_status="failed",report_error="fixture")))
        self.assert_rejection("recording-extent",by(dict(row_counts={"physics": 4})))

    def test_weld_input_can_explicitly_be_null_without_becoming_zero(self):
        def nullable(_,p,a):
            p["m0_after_refresh"]["command"]["weld_crank_torque_nm"] = None
        with tempfile.TemporaryDirectory() as name:
            d=Path(name); digest=stage(d,nullable)
            self.assertEqual(gate.verify(d,digest,True)["status"],"fixture_contract_only")
        self.assert_rejection("m0-command-shape",
                              lambda _,p,a:p["m0_after_refresh"]["command"].pop("weld_crank_torque_nm"))

    def test_endpoint_and_manifest_cannot_be_substituted(self):
        self.assert_rejection("publication-phase-link",lambda _,p,a:p["accounted_recorded"].update(end=bits(.5)))
        self.assert_rejection("publication-phase-link",lambda _,p,a:p["accounted_recorded"].update(database_sha256="a"*64))
        self.assert_rejection("capture-identity-mismatch",lambda _,p,a:p.update(generation=1))

    def test_unpinned_file_edit_rejected(self):
        with tempfile.TemporaryDirectory() as name:
            d=Path(name); digest=stage(d)
            (d/"model-at-step.mjb").write_bytes(b"other bytes")
            with self.assertRaisesRegex(gate.Denied,"leaf-digest-mismatch"):
                gate.verify(d,digest,True)


if __name__ == "__main__":
    unittest.main()
