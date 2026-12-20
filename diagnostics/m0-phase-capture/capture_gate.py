#!/usr/bin/env python3
"""Check an owner-local M0 phase capture packet, without executing any engine."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import struct
import sys
import uuid

ASSETS = {
    "capture.json": 8 << 20, "model-at-m0.mjb": 64 << 20, "model-at-step.mjb": 64 << 20,
    "prepared-at-m0.bin": 64 << 20, "prepared-at-step.bin": 64 << 20,
    "resolved-config.json": 2 << 20, "control-tape.json": 2 << 20,
    "recording-manifest.json": 2 << 20, "native-identity.json": 32 << 10,
}
ACC_KEYS = ("qfrc_applied", "xfrc_applied", "ctrl", "act", "time", "qpos", "qvel")
RIDER_LANES = ("rider_interfaces", "rider_joint_envelope")
PHASES = ("m0_after_refresh", "command_write_chain", "before_engine_step",
          "solved_before_endpoint", "accounted_recorded")
BASELINES = {
    "391bde032129948affbd0a55ed151dee2611a057",
    "25ec20483aa885640cfd6edacaf7359a3cdcd805",
}


class Denied(ValueError):
    """Report only a fixed failure code."""


def need(ok, code):
    if not ok:
        raise Denied(code)


def obj(value, fields, code):
    need(type(value) is dict and value.keys() == set(fields.split()), code)
    return value


def int_in(value, lo, hi, code):
    need(type(value) is int and lo <= value <= hi, code)
    return value


def pin(value):
    need(type(value) is str and re.fullmatch(r"[a-f0-9]{64}", value), "digest-shape")
    return value


def f64(bits):
    need(type(bits) is str and re.fullmatch(r"[a-f0-9]{16}", bits), "finite-binary64")
    value = struct.unpack(">d", bytes.fromhex(bits))[0]
    need(math.isfinite(value), "finite-binary64")
    return value


def vector(values, size):
    need(type(values) is list and len(values) == size, "vector-width")
    for value in values:
        f64(value)


def exact_bool(value, expected, code):
    need(value is expected, code)


def json_read(raw):
    def unique(items):
        d = dict(items)
        need(len(d) == len(items), "duplicate-key")
        return d
    def constant(_):
        raise Denied("invalid-json-constant")
    return json.loads(raw.decode("utf-8"), object_pairs_hook=unique, parse_constant=constant)


def read(path, limit, expected):
    def stamp(s):
        return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as stream:
        first = os.fstat(stream.fileno())
        need(stat.S_ISREG(first.st_mode) and first.st_uid == os.getuid()
             and stat.S_IMODE(first.st_mode) == 0o600 and first.st_nlink == 1
             and 0 < first.st_size <= limit, "unsafe-or-oversize-leaf")
        b = stream.read(first.st_size + 1)
        need(stamp(first) == stamp(os.fstat(stream.fileno())) == stamp(path.lstat())
             and len(b) == first.st_size, "leaf-changed")
        need(hashlib.sha256(b).hexdigest() == pin(expected), "leaf-digest-mismatch")
        return b


def snap(value, widths, layout, rear_id):
    obj(value, " ".join((*ACC_KEYS, "warmstart", "integration")), "state-input-shape")
    for key, width in widths.items():
        vector([value[key]] if key == "time" else value[key], width)
    need(f64(value["time"]) >= 0., "physical-clock")
    at = 0
    for key, width in layout:
        actual = value["integration"][at:at+width]
        at += width
        if key in (*ACC_KEYS, "warmstart"):
            expected = [value[key]] if key == "time" else value[key]
            need(actual == expected, "integration-projection-mismatch")
        if key == "eq_active":
            need(all(x in ("0000000000000000", "3ff0000000000000") for x in actual)
                 and actual[rear_id] == "3ff0000000000000", "rear-connect-inactive")


def command(value):
    obj(value, "mean_crank_torque_nm enabled torso_lean_rad pelvis_pitch_rad pelvis_offset_m"
               " use_saddle crank_target_phase_rad crank_target_rate_rad_s crank_reposition"
               " step_dt support_available pedal_recovery weld_crank_torque_nm", "m0-command-shape")
    for key in ("mean_crank_torque_nm", "torso_lean_rad", "pelvis_pitch_rad",
                "crank_target_rate_rad_s", "step_dt"):
        f64(value[key])
    if value["weld_crank_torque_nm"] is not None:
        f64(value["weld_crank_torque_nm"])
    for key in ("enabled", "use_saddle", "crank_reposition", "pedal_recovery"):
        need(type(value[key]) is bool, "m0-command-boolean")
    if value["crank_target_phase_rad"] is not None:
        f64(value["crank_target_phase_rad"])
    if value["pelvis_offset_m"] is not None:
        vector(value["pelvis_offset_m"], 2)
    supports = value["support_available"]
    need(type(supports) is list and len(supports) == 4 and
         all(type(x) is bool for x in supports) and f64(value["step_dt"]) > 0., "m0-command-scope")


def fold(value, nv):
    need(type(value) is list and 0 < len(value) <= 128, "force-lane-shape")
    names = []
    for lane in value:
        obj(lane, "name f64", "force-lane-shape")
        need(type(lane["name"]) is str and re.fullmatch(r"[a-z0-9_]{1,63}", lane["name"]), "force-lane-name")
        names.append(lane["name"])
        vector(lane["f64"], nv)
    need(len(names) == len(set(names)) and all(x in names for x in RIDER_LANES), "force-lane-coverage")


def times_between(start, end, steps, dt):
    a, b = f64(start), f64(end)
    scale = max(abs(a), abs(b), dt)
    tol = max(1e-14, 16 * max(1, steps) * math.ulp(scale))
    need(tol <= dt / 1024 and abs((b-a) - steps*dt) <= tol
         and (steps == 0 or a < b), "physical-clock")


def tags(items, dims, rear_id):
    need(type(items) is list and 0 < len(items) <= 8192, "constraint-extent")
    rear_rows = []
    for i, row in enumerate(items):
        obj(row, "ordinal type id efc_force", "constraint-row-shape")
        need(int_in(row["ordinal"], 0, 8191, "constraint-ordinal") == i, "constraint-ordinal")
        int_in(row["type"], 0, 127, "constraint-type")
        int_in(row["id"], 0, (1 << 31)-1, "constraint-id")
        f64(row["efc_force"])
        if row["type"] == 0 and row["id"] == rear_id:  # mjCNSTR_EQUALITY
            rear_rows.append(i)
    need(len(rear_rows) == 3 and rear_rows == list(range(rear_rows[0], rear_rows[0]+3))
         and rear_id < dims["neq"], "rear-connect-row-proof")


def verify(directory, expected_sha, allow_fixture=False):
    d = directory.absolute()
    st = d.lstat()
    need(d.resolve(strict=True) == d and stat.S_ISDIR(st.st_mode)
         and st.st_uid == os.getuid() and stat.S_IMODE(st.st_mode) == 0o700, "unsafe-directory")
    a = obj(json_read(read(d/"authority.json", 32 << 10, expected_sha)),
            "schema capture_kind run_uuid episode generation control_steps due target dt assets", "authority-shape")
    need(a["schema"] == "bikesim-m0-phase-packet/v1", "authority-schema")
    fixture = a["capture_kind"] == "synthetic-fixture"
    need((fixture and allow_fixture) or a["capture_kind"] == "new-native-observational-capture", "capture-admission")
    need(type(a["run_uuid"]) is str and str(uuid.UUID(a["run_uuid"])) == a["run_uuid"], "run-uuid")
    int_in(a["episode"], 0, 10**9, "episode")
    int_in(a["generation"], 0, 10**9, "generation")
    period = int_in(a["control_steps"], 1, 128, "control-period")
    due = int_in(a["due"], 0, 10**9, "due-interval")
    target = int_in(a["target"], due, due+period-1, "target-interval")
    need(due % period == 0, "source-is-not-due")
    dt = f64(a["dt"])
    need(0.00001 <= dt <= 1, "dt-domain")
    obj(a["assets"], " ".join(ASSETS), "asset-inventory")
    docs = {}
    for name, limit in ASSETS.items():
        body = read(d/name, limit, a["assets"][name])
        if name.endswith(".json"):
            docs[name] = json_read(body)
    ident = obj(docs["native-identity.json"],
                "source_revision effective_tree_oid source_build_sha256 executable_sha256 mujoco_sha256 provider_manifest_sha256 observer_sha256 platform fpcr", "native-identity")
    need(type(ident["source_revision"]) is str and ident["source_revision"] in BASELINES, "unqualified-baseline")
    need(type(ident["effective_tree_oid"]) is str and
         re.fullmatch(r"[a-f0-9]{40}", ident["effective_tree_oid"]), "effective-tree-shape")
    for k in ("source_build_sha256", "executable_sha256", "mujoco_sha256", "provider_manifest_sha256", "observer_sha256"):
        pin(ident[k])
    need(ident["platform"] == ("synthetic" if fixture else "darwin-arm64"), "platform-scope")
    need(type(ident["fpcr"]) is str and re.fullmatch("[a-f0-9]{16}", ident["fpcr"]), "fpcr-shape")
    m = obj(docs["recording-manifest.json"],
            "schema_version sealed run_id database file_sha256 row_counts report_status report_error", "recording-manifest-shape")
    need(m["run_id"] == a["run_uuid"] and m["sealed"] is True
         and type(m["schema_version"]) is int and m["schema_version"] == 1
         and m["database"] == "run.duckdb", "unsealed-recording")
    need(m["report_status"] == "complete" and m["report_error"] is None, "summary-not-complete")
    hashes = obj(m["file_sha256"], "run.duckdb summary.md", "recording-leaf-pins")
    for value in hashes.values():
        pin(value)
    counts = m["row_counts"]
    need(type(counts) is dict and all(type(i) is int and i >= 0 for i in counts.values())
         and counts.get("physics", 0) > target, "recording-extent")
    need(all(type(docs[name]) is dict for name in ("resolved-config.json", "control-tape.json")), "config-missing")
    packet = obj(docs["capture.json"],
                 "run_uuid episode generation model_dimensions rear_connect_id backend phases"
                 " m0_after_refresh command_write_chain before_engine_step solved_before_endpoint accounted_recorded", "capture-shape")
    for k in ("run_uuid", "episode", "generation"):
        need(type(packet[k]) is type(a[k]) and packet[k] == a[k], "capture-identity-mismatch")
    need(packet["phases"] == list(PHASES) and packet["backend"] == "m0", "phase-or-backend")
    dims = obj(packet["model_dimensions"], "nq nv nu na nbody neq nhistory nmocap nuserdata integration_width", "model-dimensions")
    for k, dim in dims.items():
        int_in(dim, 0 if k in ("na", "nhistory", "nmocap", "nuserdata") else 1,
               8192 if k in ("integration_width", "nhistory") else 512, "model-dimension")
    rear_id = int_in(packet["rear_connect_id"], 0, dims["neq"]-1, "rear-connect-id")
    nv, nu = dims["nv"], dims["nu"]
    widths = dict(qfrc_applied=nv, xfrc_applied=6*dims["nbody"], ctrl=nu, act=dims["na"], time=1,
                  qpos=dims["nq"], qvel=nv, warmstart=nv, integration=dims["integration_width"])
    # MuJoCo 3.12.0 mj_getState copies components in enum-bit order.
    # This runtime's engine wrapper rejects plugins (npluginstate is zero).
    layout = [("time", 1), ("qpos", dims["nq"]), ("qvel", nv), ("act", dims["na"]),
              ("history", dims["nhistory"]), ("warmstart", nv), ("ctrl", nu),
              ("qfrc_applied", nv), ("xfrc_applied", 6*dims["nbody"]), ("eq_active", dims["neq"]),
              ("mocap_pos", 3*dims["nmocap"]), ("mocap_quat", 4*dims["nmocap"]),
              ("userdata", dims["nuserdata"])]
    need(widths["integration"] == sum(n for _, n in layout), "integration-width-mismatch")

    def bind_model(part, model, preparation):
        need(part["model_sha256"] == a["assets"][model] and
             part["prepared_sha256"] == a["assets"][preparation], "phase-model-or-preparation-pin")

    before_m0 = obj(packet["m0_after_refresh"],
                    "interval model_sha256 prepared_sha256 advance initializing input command force_lanes native_probes", "m0-source-shape")
    bind_model(before_m0, "model-at-m0.mjb", "prepared-at-m0.bin")
    need(int_in(before_m0["interval"], 0, target, "m0-interval") == due, "m0-not-at-source")
    exact_bool(before_m0["advance"], True, "m0-is-probe")
    exact_bool(before_m0["initializing"], False, "m0-is-initialization")
    snap(before_m0["input"], widths, layout, rear_id)
    command(before_m0["command"])
    need(abs(f64(before_m0["command"]["step_dt"])-dt*period)<1e-12, "m0-command-clock")
    fold(before_m0["force_lanes"], nv)
    probe_list = before_m0["native_probes"]
    need(type(probe_list) is list and 1 <= len(probe_list) <= 256, "native-probe-evidence-missing")
    for i, probe in enumerate(probe_list):
        obj(probe, "ordinal phase time ctrl qacc", "native-probe-shape")
        need(int_in(probe["ordinal"], 0, 255, "native-probe-ordinal") == i and
             probe["phase"] == "existing_m0_detached" and
             probe["time"] == before_m0["input"]["time"], "native-probe-link")
        vector(probe["ctrl"], nu)
        vector(probe["qacc"], nv)
    chain = packet["command_write_chain"]
    need(type(chain) is list and len(chain) == target-due+1, "missing-command-chain")
    for i, row in enumerate(chain, due):
        obj(row, "interval mode time held_plan ctrl_after_write", "command-row-shape")
        need(int_in(row["interval"], 0, target, "command-interval") == i, "command-interval")
        need(row["mode"] == ("recomputed" if i == due else "held"), "command-phase")
        times_between(before_m0["input"]["time"], row["time"], i-due, dt)
        hp = row["held_plan"]
        need(type(hp) is list and 0 < len(hp) <= nu and len(hp) == len(chain[0]["held_plan"]),
             "held-plan-width")
        names = []
        for term in hp:
            obj(term, "name torque", "held-term-shape")
            need(type(term["name"]) is str and re.fullmatch("[a-z0-9_]{1,63}", term["name"]), "held-term-name")
            names.append(term["name"])
            f64(term["torque"])
        need(len(set(names)) == len(names) and hp == chain[0]["held_plan"], "held-plan-divergence")
        vector(row["ctrl_after_write"], nu)

    pre = obj(packet["before_engine_step"],
              "interval model_sha256 prepared_sha256 input force_lanes posvel_fresh"
              " acc_refresh_inputs engine_path", "step-entry-shape")
    bind_model(pre, "model-at-step.mjb", "prepared-at-step.bin")
    need(int_in(pre["interval"], 0, target, "pre-step-interval") == target, "pre-step-interval")
    snap(pre["input"], widths, layout, rear_id)
    fold(pre["force_lanes"], nv)
    need(pre["input"]["time"] == chain[-1]["time"], "pre-step-clock")
    if target == due:
        need(all(pre["input"][k] == before_m0["input"][k] for k in ("qpos", "qvel", "time")),
             "same-tick-input-moved")
    need(type(pre["posvel_fresh"]) is bool, "posvel-freshness")
    if not pre["posvel_fresh"]:
        need(pre["acc_refresh_inputs"] is None and pre["engine_path"] == "full_step", "step-path-mismatch")
    else:
        refresh = obj(pre["acc_refresh_inputs"], " ".join(ACC_KEYS), "acc-refresh-inputs")
        for key in ACC_KEYS:
            vector([refresh[key]] if key == "time" else refresh[key], widths[key])
        expected = "fresh_skip" if all(refresh[k] == pre["input"][k] for k in ACC_KEYS) else "skip_resolve"
        need(pre["engine_path"] == expected, "step-path-mismatch")

    solved = obj(packet["solved_before_endpoint"],
                 "interval start end model_sha256 engine_path qacc qfrc_actuator qfrc_constraint"
                 " actuator_force efc_rows", "solved-shape")
    need(int_in(solved["interval"], 0, target, "solved-interval") == target
         and solved["start"] == pre["input"]["time"] and solved["model_sha256"] == pre["model_sha256"]
         and solved["engine_path"] == pre["engine_path"], "solved-phase-link")
    times_between(solved["start"], solved["end"], 1, dt)
    for k in ("qacc", "qfrc_actuator", "qfrc_constraint", "actuator_force"):
        vector(solved[k], nu if k == "actuator_force" else nv)
    tags(solved["efc_rows"], dims, rear_id)

    done = obj(packet["accounted_recorded"],
               "interval start end database_sha256 feedback_manifest_sha256 normal_archive_row"
               " acked model_valid rear_press rear_local named_force_lanes", "publication-shape")
    need(int_in(done["interval"], 0, target, "accounted-interval") == target
         and done["start"] == solved["start"] and done["end"] == solved["end"]
         and done["database_sha256"] == hashes["run.duckdb"]
         and done["feedback_manifest_sha256"] == a["assets"]["recording-manifest.json"],
         "publication-phase-link")
    exact_bool(done["normal_archive_row"], True, "missing-official-archive-row")
    exact_bool(done["acked"], True, "missing-accepted-ack")
    need(type(done["model_valid"]) is bool, "official-row-model-status-missing")
    f64(done["rear_press"])
    if done["rear_local"] is not None:
        f64(done["rear_local"])
    fold(done["named_force_lanes"], nv)
    need(st.st_dev == d.lstat().st_dev and st.st_ino == d.lstat().st_ino, "directory-changed")
    return dict(status="fixture_contract_only" if fixture else "owner_packet_bound_only",
                authority_sha256=expected_sha, phase_count=len(PHASES),
                source_interval=due, target_interval=target,
                command_mode=chain[-1]["mode"], reported_model_valid=done["model_valid"],
                force_qualification="named_lane_shapes_only", native_engine_replayed=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--authority-sha256", required=True, help="independent owner/operator seal")
    parser.add_argument("--accept-fixture", action="store_true", help="admit synthetic test packets only as fixtures")
    args = parser.parse_args()
    try:
        print(json.dumps(verify(args.directory, args.authority_sha256, args.accept_fixture), sort_keys=True))
    except Denied as exc:
        print("phase packet rejected: " + str(exc), file=sys.stderr)
        return 2
    except (OSError, ValueError, UnicodeError, OverflowError, TypeError, RecursionError):
        print("phase packet rejected: unreadable-or-malformed", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
