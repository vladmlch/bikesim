#!/usr/bin/env python3
"""Read only the model-bound posture projection of an identical accepted prefix."""
import argparse
import csv
from fractions import Fraction
import io
import json
from pathlib import Path
import re
import sys

import moving_lead as lead

NQ = 26
POSE_KEYS = ["interval_id", "start_s", "end_s"] + [
    f"{family}_{i}" for family in ("qpos", "qvel") for i in range(NQ)
] + ["model_valid", "first_violation_interval", "first_violation_reasons"]
JOINTS = ("root_x", "root_z", "root_pitch", "rider_root_x", "rider_root_z",
          "rider_root_pitch", "rider_torso_hinge", "rider_hip_front", "rider_knee_front",
          "rider_hip_rear", "rider_knee_rear", "crank_spin")


def rows(raw, keys):
    lead.need(raw.endswith(b"\n"), "table-framing")
    r = csv.reader(io.StringIO(raw.decode("utf-8"), newline=""), delimiter="\t", strict=True)
    lead.need(next(r,[]) == keys, "table-header")
    for x in r:
        lead.need(len(x) == len(keys), "table-row-width")
        yield dict(zip(keys,x))


def joint_catalog(raw):
    table = {}
    for item in rows(raw,["name","qpos_adr","qvel_adr"]):
        name = item["name"]
        lead.need(len(table) < NQ and re.fullmatch(r"[a-z][a-z0-9_]{0,80}",name) and name not in table,
                  "joint-name")
        table[name] = (
            lead.index(item["qpos_adr"]), lead.index(item["qvel_adr"])
        )
    for kind in (0,1):
        lead.need({a[kind] for a in table.values()} == set(range(NQ)), "joint-address-coverage")
    lead.need(all(x in table for x in JOINTS), "selected-joint-missing")
    return table


def posture(raw, accepted, catalog, first, last):
    lead.need(0 <= first <= last < len(accepted), "pose-selection")
    count, violation, invalid = 0, None, 0
    selected = []
    for r in rows(raw,POSE_KEYS):
        lead.need(count < len(accepted), "pose-extent")
        a = accepted[count]
        i = lead.index(r["interval_id"])
        lead.need(i == a["interval_id"] and lead.number(r["start_s"]) == a["start_s"] and
                  lead.number(r["end_s"]) == a["end_s"], "pose-clock-or-phase")
        state = [[lead.number(r[f"{k}_{n}"]) for n in range(NQ)] for k in ("qpos","qvel")]
        j = {k: (state[0][q],state[1][v]) for k,(q,v) in catalog.items() if k in JOINTS}
        lead.need(j["root_x"][1] == a["root_vx"] and j["crank_spin"][0] == a["crank_phase_rad"] and
                  j["crank_spin"][1] == a["crank_rate_rad_s"], "pose-incoming-witness")
        flag = r["model_valid"]
        lead.need(flag in ("0","1"),"model-valid-shape")
        if flag == "0":
            invalid += 1
            ix = lead.index(r["first_violation_interval"])
            why = r["first_violation_reasons"].split(";")
            lead.need(why and all(re.fullmatch(r"[A-Za-z0-9_:.()-]{1,120}",x) for x in why),
                      "first-violation-reasons")
            if violation is None:
                lead.need(ix == i, "first-violation-mismatch")
                violation = (ix,why)
            else:
                lead.need(violation == (ix,why), "first-violation-drift")
        else:
            lead.need(violation is None and r["first_violation_interval"] == r["first_violation_reasons"] == "",
                      "model-validity-drift")
        if first <= i <= last:
            def relative(rider, bike):
                return dict(q=j[rider][0]-j[bike][0], v=j[rider][1]-j[bike][1])
            selected.append(dict(interval=i,time_s=a["start_s"],model_valid=(flag=="1"),
                root_world_relative_x_coordinates=relative("rider_root_x","root_x"),
                root_world_relative_z_coordinates=relative("rider_root_z","root_z"),
                pelvis_relative_pitch_coordinates=relative("rider_root_pitch","root_pitch"),
                joint_coordinates={k:dict(q=j[k][0],v=j[k][1]) for k in JOINTS if k.endswith((
                    "torso_hinge","hip_front","knee_front","hip_rear","knee_rear"))},
                frame_lead_n=a["frame_lead_n"], saddle_frame_n=a["saddle_frame_n"],
                grip_left_pull_n=a["grip_left_pull_n"], grip_right_pull_n=a["grip_right_pull_n"]))
        count += 1
    lead.need(count == len(accepted) and len(selected)==last-first+1, "pose-extent")
    return dict(rows=count, model_invalid_rows=invalid, first_violation=(
        None if violation is None else dict(interval=violation[0], reasons=violation[1])
    ), selected=selected, status="POSE_BOUND_TO_IDENTICAL_ACCEPTED_TSV")


def load(path, digest):
    with path.open("rb") as f:
        b = f.read(lead.MAX_BYTES+1)
    lead.need(len(b) <= lead.MAX_BYTES, "oversize-file")
    lead.sha256(b,digest)
    return b


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("accepted-original","accepted-rebuilt","pose","catalog"):
        p.add_argument("--"+key, required=True, type=Path)
    for key in ("accepted-sha256","pose-sha256","catalog-sha256","due-sha256","expected-due-sha256"):
        p.add_argument("--"+key,required=True)
    for key in ("last","first-selected","last-selected","native-rc"):
        p.add_argument("--"+key,required=True,type=int)
    a=p.parse_args()
    try:
        lead.need(a.native_rc==0,"native-process-nonzero")
        lead.need(re.fullmatch("[0-9a-f]{64}",a.due_sha256) and a.due_sha256==a.expected_due_sha256,"due-state-differs")
        old=load(a.accepted_original,a.accepted_sha256)
        new=load(a.accepted_rebuilt,a.accepted_sha256)
        lead.need(old==new,"accepted-bytes-differ")
        cat=joint_catalog(load(a.catalog,a.catalog_sha256))
        accepted=lead.load_rows(new,0,a.last,Fraction(1,800))
        result=posture(load(a.pose,a.pose_sha256),accepted,cat,a.first_selected,a.last_selected)
        result.update(due_sha256=a.due_sha256,accepted_sha256=a.accepted_sha256,
                      pose_sha256=a.pose_sha256,catalog_sha256=a.catalog_sha256)
        result["selected"]=[lead.output(row) for row in result["selected"]]
        print(json.dumps(result,sort_keys=True))
    except lead.Denied as e:
        print("pose trace rejected: "+str(e),file=sys.stderr)
        return 2
    except (OSError,ValueError,TypeError,UnicodeError,csv.Error):
        print("pose trace rejected: unreadable-or-malformed",file=sys.stderr)
        return 2
    return 0


if __name__=="__main__":
    sys.exit(main())
