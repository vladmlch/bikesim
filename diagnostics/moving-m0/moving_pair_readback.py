#!/usr/bin/env python3
"""Check the readback join between one accepted trace and a detached M0 pair."""
import argparse
import csv
from fractions import Fraction
import io
import json
from pathlib import Path
import re
import sys

import moving_lead as lead

PHASE = "control_tick_pre_compute_zero_time"
FIELDS = """phase branch due_interval cross_interval time_s root_vx crank_rate_rad_s
state_sha256 drive_request_nm nonzero_rider_ctrl front_frame_n rear_frame_n
front_local_n rear_local_n""".split()


def read_pair(raw, rows, event, period, vx_min, rate_min):
    need = lead.need
    need(event["status"] == "LEAD_REVERSAL", "missing-accepted-reversal")
    lines = list(csv.reader(io.StringIO(raw.decode("utf-8"), newline=""), delimiter="\t", strict=True))
    need(raw.endswith(b"\n") and len(lines) == 3 and lines[0] == FIELDS and
         all(len(x) == len(FIELDS) for x in lines[1:]), "pair-row-shape")
    active, neutral = (dict(zip(FIELDS, x)) for x in lines[1:])
    need((active["branch"], neutral["branch"]) == ("enabled", "disabled")
         and active["phase"] == neutral["phase"] == PHASE, "probe-phase-or-branch")
    for row in (active, neutral):
        need(re.fullmatch("[0-9a-f]{64}", row["state_sha256"]), "probe-state-pin-shape")
    for k in ("due_interval", "cross_interval", "state_sha256", "time_s", "root_vx",
              "crank_rate_rad_s", "drive_request_nm"):
        need(active[k] == neutral[k], "probe-common-input")
    due, cross = (lead.index(active[k]) for k in ("due_interval", "cross_interval"))
    need(due > 0 and due % period == 0 and 0 <= cross - due < period and
         cross == event["crossing"]["interval_id"] and due == event["due_clock_candidate"],
         "probe-source-tick")
    by_id = {r["interval_id"]: r for r in rows}
    need(due in by_id, "missing-due-record")
    source = by_id[due]
    for k, s in (("time_s", "start_s"), ("root_vx", "root_vx"), ("crank_rate_rad_s", "crank_rate_rad_s")):
        need(lead.number(active[k]) == source[s], "probe-input-accepted-join")
    need(source["root_vx"] >= vx_min and abs(source["crank_rate_rad_s"]) >= rate_min, "source-not-moving")
    nactive, nneutral = [lead.index(row["nonzero_rider_ctrl"]) for row in (active, neutral)]
    need(0 < nactive <= 512 and nneutral == 0, "missing-actuation-contrast")
    def projected(row):
        f = {k: lead.number(row[k]) for k in ("front_frame_n", "rear_frame_n", "front_local_n", "rear_local_n")}
        f["frame_lead_n"] = f["front_frame_n"] - f["rear_frame_n"]
        return f
    a, n = projected(active), projected(neutral)
    actual_delta = event["to_flank"]["frame_lead_n"] - event["from_flank"]["frame_lead_n"]
    probe_delta = a["frame_lead_n"] - n["frame_lead_n"]
    return dict(status="JOINED_PROBE_READBACK", phase=PHASE, due=due, crossing=cross,
                accepted_lead_change_n=actual_delta, due_active_minus_neutral_lead_n=probe_delta,
                same_direction=(actual_delta*probe_delta) > 0,
                active=a, neutral=n, active_ctrl_count=nactive, neutral_ctrl_count=nneutral,
                source_state_sha256=active["state_sha256"],
                native_crank_request_nm=lead.number(active["drive_request_nm"]),
                source_time_s=source["start_s"], source_root_vx=source["root_vx"],
                source_crank_rate_rad_s=source["crank_rate_rad_s"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--accepted", required=True, type=Path)
    p.add_argument("--probe", required=True, type=Path)
    p.add_argument("--accepted-sha256", required=True)
    p.add_argument("--probe-sha256", required=True)
    p.add_argument("--last", required=True, type=int)
    p.add_argument("--native-rc", required=True, type=int, help="actual terminal rc from producer")
    args = p.parse_args()
    try:
        lead.need(args.native_rc == 0, "native-process-nonzero")
        with args.accepted.open("rb") as f:
            tb = f.read(lead.MAX_BYTES + 1)
        with args.probe.open("rb") as f:
            pb = f.read(8193)
        lead.need(len(pb) <= 8192, "oversize-probe")
        lead.sha256(tb,args.accepted_sha256)
        lead.sha256(pb,args.probe_sha256)
        rows = lead.load_rows(tb,0,args.last,Fraction(1,800))
        v = Fraction(1,10)
        r = Fraction(1)
        event = lead.event(rows,5,v,r,3,96,control_steps=4)
        result = read_pair(pb,rows,event,4,v,r)
        result.update(accepted_sha256=args.accepted_sha256, probe_sha256=args.probe_sha256)
        print(json.dumps(lead.output(result), sort_keys=True))
    except lead.Denied as exc:
        print("moving pair rejected: " + str(exc), file=sys.stderr)
        return 2
    except (OSError, ValueError, UnicodeError, csv.Error):
        print("moving pair rejected: unreadable-or-malformed", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
