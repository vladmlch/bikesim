#!/usr/bin/env python3
"""Read recorded rear-pedal support evidence; never solve a physics step."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import sys

MAX_ROWS = 4096
MAX_I64 = 2**63 - 1
COLUMNS = tuple("""episode_id interval_id start_s end_s dt_s frame_present frame_n
                   local_present local_kind local_n tags_present tags mode_json
                   strict_json weld_min_json weld_max_json pedal_min_json""".split())
META = COLUMNS[-5:]


class Invalid(ValueError):
    pass


def need(predicate, message):
    if not predicate:
        raise Invalid(message)


def extent(episode, first, last):
    need(all(type(i) is int and 0 <= i <= MAX_I64 for i in [episode, first, last])
         and 0 < last - first + 1 <= MAX_ROWS, "invalid episode or range")
    return last - first + 1


def query(episode, first, last):
    extent(episode, first, last)
    return f"""SELECT p.episode_id, p.interval_id, p.time_s AS start_s,
p.interval_end_s AS end_s, p.dt_s, COALESCE(r.rear_pedal_press_n_present,FALSE) AS frame_present,
r.rear_pedal_press_n AS frame_n,
COALESCE(map_contains(r.attachment_samples,'foot_rear'),FALSE) AS local_present,
struct_extract(map_extract_value(r.attachment_samples,'foot_rear'),'kind') AS local_kind,
struct_extract(map_extract_value(r.attachment_samples,'foot_rear'),'normal_n') AS local_n,
COALESCE(s.attachment_violations_present,FALSE) AS tags_present, s.attachment_violations AS tags,
CAST(json_extract(e.summary_json,'$.resolved_config.physics.articulated.pedal_attachment') AS VARCHAR) AS mode_json,
CAST(json_extract(e.summary_json,'$.experiment.stop_on_model_violation') AS VARCHAR) AS strict_json,
CAST(json_extract(e.summary_json,'$.resolved_config.physics.articulated.weld_foot_min_normal_n') AS VARCHAR) AS weld_min_json,
CAST(json_extract(e.summary_json,'$.resolved_config.physics.articulated.weld_foot_max_normal_n') AS VARCHAR) AS weld_max_json,
CAST(json_extract(e.summary_json,'$.resolved_config.physics.articulated.pedal_min_normal_n') AS VARCHAR) AS pedal_min_json
FROM physics p
LEFT JOIN channel_rider r USING (episode_id,interval_id)
LEFT JOIN channel_model_status s USING (episode_id,interval_id)
LEFT JOIN episodes e USING (episode_id)
WHERE p.episode_id={episode} AND p.interval_id BETWEEN {first} AND {last}
ORDER BY p.interval_id"""


def unique_object(items):
    result = dict(items)
    need(len(result) == len(items), "duplicate JSON key")
    return result


def load_json(text):
    def bad_constant(_):
        raise Invalid("nonfinite JSON value")
    return json.loads(text, object_pairs_hook=unique_object, parse_constant=bad_constant)


def number(value, field):
    need(type(value) in (int, float) and math.isfinite(value), "invalid " + field)
    return float(value)


def optional_value(item, permit):
    if item is None:
        return None
    need(type(item) is str and len(item) <= 64, "invalid episode metadata value")
    value = load_json(item)
    need(value is None or type(value) in permit, "invalid episode metadata value")
    return value


def metadata(first_row):
    mode, strict, lower, upper, fallback = (
        optional_value(first_row[k], allowed) for k, allowed in
        zip(META, [(str,), (bool,), (int, float), (int, float), (int, float)])
    )
    bounds = None
    # This selects the published normal bounds only. It never reevaluates or
    # replaces the runtime's actual strict verdict (friction, COP, grip, etc.).
    if (mode == "spindle" and first_row["weld_min_json"] is not None
            and first_row["weld_max_json"] is not None and (lower is not None or fallback is not None)):
        minimum = number(lower if lower is not None else fallback, "budget lower")
        maximum = None if upper is None else number(upper, "budget upper")
        need((maximum is None or minimum <= maximum) and (lower is not None or minimum >= 0),
             "invalid recorded normal budget")
        bounds = dict(min_n=minimum, max_n=maximum,
                      min_source="weld_foot_min_normal_n" if lower is not None else "pedal_min_normal_n")
    return mode, strict, bounds


def analyze(payload, episode, first, last, expected_dt):
    count = extent(episode, first, last)
    dt = number(expected_dt, "requested dt")
    need(dt > 0, "requested dt must be positive")
    need(isinstance(payload, dict) and payload.get("columns") == list(COLUMNS)
         and payload.get("limit") == count and payload.get("truncated") is False
         and payload.get("has_more") is False, "wrong or truncated reader result")
    rows = payload.get("rows")
    need(type(rows) is list and len(rows) == count, "incomplete physical interval range")
    frame, local, tags, clocks = [], [], [], {}
    previous_end = None
    for i, row in enumerate(rows, first):
        need(type(row) is dict and set(row) == set(COLUMNS), "wrong projected row shape")
        need(type(row["episode_id"]) is int and row["episode_id"] == episode
             and type(row["interval_id"]) is int and row["interval_id"] == i,
             "duplicate, missing or unordered physical interval")
        need(all(row[k] == rows[0][k] for k in META), "episode metadata changed inside range")
        start = number(row["start_s"], "incoming clock")
        end = number(row["end_s"], "outgoing clock")
        reported_dt = number(row["dt_s"], "recorded interval length")
        tol = max(1e-12, 8 * math.ulp(max(abs(start), abs(end), dt)))
        need(0 <= start < end and tol <= dt / 1024 and abs(end - start - dt) <= tol
             and abs(reported_dt - (end - start)) <= tol
             and (previous_end is None or start == previous_end), "physical clock mismatch")
        previous_end = end
        clocks[i] = (start, end)
        for column, value, target in (("frame_present", "frame_n", frame),
                                      ("local_present", "local_n", local)):
            present = row[column]
            need(type(present) is bool, "invalid presence bit")
            if present:
                target.append((i, number(row[value], value)))
            else:
                need(row[value] is None, "value exists despite absent presence bit")
        need(row["local_kind"] == ("foot" if row["local_present"] else None),
             "unexpected attachment sample kind")
        need(type(row["tags_present"]) is bool, "invalid recorded tags presence")
        raw = row["tags"]
        if row["tags_present"]:
            need(type(raw) is list and all(type(x) is str for x in raw), "invalid recorded tags")
            tags.append((i, [x for x in raw if x.startswith(("foot_rear.", "foot_rear:"))]))
        else:
            need(raw is None, "tags exist despite absent presence bit")
    mode, strict, bounds = metadata(rows[0])
    below = [i for i, x in frame if x < -6.0]
    fully_observed = len(frame) == count
    status = "FAIL" if below else ("PASS" if fully_observed else "UNDETERMINED")
    tagged = [(i, names) for i, names in tags if names]
    def selected(values):
        return [dict(interval=i, start_s=clocks[i][0], end_s=clocks[i][1], value_n=value)
                for i, value in values if i in (first, last)]

    def smallest(values):
        return min(values, key=lambda x: x[1]) if len(values) == count else (None, None)

    frame_idx, frame_min = smallest(frame)
    local_idx, local_min = smallest(local)
    return dict(
        schema="bikesim-rear-pedal-evidence/v1", episode=episode, first_interval=first, last_interval=last,
        interval_count=count, first_start_s=rows[0]["start_s"], last_end_s=rows[-1]["end_s"],
        frame_press=dict(axis="bike_frame_z", observed_rows=len(frame),
                         min_n=frame_min, min_interval=frame_idx, selected_rows=selected(frame)),
        local_attachment_normal=dict(axis="spindle_foot_z" if mode == "spindle" else "as_recorded_mode_unproven",
                                     status="COMPLETE" if len(local) == count else "MISSING",
                                     observed_rows=len(local), min_n=local_min, min_interval=local_idx,
                                     selected_rows=selected(local)),
        rear_pedal_minus6=dict(scope="selected_intervals_rear_pedal_only", status=status,
                               floor_n=-6.0, comparison="value < floor",
                               first_below_interval=below[0] if below and fully_observed else None,
                               witness_interval=below[0] if below else None),
        strict_recording=dict(pedal_mode=mode, stop_on_model_violation=strict, normal_budget=bounds,
                              observed_tag_rows=len(tags), foot_tagged_rows=len(tagged) if len(tags) == count else None,
                              first_observed_foot_tag_interval=tagged[0][0] if tagged else None,
                              first_observed_foot_tags=tagged[0][1] if tagged else None),
    )


def stamp(path):
    s = path.lstat()
    need(stat.S_ISREG(s.st_mode), "nonregular sealed leaf or reader")
    return (s.st_dev, s.st_ino, s.st_size, s.st_ctime_ns, s.st_mtime_ns)


def verify_pin(path, expected):
    need(re.fullmatch(r"[a-f0-9]{64}", expected), "invalid expected SHA-256")
    before = stamp(path)
    with path.open("rb") as f:
        actual = hashlib.file_digest(f, "sha256").hexdigest()
    need(actual == expected and before == stamp(path), "hash mismatch or changed input")
    return before


def run(args):
    n = extent(args.episode, args.first, args.last)
    need(number(args.dt, "requested dt") > 0, "requested dt must be positive")
    run_dir, reader = args.run.absolute(), args.reader.absolute()
    need(run_dir.resolve(strict=True) == run_dir and run_dir.is_dir() and
         reader.resolve(strict=True) == reader and os.access(reader, os.X_OK), "paths must be canonical")
    manifest = run_dir / "manifest.json"
    db = run_dir / "run.duckdb"
    wal = run_dir / "run.duckdb.wal"
    need(not os.path.lexists(wal), "recording has WAL")
    manifest_stamp = verify_pin(manifest, args.manifest_sha256)
    reader_stamp = verify_pin(reader, args.reader_sha256)
    db_stamp = stamp(db)
    proc = subprocess.run([str(reader), "sql", str(run_dir), "--json", "--limit", str(n),
                           "--query", query(args.episode, args.first, args.last)],
                          capture_output=True, timeout=120)
    need(proc.returncode == 0 and not proc.stderr, "bike-recording read failed")
    need(manifest_stamp == stamp(manifest) and reader_stamp == stamp(reader) and
         db_stamp == stamp(db) and not os.path.lexists(wal), "sealed input changed during read")
    result = analyze(load_json(proc.stdout), args.episode, args.first, args.last, args.dt)
    result["manifest_sha256"] = args.manifest_sha256
    result["reader_sha256"] = args.reader_sha256
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--reader", type=Path, required=True)
    for pin in ("--reader-sha256", "--manifest-sha256"):
        parser.add_argument(pin, required=True)
    for key in ("--episode", "--first", "--last"):
        parser.add_argument(key, type=int, required=True)
    parser.add_argument("--dt", type=float, required=True)
    try:
        result = run(parser.parse_args())
        print(json.dumps(result, sort_keys=True, allow_nan=False))
    except Invalid as exc:
        print(f"support-audit: {exc}", file=sys.stderr)
        return 2
    except (OSError, UnicodeError, ValueError, OverflowError, subprocess.TimeoutExpired):
        print("support-audit: read or decoding error", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
