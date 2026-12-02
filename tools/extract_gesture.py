"""Cut Unitree's arm actions out of a g1_balance_recorder capture, as replayable trajectories.

Why: the app's arm actions (`action_*`, SetFsmId(550000 + code)) only play in Run, and in Run
the robot lowers its stance for them and tips backward when it straightens up afterwards
(measured 2026-12-03: left kiss, 3 of 6). The arms' path is what we want, not the legs'. Played
back through rt/arm_sdk the robot can stay in Walk and its own controller keeps the legs.

usage: python3 tools/extract_gesture.py rec.csv [--out gestures/] [--rate 50] [--only left_kiss]

For every action request in rec.csv.events.csv it takes the rows from the request until the
arms are back at the pose they had before it (held 0.5 s), or until the next ACTION request
(an "end action" or a velocity command is not a cut: the arms' way back is part of the
gesture), and writes the first clean take of each to gestures/<name>.json:
    {"name", "source": "unitree action <code>", "rate_hz", "joints": [...],
     "q": [[rad per joint] per frame], "recorded": <capture file and time>}
Frame 0 is the pre-action pose; the player blends into it from wherever the arms are.
Stdlib only.
"""

import csv
import json
import math
import os
import sys

# The joints rt/arm_sdk drives (SDK 29-DoF order, motor_state[12..28]). Waist roll/pitch have
# no motor on this robot (lock-waist variant, mode_machine 6), so only waist yaw is kept.
JOINTS = [
    "waist_yaw",
    "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw", "left_elbow",
    "left_wrist_roll", "left_wrist_pitch", "left_wrist_yaw",
    "right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw", "right_elbow",
    "right_wrist_roll", "right_wrist_pitch", "right_wrist_yaw",
]
# 550000 + code. Named by what the robot DOES, as the user watched it on 2026-12-03 — several
# of the app's names are wrong: 565 "High five clap" is a high wave, 535 "Face wave" claps,
# 561 "Heart" is a ballerina pose, 529 "Hands up" presents something on both palms and 550
# "Right hand up" does it with the right hand only.
ACTIONS = {
    542: "hug", 565: "high_wave", 535: "clap", 527: "left_kiss", 561: "ballerina",
    529: "present", 563: "x_ray", 550: "present_right", 547: "reject", 552: "shake_hand",
    541: "high_five",
}
REST_TOL = math.radians(4.0)   # every arm joint within this of the pre-action pose
REST_HOLD_S = 0.5
MOVE_TOL = math.radians(2.0)   # the action has started once any joint moved this much
MAX_S = 30.0


def arg(name, default):
    return type(default)(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


def load_rows(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            try:
                rows.append((float(r["t_unix"]), [float(r[j + "_q"]) for j in JOINTS]))
            except (TypeError, ValueError, KeyError):
                break  # last line of a capture still being written
    return rows


def load_requests(path):
    """(t_unix, code) for each action request."""
    acts = []
    with open(path) as f:
        for r in csv.DictReader(f):
            what = r["what"]
            t = float(r["t_unix"])
            if "api_id=7101" in what and '"data":550' in what:
                code = int(what.split('"data":')[1].strip(" }")) - 550000
                acts.append((t, code))
            elif "api_id=7106" in what:
                acts.append((t, None))  # an arm-service gesture: not ours to cut, but a boundary
    return acts


def cut(rows, t_req, t_next):
    i0 = next(i for i, (t, _) in enumerate(rows) if t >= t_req)
    rest = rows[max(0, i0 - 1)][1]
    started = None
    held_since = None
    for i in range(i0, len(rows)):
        t, q = rows[i]
        if t > min(t_next, t_req + MAX_S):
            return rest, i0, i, "cut by the next action or the time limit"
        dev = max(abs(a - b) for a, b in zip(q, rest))
        if started is None:
            if dev > MOVE_TOL:
                started = i
            continue
        if dev < REST_TOL:
            held_since = held_since if held_since is not None else t
            if t - held_since >= REST_HOLD_S:
                return rest, i0, i, "back at rest"
        else:
            held_since = None
    return rest, i0, len(rows) - 1, "capture ended"


def resample(rows, i0, i1, rate):
    out, k = [], 0
    t0 = rows[i0][0]
    step = 1.0 / rate
    for i in range(i0, i1 + 1):
        t, q = rows[i]
        while t - t0 >= k * step:
            out.append([round(x, 4) for x in q])
            k += 1
    return out


def main():
    cap = sys.argv[1]
    out_dir = arg("--out", "gestures")
    rate = arg("--rate", 50)
    only = arg("--only", "")
    rows = load_rows(cap)
    acts = load_requests(cap + ".events.csv")
    os.makedirs(out_dir, exist_ok=True)
    seen = {}
    for t_req, code in acts:
        if code is None:
            continue
        name = ACTIONS.get(code, f"action_{code}")
        if only and name != only:
            continue
        if name in seen:
            continue  # the first clean take wins; re-record to replace it
        t_next = min([t for t, _ in acts if t > t_req + 0.2] + [float("inf")])
        rest, i0, i1, why = cut(rows, t_req, t_next)
        if why != "back at rest":
            print(f"{name:14s} skipped: {why}")
            continue
        frames = [[round(x, 4) for x in rest], *resample(rows, i0, i1, rate)]
        dur = (len(frames) - 1) / rate
        peak = max(max(abs(a - b) for a, b in zip(f, rest)) for f in frames)
        doc = {
            "name": name,
            "source": f"unitree action {550000 + code}",
            "rate_hz": rate,
            "joints": JOINTS,
            "q": frames,
            "recorded": f"{os.path.basename(cap)} t_unix {t_req:.3f}, end: {why}",
        }
        path = os.path.join(out_dir, name + ".json")
        with open(path, "w") as f:
            json.dump(doc, f, separators=(",", ":"))
        seen[name] = t_req
        print(f"{name:14s} {dur:5.1f} s  {len(frames):4d} frames  peak {math.degrees(peak):5.1f} deg"
              f"  ({why}) -> {path}")


if __name__ == "__main__":
    main()
