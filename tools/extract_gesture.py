"""Cut Unitree's arm actions out of a g1_balance_recorder capture, as replayable trajectories.

Why: the app's arm actions (`action_*`, SetFsmId(550000 + code)) only play in Run, and in Run
the robot lowers its stance for them and tips backward when it straightens up afterwards
(measured 2026-12-02: left kiss, 3 of 6). The arms' path is what we want, not the legs'. Played
back through rt/arm_sdk the robot can stay in Walk and its own controller keeps the legs.

usage: python3 tools/extract_gesture.py rec.csv [--out gestures/] [--rate 50] [--only left_kiss]

For every action request in rec.csv.events.csv it takes the rows from the request until the
arms are back at the pose they had before it (held 0.5 s), or until the next ACTION request
(an "end action" or a velocity command is not a cut: the arms' way back is part of the
gesture), and writes the take of each that moves the most to gestures/<name>.json — a press
that did not play (the robot busy, not in Run) still "returns to rest" and must not win.
A hold (the arms still for longer than HOLD_MAX_S, e.g. reject or shake_hand until pressed
again) is shortened to HOLD_MAX_S: the replay is a gesture, not a pose to keep.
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
# 550000 + code. Named by what the robot DOES, as the user watched it on 2026-12-02 — several
# of the app's names are wrong: 565 "High five clap" is a high wave, 535 "Face wave" claps,
# 561 "Heart" is a ballerina pose, 529 "Hands up" presents something on both palms and 550
# "Right hand up" does it with the right hand only.
ACTIONS = {
    542: "hug", 565: "high_wave", 535: "clap", 527: "left_kiss", 561: "ballerina",
    529: "present", 563: "x_ray", 550: "present_right", 547: "reject", 552: "shake_hand",
    541: "high_five",
}
# The actions that go to a pose and HOLD it, measured 2026-12-02/03: Unitree keeps the pose ~19 s
# (back at rest 22-23 s after the request) unless the app ends it sooner; left_kiss, ballerina,
# clap and high_wave move and come back by themselves. For these the held stretch is cut out
# (split_hold) and the file gets "hold_at", the frame where the relay holds the pose until the
# operator presses the gesture again (the user's call, 2026-12-03: "que lo mantenga hasta que yo
# lo toque devuelta").
HOLDS = {"hug", "present", "present_right", "x_ray", "reject", "shake_hand"}
FAR_TOL = math.radians(15.0)   # a held pose is at least this far from rest
REST_TOL = math.radians(4.0)   # every arm joint within this of the pre-action pose
REST_HOLD_S = 0.5
MOVE_TOL = math.radians(2.0)   # the action has started once any joint moved this much
MIN_PEAK = math.radians(10.0)  # and only counts as back at rest once it went this far
SAME_PEAK = math.radians(5.0)  # two takes this close in reach: the shorter one wins
MAX_S = 30.0
HOLD_MAX_S = 1.5
HOLD_NEAR = math.radians(3.0)   # the held stretch: every frame this close to the held pose
BLEND_FRAMES = 10               # arrival -> departure, where the hold was cut
STILL_RAD_S = math.radians(3.0)  # every joint slower than this = the arms are holding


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
    went_out = False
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
        went_out = went_out or dev > MIN_PEAK
        if went_out and dev < REST_TOL:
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


def squeeze_holds(frames, rate):
    """Shorten every run of still frames longer than HOLD_MAX_S to HOLD_MAX_S."""
    out, still = [frames[0]], 0
    keep = int(HOLD_MAX_S * rate)
    for prev, cur in zip(frames, frames[1:]):
        if max(abs(a - b) for a, b in zip(prev, cur)) * rate < STILL_RAD_S:
            still += 1
            if still > keep:
                continue
        else:
            still = 0
        out.append(cur)
    return out


def hold_index(frames, rest, rate):
    """The middle frame of the longest still stretch away from rest (the held pose), or None."""
    best, start = (0, None), None
    for i in range(1, len(frames) + 1):
        still = i < len(frames) and \
            max(abs(a - b) for a, b in zip(frames[i], frames[i - 1])) * rate < STILL_RAD_S and \
            max(abs(a - b) for a, b in zip(frames[i], rest)) > FAR_TOL
        if still and start is None:
            start = i
        elif not still and start is not None:
            best = max(best, (i - start, start))
            start = None
    n, start = best
    return None if start is None else start + n // 2


def split_hold(frames, rest, rate):
    """(frames, hold_at): the held stretch around hold_index cut out — the frames up to the
    arrival, then a BLEND_FRAMES blend to the departure frame, then the way back. hold_at = the
    arrival frame. (frames, None) when there is no held pose."""
    h = hold_index(frames, rest, rate)
    if h is None:
        return frames, None
    pose = frames[h]

    def near(i):
        return max(abs(a - b) for a, b in zip(frames[i], pose)) <= HOLD_NEAR
    a = h
    while a > 0 and near(a - 1):
        a -= 1
    d = h
    while d < len(frames) - 1 and near(d + 1):
        d += 1
    blend = [[round(x + (y - x) * k / BLEND_FRAMES, 4) for x, y in zip(frames[a], frames[d])]
             for k in range(1, BLEND_FRAMES)]
    return frames[:a + 1] + blend + frames[d:], a


def main():
    cap = sys.argv[1]
    out_dir = arg("--out", "gestures")
    rate = arg("--rate", 50)
    only = arg("--only", "")
    rows = load_rows(cap)
    acts = load_requests(cap + ".events.csv")
    os.makedirs(out_dir, exist_ok=True)
    best = {}
    for t_req, code in acts:
        if code is None:
            continue
        name = ACTIONS.get(code, f"action_{code}")
        if only and name != only:
            continue
        t_next = min([t for t, _ in acts if t > t_req + 0.2] + [float("inf")])
        rest, i0, i1, why = cut(rows, t_req, t_next)
        if why != "back at rest":
            print(f"{name:14s} skipped: {why}")
            continue
        frames = squeeze_holds([[round(x, 4) for x in rest], *resample(rows, i0, i1, rate)], rate)
        hold_at = None
        if name in HOLDS:
            frames, hold_at = split_hold(frames, rest, rate)
        dur = (len(frames) - 1) / rate
        peak = max(max(abs(a - b) for a, b in zip(f, rest)) for f in frames)
        print(f"  take {name:14s} at {t_req:.1f}: {dur:5.1f} s, peak {math.degrees(peak):5.1f} deg")
        if name in best:
            b_peak, b_dur = best[name][0], best[name][1]
            if peak < b_peak - SAME_PEAK or (abs(peak - b_peak) <= SAME_PEAK and dur >= b_dur):
                continue
        best[name] = (peak, dur, len(frames), why, {
            "name": name,
            "source": f"unitree action {550000 + code}",
            "rate_hz": rate,
            "joints": JOINTS,
            "q": frames,
            **({"hold_at": hold_at} if hold_at is not None else {}),
            "recorded": f"{os.path.basename(cap)} t_unix {t_req:.3f}, end: {why}",
        })
    for name, (peak, dur, n, why, doc) in best.items():
        path = os.path.join(out_dir, name + ".json")
        with open(path, "w") as f:
            json.dump(doc, f, separators=(",", ":"))
            f.write("\n")
        print(f"{name:14s} {dur:5.1f} s  {n:4d} frames  peak {math.degrees(peak):5.1f} deg"
              f"  ({why}) -> {path}")


if __name__ == "__main__":
    main()
