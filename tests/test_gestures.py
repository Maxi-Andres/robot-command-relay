"""Recorded arm actions replayed by the relay: `gesture_<name>` on /cmd (GesturePlayer).

Why they exist (2026-12-02): Unitree's own arm actions only play in Run, and in Run the G1 tipped
backward straightening up after them; in Walk it never did. So the relay plays the recorded arm
path itself through g1_joint_sender's `gesture` profile, the robot standing in Walk.

This path MOVES the robot, so most of what is tested is refusal and letting go: no gesture over a
held arm, a walk or another gesture; a stop cancels it and hands the arms back; it always ends in
a release; a bad recording is skipped, never played. A fake sender speaking g1_joint_sender's
protocol stands in for it, and a fake joint stream reports the pose the fake was sent last (an
arm that follows perfectly); nothing touches DDS.
"""
from __future__ import annotations

import http.client
import json
import math
import re
import sys
import textwrap
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

import relay_server  # noqa: E402

TOKEN = "test-token"  # noqa: S105  # a test fixture, not a secret
JOINTS = relay_server.ARM_SDK_JOINTS
REST = [0.01, 0.26, 0.28, -0.08, 0.83, 0.0, 0.01, 0.0, 0.26, -0.3, 0.09, 0.79, 0.0, 0.02, 0.0]

# g1_joint_sender's protocol. Logs its environment and every line to FAKE_LOG; writes the pose it
# was last sent to FAKE_POSE (rt/lowstate's 29, as the joint stream carries it). FAKE_REFUSE
# makes it refuse `take` like a robot in Run.
FAKE_SENDER = textwrap.dedent("""
    import json, os, sys, time
    log = open(os.environ["FAKE_LOG"], "a")
    log.write("ENV profile=%s hands=%s vel=%s\\n" % (os.environ.get("JOINT_CTL_PROFILE"),
              os.environ.get("HANDS"), os.environ.get("GESTURE_MAX_VEL"))); log.flush()
    index = json.loads(os.environ["FAKE_INDEX"])
    q = [0.0] * 29
    state, w = "idle", 0.0
    for line in sys.stdin:
        line = line.strip()
        log.write(line + "\\n"); log.flush()
        verb = line.split()[0]
        if verb == "take":
            time.sleep(float(os.environ.get("FAKE_TAKE_DELAY", "0")))
            if os.environ.get("FAKE_REFUSE"):
                print("err fsm 801 not allowed: stand in Walk state=idle w=0.00", flush=True)
                continue
            print("ok take state=up w=0.00", flush=True)
            print("ev state active", flush=True)
            state, w = "active", 1.0
        elif verb == "targets":
            pairs = line.split()[1:]
            for j, v in zip(pairs[::2], pairs[1::2]):
                q[index[j]] = float(v)
            with open(os.environ["FAKE_POSE"] + ".tmp", "w") as f:
                json.dump({"q": q}, f)
            os.replace(os.environ["FAKE_POSE"] + ".tmp", os.environ["FAKE_POSE"])
            print("ok targets %d state=%s w=%.2f" % (len(pairs) // 2, state, w), flush=True)
        elif verb == "release":
            print("ok release state=down w=1.00", flush=True)
            print("ev released requested", flush=True)
            sys.exit(0)
        else:
            print("ok %s state=%s w=%.2f" % (verb, state, w), flush=True)
    log.write("EOF\\n")
""")


class FollowStream:
    """The joint stream of an arm that is wherever the fake sender last put it (or at `start`)."""

    def __init__(self, pose_file, start=None):
        self.pose_file = pose_file
        self.start = start
        self.subs = 0

    @property
    def latest(self):
        if self.pose_file.exists():
            return self.pose_file.read_text()
        if self.start is None:
            return None
        q = [0.0] * 29
        for name, v in zip(JOINTS, self.start):
            q[relay_server.BODY_INDEX[name]] = v
        return json.dumps({"q": q})

    def subscribe(self, internal=False):
        self.subs += 1
        return True

    def unsubscribe(self, internal=False):
        self.subs -= 1

    def status(self):
        return {"running": self.subs > 0}


class FakeCmdSender:
    proc = None

    def __init__(self):
        self.lines = []

    def send(self, line):
        self.lines.append(line)
        return "ok " + line.split()[0]


class OpenLimiter:
    def allow(self):
        return True


class FakeWalk:
    def __init__(self, walking=False):
        self.walking = walking

    def running(self):
        return self.walking

    def cancel(self, why, stop=True):
        return False

    def status(self):
        return {"state": "running" if self.walking else "idle"}


def _wait(cond, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def _gesture_file(directory, name, frames, rate=50, joints=None, file_name=None, **extra):
    d = {"name": name, "source": "test", "rate_hz": rate, "joints": joints or list(JOINTS),
         "q": frames, "recorded": "test", **extra}
    path = directory / f"{file_name or name}.json"
    path.write_text(json.dumps(d), encoding="utf-8")
    return path


def _wave(n=11, step=0.01):
    """REST, then the left elbow out and back: n frames, `step` rad apart (0.5 rad/s at 50 Hz)."""
    out = []
    for i in range(n):
        f = list(REST)
        f[4] += step * min(i, n - 1 - i)
        out.append(f)
    return out


def _held():
    """REST, the left elbow 0.5 rad out (frame 15, the held pose), back to REST: 31 frames."""
    out = []
    for i in range(31):
        f = list(REST)
        f[4] += 0.05 * max(0, min(i - 5, 25 - i, 10))
        out.append(f)
    return out


@pytest.fixture
def rig(tmp_path, monkeypatch):
    """A G1 relay with one gesture, `wave`, a fake sender and an arm that follows it."""
    monkeypatch.setattr(relay_server, "GESTURE_LEAD_MIN_S", 0.1)
    monkeypatch.setattr(relay_server, "TRAJ_SETTLE_S", 0.3)
    script = tmp_path / "sender.py"
    script.write_text(FAKE_SENDER, encoding="utf-8")
    log = tmp_path / "sender.log"
    log.write_text("", encoding="utf-8")
    pose = tmp_path / "pose.json"
    monkeypatch.setenv("FAKE_LOG", str(log))
    monkeypatch.setenv("FAKE_POSE", str(pose))
    monkeypatch.setenv("FAKE_INDEX", json.dumps(relay_server.BODY_INDEX))
    gdir = tmp_path / "gestures"
    gdir.mkdir()
    _gesture_file(gdir, "wave", _wave())
    _gesture_file(gdir, "long_wave", _wave(n=200, step=0.002))
    _gesture_file(gdir, "hold", _held(), hold_at=15)

    srv = ThreadingHTTPServer(("127.0.0.1", 0), relay_server.Handler)
    srv.token = TOKEN
    srv.sender = FakeCmdSender()
    srv.limiter = OpenLimiter()
    srv.joint_limiter = OpenLimiter()
    srv.order = relay_server.CommandOrder()
    srv.joints = FollowStream(pose, start=REST)
    srv.udp = None
    srv.audio = None
    srv.walk = FakeWalk()
    srv.joint_control = relay_server.JointControl([sys.executable, str(script)], srv.sender,
                                                  srv.order, reply_timeout=3, stream=srv.joints)
    srv.gestures = relay_server.GesturePlayer(
        srv.joint_control, relay_server.load_gestures(str(gdir), 1.0, 6.0), speed=1.0,
        max_vel=6.0, walk=srv.walk)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    srv.log = log
    srv.gdir = gdir
    yield srv
    srv.shutdown()
    if srv.gestures is not None:
        srv.gestures.stop()
    srv.joint_control.stop()


def _post(srv, path, body):
    conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=10)
    conn.request("POST", path, json.dumps(body), {"Content-Type": "application/json",
                                                  "Authorization": f"Bearer {TOKEN}"})
    r = conn.getresponse()
    out = json.loads(r.read() or b"{}")
    conn.close()
    return r.status, out


def _health(srv):
    conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
    conn.request("GET", "/health")
    r = conn.getresponse()
    out = json.loads(r.read())
    conn.close()
    return out


def _done(srv):
    cur = srv.gestures.status()["current"]
    return cur is not None and cur["state"] == "done"


def _sent(srv):
    return srv.log.read_text().splitlines()


# --------------------------------------------------------------------------- #
# The recordings
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("speed", [0.5, 1.0])
def test_every_recorded_gesture_loads(speed):
    """Catches: a recording in gestures/ that the robot would silently skip at the speeds the
    plan tests (0.5 first, 1.0 last) — too fast, too long, joints out of order."""
    names = sorted(p.stem for p in (REPO / "gestures").glob("*.json"))
    assert len(names) == 10
    assert sorted(relay_server.load_gestures(str(REPO / "gestures"), speed, 6.0)) == names


def test_the_fastest_recording_needs_a_gesture_profile():
    """high_wave moves a joint at 5.45 rad/s between two frames: the Joints page's 1 rad/s cap
    would refuse it, the gesture profile's 6 takes it."""
    path = str(REPO / "gestures" / "high_wave.json")
    with pytest.raises(ValueError, match="faster than 1"):
        relay_server.load_gesture(path, 1.0, 1.0)
    assert relay_server.load_gesture(path, 1.0, 6.0)["name"] == "high_wave"


def test_speed_scales_time():
    """t = lead + i / rate_hz / speed: at 50 % the same frames take twice as long."""
    g = {"name": "x", "rate_hz": 50.0, "frames": _wave()}
    full = relay_server.gesture_points(g, 1.0, 1.0)
    half = relay_server.gesture_points(g, 0.5, 1.0)
    assert [p["t"] for p in full][:3] == [1.0, 1.02, 1.04]
    assert [p["t"] for p in half][:3] == [1.0, 1.04, 1.08]
    assert half[-1]["t"] - 1.0 == pytest.approx(2 * (full[-1]["t"] - 1.0))
    assert full[0]["q"] == dict(zip(JOINTS, REST)), "frame 0 first, every joint named"


def test_the_speed_setting_is_clamped(monkeypatch):
    """Catches: GESTURE_SPEED=5 (a typo for 0.5) playing a gesture five times too fast."""
    for raw, want in (("5", 1.0), ("0.01", 0.1), ("fast", 0.5), ("nan", 0.5), ("", 0.5),
                      ("0.75", 0.75)):
        monkeypatch.setenv("GESTURE_SPEED", raw)
        assert relay_server._env_clamped("GESTURE_SPEED", 0.5, 0.1, 1.0) == want, raw


def test_the_relay_and_the_sender_agree_on_the_gesture_caps():
    """The relay refuses a gesture faster than GESTURE_MAX_VEL, and the sender caps the same
    variable: a relay allowing more than the sender would play a gesture that lags its clock."""
    header = (REPO / "src" / "joint_ctl_core.hpp").read_text(encoding="utf-8")
    rows = dict(re.findall(r'\{"(\w+)", "\w+", [0-9.]+f, ([0-9.]+)f,', header))
    assert float(rows["gesture"]) == relay_server.GESTURE_MAX_VEL_CAP
    assert float(rows["default"]) == 1.0, "the Joints page keeps its 1 rad/s cap"
    assert relay_server.GESTURE_MAX_VEL <= relay_server.GESTURE_MAX_VEL_CAP


def _bad_files(d):
    _gesture_file(d, "swapped", _wave(), joints=list(reversed(JOINTS)))
    nan = _wave()
    nan[3][2] = float("nan")
    _gesture_file(d, "nan", nan)
    _gesture_file(d, "huge", _wave(n=relay_server.TRAJ_MAX_POINTS + 1, step=0.0))
    jump = _wave()
    jump[5][4] += 0.2                       # 10 rad/s between two 50 Hz frames
    _gesture_file(d, "jump", jump)
    _gesture_file(d, "other", _wave(), file_name="named")
    _gesture_file(d, "short_frame", [REST, REST[:14]])
    _gesture_file(d, "far", [REST, [4.0, *REST[1:]]])        # waist yaw past pi
    (d / "broken.json").write_text("{not json", encoding="utf-8")
    (d / "Bad Name.json").write_text("{}", encoding="utf-8")


def test_a_bad_gesture_file_is_skipped_not_fatal(tmp_path, capsys):
    """Catches: one bad recording taking the relay (the only thing that can stop the robot) down
    at start-up, or being played. Only the good file is offered."""
    _gesture_file(tmp_path, "good", _wave())
    _bad_files(tmp_path)
    assert sorted(relay_server.load_gestures(str(tmp_path), 1.0, 6.0)) == ["good"]
    err = capsys.readouterr().err
    for name in ("swapped", "nan", "huge", "jump", "named", "short_frame", "far", "broken",
                 "Bad Name"):
        assert f"skipping {name}.json" in err, name


def test_a_gesture_too_long_at_the_configured_speed_is_skipped(tmp_path):
    """Fits after scaling: 50 s of recording plays in 50 s at full speed, but 100 s at half —
    over TRAJ_MAX_S, so it is not offered at that speed."""
    _gesture_file(tmp_path, "slow", _wave(n=501, step=0.0), rate=10)
    assert "slow" in relay_server.load_gestures(str(tmp_path), 1.0, 6.0)
    assert relay_server.load_gestures(str(tmp_path), 0.5, 6.0) == {}


def test_no_gesture_directory_means_no_gestures(tmp_path):
    assert relay_server.load_gestures(str(tmp_path / "missing"), 1.0, 6.0) == {}


# --------------------------------------------------------------------------- #
# The verbs
# --------------------------------------------------------------------------- #
def test_gesture_verbs_are_reported_with_the_others(rig):
    """The executor builds its allowed values from /health's verbs: a gesture missing there is
    a gesture the app cannot ask for."""
    body = _health(rig)
    assert {"gesture_wave", "gesture_long_wave"} <= set(body["verbs"])
    assert "stop_move" in body["verbs"]
    assert body["gestures"]["available"] == ["hold", "long_wave", "wave"]
    code, out = _post(rig, "/cmd", {"verb": "gesture_nope"})
    assert code == 400 and "gesture_wave" in out["allowed"]


def test_gesture_verbs_are_the_relays_own_never_the_command_senders():
    """The C++ allowlist test (test_relay_boundary.py) compares VERBS_BY_MODEL with the sender's
    table; gestures are in neither, ON PURPOSE: they are played by the relay through the joint
    sender, and a `gesture_*` line reaching command_sender would be an unknown verb."""
    verbs = {relay_server.GESTURE_PREFIX + n
             for n in relay_server.load_gestures(str(REPO / "gestures"), 1.0, 6.0)}
    assert len(verbs) == 10
    src = (REPO / "src" / "g1_command_sender.cpp").read_text(encoding="utf-8")
    for model in relay_server.VERBS_BY_MODEL:
        assert not verbs & relay_server.VERBS_BY_MODEL[model]
    assert "gesture_" not in src


def test_a_go2_relay_has_no_gestures(rig):
    rig.gestures = None
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 400 and "gesture_wave" not in out["allowed"]
    assert _health(rig)["gestures"] == {"available": []}


# --------------------------------------------------------------------------- #
# Playing one
# --------------------------------------------------------------------------- #
def test_a_gesture_plays_in_its_own_session_and_lets_go_at_the_end(rig):
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 200 and out["ok"], out
    assert out["gesture"] == "wave" and out["duration"] == 0.2 and out["speed"] == 1.0
    assert _wait(lambda: _done(rig))
    cur = rig.gestures.status()["current"]
    assert cur["result"] == "success", cur
    lines = _sent(rig)
    # HANDS not forced to 0 since 2026-12-03: the ports open, the profile takes no hand, and the
    # Joints page may adopt a held pose and take them (`profile default`).
    assert lines[0] == "ENV profile=gesture hands=None vel=6", "the sender's gesture profile"
    moves = [ln for ln in lines if ln.startswith("targets")]
    assert len(moves) >= 10 and len(moves[0].split()) == 1 + 2 * len(JOINTS)
    assert lines.index("release") > lines.index(moves[-1]), "released after the last frame"
    assert not any(ln.startswith(("hand", "grasp", "open")) for ln in lines), "no fingers"
    assert rig.gestures.traj.hz == 50.0, "fed at the recording's rate, not TRAJ_HZ"
    assert _wait(lambda: not rig.joint_control.busy()), "the session is over"
    assert rig.joints.subs == 0, "and it stopped watching the joint stream"
    # 2026-12-03: a gesture's take no longer stops the robot — it may play while walking.
    assert rig.sender.lines == [], "nothing reached command_sender: no stop, no walk"


def test_the_gesture_starts_from_where_the_arm_is(rig, monkeypatch):
    """Frame 0 is the recording's rest pose; the arm may be elsewhere. The way there is a
    lead-in at GESTURE_LEAD_VEL, never the sender's 6 rad/s."""
    away = list(REST)
    away[4] -= 0.3                          # elbow 0.3 rad from frame 0
    rig.joints.start = away
    monkeypatch.setattr(relay_server, "GESTURE_LEAD_VEL", 1.0)
    assert _post(rig, "/cmd", {"verb": "gesture_wave"})[0] == 200
    assert _wait(lambda: _done(rig))
    cur = rig.gestures.status()["current"]
    assert cur["result"] == "success" and cur["lead_s"] == pytest.approx(0.3, abs=0.01)
    first = _sent(rig)[[ln.startswith("targets") for ln in _sent(rig)].index(True)]
    elbow = float(first.split()[first.split().index("left_elbow") + 1])
    assert away[4] <= elbow < away[4] + 0.1, "the first target is near where the arm IS"


def test_without_a_measured_pose_it_does_not_play(rig, monkeypatch):
    """Blind, the way to frame 0 would be at the gesture profile's speed: refuse, let go."""
    monkeypatch.setattr(relay_server, "GESTURE_READY_S", 0.3)
    rig.joints.start = None
    assert _post(rig, "/cmd", {"verb": "gesture_wave"})[0] == 200
    assert _wait(lambda: _done(rig))
    cur = rig.gestures.status()["current"]
    assert cur["result"] == "failure" and "no measured arm pose" in cur["reason"]
    assert "release" in _sent(rig)
    assert not any(ln.startswith("targets") for ln in _sent(rig))


def test_a_refused_take_is_a_409_with_the_reason(rig, monkeypatch):
    """In Run (where the app's own actions play) the sender refuses: the caller hears why."""
    monkeypatch.setenv("FAKE_REFUSE", "1")
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 409 and "stand in Walk" in out["reply"]
    assert rig.gestures.status()["current"]["result"] == "refused"
    assert not rig.joint_control.busy() and not rig.joint_control.reserved


def test_health_reports_the_gesture_while_it_plays(rig):
    assert _post(rig, "/cmd", {"verb": "gesture_long_wave"})[0] == 200
    assert _wait(lambda: rig.gestures.status()["current"]["state"] == "moving")
    body = _health(rig)
    cur = body["gestures"]["current"]
    assert cur["name"] == "long_wave" and cur["state"] == "moving"
    assert cur["duration"] == 3.98 and 0.0 <= cur["t"] <= cur["duration"]
    assert body["joint_control"]["profile"] == "gesture"
    _post(rig, "/cmd", {"verb": "stop_move"})


# --------------------------------------------------------------------------- #
# Refusals
# --------------------------------------------------------------------------- #
def test_no_gesture_while_the_joints_page_holds_the_arms(rig):
    _, out = _post(rig, "/joints/control", {"op": "take"})
    assert out["ok"]
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 409 and "arms are held" in out["reply"]
    assert sum(ln.startswith("ENV") for ln in _sent(rig)) == 1, "no second sender"


def test_no_gesture_while_walking_to_a_point(rig):
    rig.walk.walking = True
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 409 and "walking" in out["reply"]
    assert _sent(rig) == [], "nothing was spawned"


def test_one_gesture_at_a_time_and_no_other_arm_command_meanwhile(rig):
    assert _post(rig, "/cmd", {"verb": "gesture_long_wave"})[0] == 200
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 409 and "long_wave is playing" in out["reply"]
    assert _post(rig, "/cmd", {"verb": "action_hug"})[0] == 409
    assert _post(rig, "/joints/control", {"op": "take"})[0] == 409
    _post(rig, "/cmd", {"verb": "stop_move", "arms": True})


def test_the_robot_walks_while_a_gesture_plays(rig):
    """The user's call, 2026-12-03 ("quiero que se pueda mover"): a move goes to the robot while
    a gesture holds the arms, and the drive pad's stop on letting go of the stick stops the
    walking only — the gesture goes on. The e-stop ({"arms": true}) still ends it."""
    assert _post(rig, "/cmd", {"verb": "gesture_long_wave"})[0] == 200
    assert _wait(lambda: _state(rig) == "moving")
    assert _post(rig, "/cmd", {"verb": "move", "vx": 0.3})[0] == 200
    assert any(ln.startswith("move 0.300") for ln in rig.sender.lines), "it walks"
    assert _post(rig, "/cmd", {"verb": "stop_move"})[0] == 200
    assert "stop_move" in rig.sender.lines, "the walking stopped"
    assert not rig.joint_control.release_all("udp stop", soft=True), "a UDP stop too"
    time.sleep(0.3)
    assert _state(rig) == "moving" and "release" not in _sent(rig), "the gesture goes on"
    assert _post(rig, "/cmd", {"verb": "stop_move", "arms": True})[0] == 200
    assert _wait(lambda: _done(rig))
    assert rig.gestures.status()["current"]["result"] == "cancelled"


def test_the_joints_page_still_stands_the_robot(rig):
    """Only a gesture lets the robot walk: an arm held from the Joints page refuses a move, and
    any stop hands it back, as before."""
    assert _post(rig, "/joints/control", {"op": "take"})[0] == 200
    assert _post(rig, "/cmd", {"verb": "move", "vx": 0.3})[0] == 409
    assert rig.joint_control.release_all("udp stop", soft=True), "a plain stop releases it"
    assert _wait(lambda: not rig.joint_control.busy())


def test_the_arms_are_spoken_for_before_the_sender_exists(rig, monkeypatch):
    """Between /cmd accepting a gesture and the sender process existing there is no session to
    make busy() true: a move or a page's take landing in that window must still be refused."""
    ctl = rig.joint_control
    real_take, seen = ctl.take, {}

    def take(*a, **kw):                     # the instant before the spawn
        seen["move"] = _post(rig, "/cmd", {"verb": "move", "vx": 0.3})[0]
        seen["arm"] = _post(rig, "/cmd", {"verb": "action_hug"})[0]
        seen["page"] = real_take()[0]          # a page asking, default profile
        return real_take(*a, **kw)

    monkeypatch.setattr(ctl, "take", take)
    assert _post(rig, "/cmd", {"verb": "gesture_wave"})[0] == 200
    # A walk may go on (2026-12-03); an arm command or a page's take may not.
    assert seen == {"move": 200, "arm": 409, "page": 409}
    assert _wait(lambda: _done(rig))
    assert not ctl.reserved, "and the reservation ends with the gesture"


# --------------------------------------------------------------------------- #
# Stopping one
# --------------------------------------------------------------------------- #
def test_stop_move_cancels_the_gesture_and_releases_the_arms(rig):
    assert _post(rig, "/cmd", {"verb": "gesture_long_wave"})[0] == 200
    assert _wait(lambda: rig.gestures.status()["current"]["state"] == "moving")
    code, _ = _post(rig, "/cmd", {"verb": "stop_move", "arms": True})
    assert code == 200
    assert _wait(lambda: _done(rig))
    cur = rig.gestures.status()["current"]
    assert cur["result"] == "cancelled" and "stop_move" in cur["reason"]
    assert cur["t"] < cur["duration"]
    assert "release" in _sent(rig)
    assert _wait(lambda: not rig.joint_control.busy())
    assert _post(rig, "/cmd", {"verb": "gesture_wave"})[0] == 200, "and it can play again"


def test_a_stop_while_it_is_still_starting_wins(rig, monkeypatch):
    """The stop lands before the sender has even answered `take` (it joins DDS first, ~1.5 s on
    the robot): the gesture must not go on to play once it has."""
    monkeypatch.setenv("FAKE_TAKE_DELAY", "0.8")
    answer = {}
    t = threading.Thread(target=lambda: answer.update(r=_post(rig, "/cmd",
                                                              {"verb": "gesture_wave"})))
    t.start()
    assert _wait(lambda: "take" in _sent(rig))
    assert _post(rig, "/cmd", {"verb": "stop_move", "arms": True})[0] == 200
    t.join()
    assert _wait(lambda: _done(rig))
    assert rig.gestures.status()["current"]["result"] == "cancelled"
    assert not any(ln.startswith("targets") for ln in _sent(rig)), "not one frame played"
    assert "release" in _sent(rig)


def test_relay_shutdown_releases_a_playing_gesture(rig):
    assert _post(rig, "/cmd", {"verb": "gesture_long_wave"})[0] == 200
    assert _wait(lambda: rig.gestures.status()["current"]["state"] == "moving")
    rig.gestures.stop()
    assert rig.gestures.status()["current"]["result"] == "cancelled"
    assert "release" in _sent(rig)


def test_the_joints_page_never_inherits_the_gesture_profile(rig, monkeypatch):
    """Catches: JOINT_CTL_PROFILE=gesture left in relay.env (or the relay's own environment)
    making the Joints page's sender run at a gesture's 6 rad/s. The relay always names it."""
    monkeypatch.setenv("JOINT_CTL_PROFILE", "gesture")
    assert rig.joint_control.take()[0] == 200
    assert _sent(rig)[0].startswith("ENV profile=default ")


def test_the_span_skips_the_way_from_runs_rest_pose():
    """Catches the 2026-12-03 wiggle: a recording opens with the arms going from Run's rest pose
    (elbows 47 deg) to where the action starts (56, Walk's rest) and closes with the way back.
    Played whole from Walk the arms went to Run's rest and back first. It must start and end at
    the frames nearest the arm's own pose, and keep the motion proper whole."""
    run_rest, walk_rest = list(REST), list(REST)
    walk_rest[4] += math.radians(9)
    out = list(REST)
    out[4] += math.radians(60)
    frames = [run_rest] * 5 + [walk_rest] * 5 + [out] * 5 + [walk_rest] * 5 + [run_rest] * 5
    i0, i1 = relay_server.gesture_span(frames, walk_rest)
    assert frames[i0] == walk_rest and frames[i1] == walk_rest
    assert i0 < 10 and i1 >= 15, "the motion proper is kept"
    still = [list(REST)] * 10
    assert relay_server.gesture_span(still, walk_rest) == (0, 9), "a small one plays whole"


def test_the_span_starts_where_the_motion_starts():
    """Catches the 2026-12-03 delay: of the opening frames near the arm's pose, the LAST one is
    played first — still frames before the motion are waiting with nothing to see."""
    walk_rest = list(REST)
    out = list(REST)
    out[4] += math.radians(60)
    frames = [walk_rest] * 30 + [out] * 5 + [walk_rest] * 30
    i0, i1 = relay_server.gesture_span(frames, walk_rest)
    assert (i0, i1) == (29, 35)


# --------------------------------------------------------------------------- #
# Holding a pose (hold_at): until pressed again, 2026-12-03
# --------------------------------------------------------------------------- #
def _state(srv):
    return srv.gestures.status()["current"]["state"]


def test_a_held_gesture_keeps_its_pose_until_pressed_again(rig):
    """Catches the user's complaint of 2026-12-03 — hug and present "lo hace y lo corta": a
    gesture with hold_at must stop at its pose and keep it, arms held, until the same button is
    pressed again; then the way back plays and only then the arms are released."""
    assert _post(rig, "/cmd", {"verb": "gesture_hold"})[0] == 200
    assert _wait(lambda: _state(rig) == "holding")
    time.sleep(0.6)
    assert _state(rig) == "holding" and "release" not in _sent(rig), "still holding"
    held = [ln for ln in _sent(rig) if ln.startswith("targets")][-1]
    elbow = float(held.split()[held.split().index("left_elbow") + 1])
    assert elbow == pytest.approx(REST[4] + 0.5, abs=0.02), "at the held pose"
    code, out = _post(rig, "/cmd", {"verb": "gesture_hold"})
    assert code == 200 and "back to rest" in out["reply"]
    assert _wait(lambda: _done(rig))
    assert rig.gestures.status()["current"]["result"] == "success"
    lines = _sent(rig)
    last = [ln for ln in lines if ln.startswith("targets")][-1]
    elbow = float(last.split()[last.split().index("left_elbow") + 1])
    # Exactly where it was taken from: the release must have nothing left to move (2026-12-03).
    assert elbow == pytest.approx(REST[4], abs=1e-3), "it went back before letting go"
    assert lines.index("release") > lines.index(last)


def test_a_stop_while_holding_plays_the_way_back(rig):
    """A stop ends the hold instead of dropping the arms from the pose: back to rest, released."""
    assert _post(rig, "/cmd", {"verb": "gesture_hold"})[0] == 200
    assert _wait(lambda: _state(rig) == "holding")
    assert _post(rig, "/cmd", {"verb": "stop_move", "arms": True})[0] == 200
    assert _wait(lambda: _done(rig))
    assert rig.gestures.status()["current"]["result"] == "success"
    last = [ln for ln in _sent(rig) if ln.startswith("targets")][-1]
    assert float(last.split()[last.split().index("left_elbow") + 1]) == \
        pytest.approx(REST[4], abs=1e-3)
    assert "release" in _sent(rig)


def test_another_gesture_while_one_holds_is_refused(rig):
    assert _post(rig, "/cmd", {"verb": "gesture_hold"})[0] == 200
    assert _wait(lambda: _state(rig) == "holding")
    code, out = _post(rig, "/cmd", {"verb": "gesture_wave"})
    assert code == 409 and "press it again" in out["reply"]
    assert _state(rig) == "holding"
    _post(rig, "/cmd", {"verb": "gesture_hold"})
    assert _wait(lambda: _done(rig))


def test_hold_at_must_be_inside_the_recording(tmp_path):
    for bad in (0, 30, 99, "5", True):
        path = _gesture_file(tmp_path, "h", _held(), hold_at=bad)
        with pytest.raises(ValueError):
            relay_server.load_gesture(str(path), 1.0, 6.0)


def test_the_hold_gestures_carry_hold_at():
    """The six Unitree actions that keep a pose (measured 2026-12-02/03) are files with hold_at;
    the ones that move and come back by themselves are not."""
    lib = relay_server.load_gestures(str(REPO / "gestures"), 1.0, 6.0)
    held = {n for n, g in lib.items() if g["hold_at"] is not None}
    assert held == {"hug", "present", "present_right", "x_ray", "reject", "shake_hand"}


def test_the_way_back_from_a_held_pose_is_slower():
    """Catches 2026-12-03: back from the hug at Unitree's pace the robot stepped to catch itself.
    The frames after hold_at run at `back` times the pace; the ones before are untouched."""
    g = {"rate_hz": 50.0, "frames": [list(REST)] * 5}
    pts = relay_server.gesture_points(g, 1.0, 0.3, hold=2, back=0.5)
    assert [p["t"] for p in pts] == [0.3, 0.32, 0.34, 0.38, 0.42]
    assert [p["t"] for p in relay_server.gesture_points(g, 1.0, 0.3)] == [0.3, 0.32, 0.34, 0.36,
                                                                          0.38]


# --------------------------------------------------------------------------- #
# The Joints page adopting a held pose, 2026-12-03
# --------------------------------------------------------------------------- #
def _adopt(rig):
    assert _post(rig, "/cmd", {"verb": "gesture_hold"})[0] == 200
    assert _wait(lambda: _state(rig) == "holding")
    code, out = _post(rig, "/joints/control", {"op": "take"})
    assert code == 200, out
    return out


def test_the_joints_page_takes_over_a_held_pose(rig):
    """The user's call: put it in "present", take control from the Joints page, do anything.
    The page's take gets the gesture's own session — no new sender, the arms where they are —
    with the page's limits and the hands (`profile default`)."""
    out = _adopt(rig)
    assert out["adopted"] == "hold" and out["session"] == rig.gestures.session
    assert _state(rig) == "adopted"
    assert "profile default" in _sent(rig)
    assert _sent(rig).count("take") == 1, "the same sender, not a new one"
    assert "release" not in _sent(rig)
    code, _ = _post(rig, "/joints/control", {"op": "target", "session": out["session"],
                                             "joint": "left_elbow", "q": 0.5})
    assert code == 200, "the page moves the arm"
    assert _post(rig, "/cmd", {"verb": "gesture_hold"})[0] == 409, "the button waits its turn"
    _post(rig, "/joints/control", {"op": "release", "session": out["session"]})
    assert _wait(lambda: _done(rig))


def test_handing_the_arms_back_holds_the_pose_again(rig):
    """`return`: back to the held pose, held again with the gesture's limits; the page's control
    is over (state off). Pressing the gesture then ends it as always."""
    out = _adopt(rig)
    code, back = _post(rig, "/joints/control", {"op": "return", "session": out["session"]})
    assert code == 200 and back["state"] == "off"
    assert _wait(lambda: _state(rig) == "holding")
    assert "profile gesture" in _sent(rig)
    assert "release" not in _sent(rig)
    held = [ln for ln in _sent(rig) if ln.startswith("targets")][-1]
    assert float(held.split()[held.split().index("left_elbow") + 1]) == \
        pytest.approx(REST[4] + 0.5, abs=0.02), "at the held pose again"
    assert _post(rig, "/cmd", {"verb": "gesture_hold"})[0] == 200
    assert _wait(lambda: _done(rig))
    assert rig.gestures.status()["current"]["result"] == "success"
    assert _sent(rig).count("release") == 1


def test_letting_go_from_the_page_ends_the_gesture(rig):
    """`release` from the page lets go of everything: the sender ramps down once, the gesture is
    over ("released") and does not try to release a second time."""
    out = _adopt(rig)
    assert _post(rig, "/joints/control", {"op": "release", "session": out["session"]})[0] == 200
    assert _wait(lambda: _done(rig))
    cur = rig.gestures.status()["current"]
    assert cur["result"] == "released"
    assert _sent(rig).count("release") == 1
    assert _wait(lambda: not rig.joint_control.busy())


def test_return_needs_the_adopted_session(rig):
    out = _adopt(rig)
    assert _post(rig, "/joints/control", {"op": "return", "session": "nope"})[0] == 409
    _post(rig, "/joints/control", {"op": "release", "session": out["session"]})
    assert _wait(lambda: _done(rig))


def test_a_page_take_while_a_gesture_moves_is_still_refused(rig):
    """Only a HELD pose is handed over: mid-motion the page waits, as before."""
    assert _post(rig, "/cmd", {"verb": "gesture_long_wave"})[0] == 200
    assert _wait(lambda: _state(rig) == "moving")
    assert _post(rig, "/joints/control", {"op": "take"})[0] == 409
    _post(rig, "/cmd", {"verb": "stop_move", "arms": True})
    assert _wait(lambda: _done(rig))


def test_the_e_stop_ends_an_adopted_gesture_and_a_plain_stop_does_not(rig):
    out = _adopt(rig)
    assert _post(rig, "/cmd", {"verb": "stop_move"})[0] == 200
    time.sleep(0.2)
    assert _state(rig) == "adopted", "letting go of the stick: the page keeps the arms"
    assert _post(rig, "/cmd", {"verb": "stop_move", "arms": True})[0] == 200
    assert _wait(lambda: _done(rig))
    assert rig.gestures.status()["current"]["result"] == "cancelled"
    assert _sent(rig).count("release") == 1
    assert out["session"]


def test_after_the_page_lets_go_the_next_gesture_plays(rig):
    """Catches 2026-12-03 on the robot: after "let go of everything" from the Joints page every
    Silk gesture froze at once (dead-man, then released) — the adoption was never cleared."""
    out = _adopt(rig)
    _post(rig, "/joints/control", {"op": "release", "session": out["session"]})
    assert _wait(lambda: _done(rig) and not rig.joint_control.busy())
    assert _post(rig, "/cmd", {"verb": "gesture_wave"})[0] == 200
    assert _wait(lambda: _done(rig))
    cur = rig.gestures.status()["current"]
    assert cur["name"] == "wave" and cur["result"] == "success", cur
