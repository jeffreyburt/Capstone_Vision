"""Many people in the main camera at once (demo day, 2026-12-04): who the user is, where hidden people stand, and
robots keeping clear of bystanders. See docs/HANDOFF.md "Crowds"."""

import math

import numpy as np
import pytest

from control.controller import Limits, RobotController, bystander_obstacles
from control.main import STOP, compute_commands
from control.planner import FormationPlanner
from control.view_guard import ViewGuard
from control.main import DeadReckoner
from control.waypoints import compute_waypoints
from vision.geometry import CameraModel, FloorPose, Geometry
from vision.people import PersonDetection, hiding_people, locate_person
from vision.pipeline import VisionPipeline
from vision.tracking import UserTracker

W, H = 1920, 1080


def low_camera():
    """Like the real main camera: ~0.35 m up, wide lens, nearly level (near people's heads leave the frame)."""
    return Geometry(CameraModel.from_fov(W, H, 100), FloorPose.look_at([0, 0, 0.35], [0, 4.0, 0.5]))


def person_box(geom, x, y, height=1.70, half_width=0.25):
    pts = geom.world_to_pixels([[x - half_width, y, 0], [x + half_width, y, 0], [x, y, height]])
    return [float(pts[0, 0]), float(pts[2, 1]), float(pts[1, 0]), float(pts[0, 1])]


# ---- feet hidden behind a nearer person ---------------------------------------------------------------------------

def test_feet_behind_a_nearer_person_are_placed_by_the_head():
    g = low_camera()
    front = PersonDetection(tuple(person_box(g, 0.1, 2.0)), 0.9)
    behind_box = person_box(g, 0.0, 3.5)
    # The person behind is cut off at the front person's body: the box ends at hip height (0.9 m), not the floor.
    behind_box[3] = float(g.world_to_pixels([[0.0, 3.5, 0.9]])[0, 1])
    behind = PersonDetection(tuple(behind_box), 0.8)
    dets = [front, behind]

    old = locate_person(behind, g, H, 1.70)
    assert old is None or math.hypot(old.x - 0.0, old.y - 3.5) > 1.0  # before: lost, or placed far off

    hidden_by = hiding_people(behind, dets, H)
    assert hidden_by == [front.box]
    new = locate_person(behind, g, H, 1.70, person_boxes=hidden_by)
    assert not new.from_feet and (new.x, new.y) == pytest.approx((0.0, 3.5), abs=0.05)
    # The front person is not hidden by the one behind.
    assert hiding_people(front, dets, H) == []
    assert locate_person(front, g, H, 1.70, person_boxes=[]).from_feet


def test_people_side_by_side_keep_their_feet():
    g = low_camera()
    a = PersonDetection(tuple(person_box(g, -0.4, 3.0)), 0.9)
    b = PersonDetection(tuple(person_box(g, 0.4, 3.05)), 0.9)
    for d in (a, b):
        o = locate_person(d, g, H, 1.70, person_boxes=hiding_people(d, [a, b], H))
        assert o.from_feet


# ---- user identity in a crowd -------------------------------------------------------------------------------------

class Obs:
    def __init__(self, x, y, c=0.9, height=1.7):
        self.x, self.y, self.confidence, self.height = x, y, c, height


AREA = {"x": [-2.0, 2.0], "y": [0.3, 7.0]}


def tracker(**kw):
    cfg = {"lost_after_s": 1.5, "max_jump_m": 1.0, "forget_after_s": 5.0, "confirm_frames": 2, "alpha": 0.6}
    cfg.update(kw)
    return UserTracker(cfg, AREA)


def test_passer_by_does_not_take_over_when_the_user_is_hidden_for_a_moment():
    for ut, taken in ((tracker(), False), (tracker(gate_speed_m_s=0), True)):  # new gate vs the old fixed 1 m gate
        for i in range(10):
            ut.update(i * 0.1, [Obs(0.0, 3.0)])
        # Someone walks between the camera and the user: the user is hidden, the passer-by is 0.7 m to the side.
        got = ut.update(1.0, [Obs(0.7, 2.9)])
        assert (got is not None) == taken
        ut.update(1.1, [Obs(0.0, 3.0), Obs(0.8, 2.9)])
        state = ut.state(1.1)
        assert (abs(state["x"]) < 0.1) != taken


def test_walking_user_is_kept_and_found_again_after_a_longer_gap():
    ut = tracker()
    t, x = 0.0, -1.8
    while t < 2.5:  # walking sideways at 1.2 m/s across the hallway, detections at 8 Hz (a new user is confirmed in 2 detections)
        got = ut.update(t, [Obs(x, 3.0), Obs(x + 1.2, 3.5)])
        assert (got is None) if t == 0.0 else got.x == pytest.approx(x)
        t, x = t + 0.125, x + 0.15
    x -= 0.15
    # Hidden for 1 s; then seen 0.5 m from where the track predicted (they slowed down): still the user.
    pred = ut.state(t)["x"] + ut.state(t)["vx"] * 1.0
    assert ut.update(t + 1.0, [Obs(pred - 0.5, 3.0)]) is not None


# ---- robots keep clear of bystanders ------------------------------------------------------------------------------

def test_bystander_obstacles_skip_user_robots_and_stale_detections():
    msg = {"people": [{"x": 0.0, "y": 3.0, "user": True}, {"x": 0.2, "y": 3.1, "user": False},
                      {"x": 1.0, "y": 1.0, "user": False}, {"x": -1.0, "y": 1.05, "user": False},
                      {"x": 0.5, "y": 2.0, "user": False}],
           "people_age": 0.2}
    obs = bystander_obstacles(msg, 0.5, robots=[(-1.0, 1.0)], user=(0.0, 3.0))
    assert obs == [(1.0, 1.0, 0.5), (0.5, 2.0, 0.5)]
    assert bystander_obstacles({**msg, "people_age": 3.0}, 0.5) == []  # person detection stalled
    assert bystander_obstacles(msg, 0.0) == []  # turned off
    assert bystander_obstacles(None, 0.5) == [] and bystander_obstacles({"people": None}, 0.5) == []


def _follow_msg(people):
    return {"t": 0.0, "user": {"x": 0.0, "y": 2.5, "age": 0.0, "vx": 0.0, "vy": 0.0},
            "robots": [{"id": 1, "x": -0.8, "y": 0.6, "heading": 90.0, "age": 0.0}],
            "people": people, "people_age": 0.1}


def test_follow_never_drives_toward_a_bystander():
    ctrl = {1: RobotController(Limits(allow_strafe=True, max_speed_m_s=0.3, position_gain=1.2))}
    planner = FormationPlanner(sides={1: "right"}, distance_m=1.0, facing_deg=-90)
    targets, out = compute_commands(_follow_msg([]), 0.0, planner, ctrl)
    target = targets[1]
    (vx, vy, _), _ = out[1]
    assert math.hypot(vx, vy) > 0.1  # free path: drives toward its spot
    # A bystander stands 0.3 m from the robot, right on its way to the spot.
    ex, ey = target.x + 0.8, target.y - 0.6
    d = math.hypot(ex, ey)
    by = (-0.8 + 0.3 * ex / d, 0.6 + 0.3 * ey / d)
    ctrl[1].reset()
    _, out = compute_commands(_follow_msg([{"x": by[0], "y": by[1], "user": False}]), 0.0, planner, ctrl)
    (vx, vy, _), _ = out[1]
    wx, wy = -vy, vx  # body -> world for heading 90
    toward = (wx * (by[0] + 0.8) + wy * (by[1] - 0.6)) / 0.3
    assert toward <= 1e-9


def test_waypoints_never_drive_toward_a_bystander():
    pose = {"id": 1, "x": 0.0, "y": 1.0, "heading": 0.0, "age": 0.0, "pose_compensated": True}
    nav = {"armed": True, "targets": {"1": {"x": 1.0, "y": 1.0, "preview_only": False}},
           "readiness": {"1": {"ready": True}}}
    free = compute_waypoints({"robots": [pose]}, 0, nav, {1: RobotController()})[1][1][0]
    assert free[0] > 0
    blocked = compute_waypoints({"robots": [pose], "people": [{"x": 0.3, "y": 1.0, "user": False}],
                                 "people_age": 0.1}, 0, nav, {1: RobotController()})[1][1][0]
    assert blocked[0] <= 1e-9


def test_return_to_view_never_drives_toward_a_bystander():
    wedge = [[0.0, 0.0], [5.657, 5.657], [0.0, 8.0], [-5.657, 5.657]]
    settings = {"stop_m": 0.2, "slow_m": 0.5, "return_speed_m_s": 0.1, "return_inset_m": 0.15,
                "return_timeout_s": 4.0, "return_max_m": 0.6}

    def run(people):
        guard, ctl = ViewGuard(settings), {1: RobotController(Limits(allow_strafe=True))}
        reck = {1: DeadReckoner(max_s=1.5)}
        robot = {"id": 1, "x": -0.9, "y": 1.0, "heading": 90.0, "age": 0.0}
        msg = {"t": 0.0, "robots": [robot], "view": {"polygon": wedge}}
        guard.apply(msg, {1: ((0.0, 0.3, 0.0), "moving")}, ctl, reck, fresh={1: robot}, vision_ok=True,
                    allow_return=True, now=0.0)
        reck[1].sent((0.0, 0.3, 0.0), 0.0)
        lost = {"t": 0.5, "robots": [], "view": {"polygon": wedge}, "people": people, "people_age": 0.1}
        return guard.apply(lost, {1: (STOP, "robot not seen")}, ctl, reck, fresh={}, vision_ok=True,
                           allow_return=True, now=0.5)[1]

    cmd, reason = run([])
    assert reason.startswith("returning") and cmd != STOP
    # Someone stands just inside the view, where it would drive back in: no motion toward them (it slides past).
    by = (-0.8, 1.3)
    cmd, reason = run([{"x": by[0], "y": by[1], "user": False}])
    assert reason.startswith("returning")
    wx, wy = -cmd[1], cmd[0]  # body -> world for heading 90
    assert wx * (by[0] + 0.9) + wy * (by[1] - 1.0) <= 1e-9


# ---- a simulated crowd through the vision pipeline ---------------------------------------------------------------

class SceneDetector:
    def __init__(self):
        self.dets = []

    def detect(self, frame):
        return list(self.dets)


def simulate_crowd(seed=0, n_bystanders=15, seconds=60.0, rate_hz=8.0, user_cfg=None, hide_feet=True,
                   crowd_after_s=3.0, personal_m=0.6):
    """User stands alone (acquired) until crowd_after_s, then walks around near the middle of the hallway, while
    bystanders cross back and forth (many between the camera and the user, walking around them at personal_m).
    Detections: boxes from the true positions with pixel noise; a person mostly covered by a nearer one is not
    detected, a partly covered one gets a narrower box; 5% random misses.
    Returns (fraction of frames with a user reported, frames where the reported user is > 0.5 m from the real one)."""
    rng = np.random.default_rng(seed)
    g = low_camera()
    cfg = {"people": {"enabled": True, "async": False, "hide_feet": hide_feet,
                      "user_area": {"x": [-2.0, 2.0], "y": [0.3, 7.0]}},
           "user_tracking": {"alpha": 0.6, "beta": 0.05, "lost_after_s": 1.5, "max_jump_m": 1.0,
                             "forget_after_s": 5.0, "walk_speed_m_s": 0.5, "confirm_frames": 2, **(user_cfg or {})},
           "control": {"view_guard": {"enabled": False}}}
    det = SceneDetector()
    pipe = VisionPipeline(cfg, geometry=g, person_detector=det)
    frame = np.zeros((H, W, 3), np.uint8)
    # Bystanders: straight walks across the hallway at their own depth and speed, turning at the walls.
    # Bystanders walk in from both sides (staggered, from outside the hallway), cross and turn back at the walls.
    by = []
    for _ in range(n_bystanders):
        side = rng.choice([-1, 1])
        y = rng.uniform(1.2, 6.0)
        by.append(dict(x=side * rng.uniform(2.5, 6.0), y=y, y0=y, v=-side * rng.uniform(0.5, 1.3),
                       h=rng.uniform(1.55, 1.9)))
    reported = wrong = steps = 0
    t = 0.0
    while t < seconds:
        ux = 0.0 if t < 10 else 0.6 * math.sin((t - 10) * 0.4)
        uy = 2.6 if t < 10 else 2.6 + 0.5 * math.sin((t - 10) * 0.25)
        for b in by:
            b["x"] += b["v"] / rate_hz
            if abs(b["x"]) > 2.5 and b["x"] * b["v"] > 0:
                b["v"] = -b["v"]
            dx, dy = b["x"] - ux, b["y"] - uy
            d = math.hypot(dx, dy)
            if d < personal_m:  # people walk around the user (still in front of them, hiding them), not through
                b["x"], b["y"] = ux + dx / max(d, 1e-6) * personal_m, uy + dy / max(d, 1e-6) * personal_m
            else:
                b["y"] += (b["y0"] - b["y"]) * 0.2  # ...then drift back to their own line
        people = [(ux, uy, 1.72)] + ([(b["x"], b["y"], b["h"]) for b in by] if t >= crowd_after_s else [])
        boxes = [person_box(g, x, y, h) for x, y, h in people]
        order = sorted(range(len(people)), key=lambda i: people[i][1])  # nearest first
        dets = []
        for k, i in enumerate(order):
            x1, y1, x2, y2 = boxes[i]
            covered = []
            for j in order[:k]:  # nearer people
                a, b = max(x1, boxes[j][0]), min(x2, boxes[j][2])
                if b > a:
                    covered.append((a, b))
            width = x2 - x1
            cover = sum(b - a for a, b in covered) / width if covered else 0.0
            if cover > 0.6 or rng.random() < 0.05:
                continue
            if covered:  # keep the uncovered side
                a, b = covered[0]
                if a - x1 > x2 - b:
                    x2 = a
                else:
                    x1 = b
            box = np.array([x1, y1, x2, y2]) + rng.normal(0, 2.0, 4)
            box = np.clip(box, [0, 0, 0, 0], [W - 1, H - 1, W - 1, H - 1])
            if box[2] - box[0] > 4 and box[3] - box[1] > 4:
                dets.append(PersonDetection(tuple(float(v) for v in box), float(rng.uniform(0.5, 0.95))))
        det.dets = dets
        msg = pipe.process(frame, t).message
        steps += 1
        u = msg["user"]
        if u is not None and u["age"] <= 1.5:
            reported += 1
            if math.hypot(u["x"] - ux, u["y"] - uy) > 0.5:
                wrong += 1
        t += 1.0 / rate_hz
    pipe.close()
    return reported / steps, wrong


OLD = dict(user_cfg={"separate_people": False, "gate_speed_m_s": 0}, hide_feet=False)  # main before 2026-12-04


def test_simulated_crowd_keeps_the_user():
    """A moderate crowd (4 people walking through, often between the camera and the user): the user stays the
    user far more often than with the old tracking (which drifted onto passers-by for good)."""
    new_wrong = old_wrong = 0
    for seed in range(3):
        reported, wrong = simulate_crowd(seed, n_bystanders=4)
        assert reported > 0.95
        new_wrong += wrong
        old_wrong += simulate_crowd(seed, n_bystanders=4, **OLD)[1]
    assert old_wrong > 300           # 3 x 480 frames: old tracking was on a bystander a lot of the time
    assert new_wrong < old_wrong / 5


# ---- operator "Re-pick user" ------------------------------------------------------------------------------------

def test_repick_drops_the_wrong_person_and_takes_the_nearest_other():
    ut = tracker()
    for i in range(5):  # the tracker is on a bystander (nearest the camera) while the user stands further back
        ut.update(i * 0.1, [Obs(0.3, 1.5), Obs(0.0, 2.6)])
    assert ut.state(0.4)["y"] == pytest.approx(1.5)
    ut.repick(0.45)
    assert ut.state(0.45) is None
    got = [ut.update(0.5 + i * 0.1, [Obs(0.3, 1.5), Obs(0.0, 2.6)]) for i in range(3)]
    assert got[0] is None and got[1].y == pytest.approx(2.6)  # confirmed in 2 detections, not the dropped one
    assert ut.state(0.7)["y"] == pytest.approx(2.6)
    # After REPICK_EXCLUDE_S the dropped person could be picked again (only matters after another re-pick).
    assert all(getattr(o, "excluded_until", 0) < 0.45 + 10.01 for o in ut.others)


def test_repick_through_the_pipeline_and_vision_gui():
    import json
    import urllib.request

    from vision.gui import GuiServer

    g = low_camera()
    cfg = {"people": {"enabled": True, "async": False}, "control": {"view_guard": {"enabled": False}},
           "calibration": {"intrinsics": "calib/does_not_exist.yaml"}}
    det = SceneDetector()
    pipe = VisionPipeline(cfg, geometry=g, person_detector=det)
    frame = np.zeros((H, W, 3), np.uint8)
    det.dets = [PersonDetection(tuple(person_box(g, 0.3, 1.5)), 0.9), PersonDetection(tuple(person_box(g, 0.0, 2.6)), 0.9)]
    for i in range(4):
        msg = pipe.process(frame, i * 0.1).message
    assert msg["user"]["y"] == pytest.approx(1.5, abs=0.05) and msg["people_age"] == 0.0
    gui = GuiServer(cfg, 0, robot_streams=[])
    try:
        port = gui.httpd.server_address[1]
        req = urllib.request.Request(f"http://127.0.0.1:{port}/user/repick", data=b"", method="POST")
        with urllib.request.urlopen(req, timeout=2) as r:
            assert json.loads(r.read()) == {"ok": True}
        assert gui.user_repick
    finally:
        gui.close()
    pipe.repick_user()  # what vision.main does with gui.user_repick
    for i in range(4, 8):
        msg = pipe.process(frame, i * 0.1).message
    assert msg["user"]["y"] == pytest.approx(2.6, abs=0.05)
