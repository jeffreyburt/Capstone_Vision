"""Tether limit (control/tether.py): targets clamped, far clicks rejected, outward motion removed every tick."""
import math

import pytest

from control.controller import Limits, RobotController
from control.main import STOP, apply_tether, compute_commands, tether_poses
from control.planner import FormationPlanner, Target
from control.tether import Tether
from control.waypoints import WaypointStore, compute_waypoints

CAMERA = {1: [0.0, 0.0], 2: [0.0, 0.0]}


def tether():
    return Tether(CAMERA, max_radius_m=1.5, soft_radius_m=1.35, target_radius_m=1.3)


# ---- config ----------------------------------------------------------------------------------------------------

def test_config_tether_is_anchored_at_the_camera():
    from vision.config import load_config
    t = Tether.from_config(load_config())  # the reach itself can be changed from the dashboard (1.5 m to start)
    assert t.anchors == {1: (0.0, 0.0), 2: (0.0, 0.0)}
    assert 0 < t.target_radius_m < t.soft_radius_m < t.max_radius_m
    assert Tether.from_config({"control": {"tether": {"enabled": False, "anchors": CAMERA}}}) is None
    assert Tether.from_config({"control": {}}) is None
    with pytest.raises(ValueError):
        Tether(CAMERA, max_radius_m=1.5, soft_radius_m=1.6, target_radius_m=1.3)  # soft beyond the reach
    with pytest.raises(ValueError):
        Tether.from_config({"control": {"tether": {"enabled": True}}})            # no anchors


# ---- targets ---------------------------------------------------------------------------------------------------

def test_clamp_puts_a_far_target_on_the_target_circle_along_the_same_ray():
    t = tether()
    c = t.clamp_target(1, Target(1.2, 1.6, 75.0))  # 2.0 m out
    assert math.hypot(c.x, c.y) == pytest.approx(1.3)
    assert math.atan2(c.y, c.x) == pytest.approx(math.atan2(1.6, 1.2)) and c.heading_deg == 75.0
    inside = Target(0.3, 1.0, None)
    assert t.clamp_target(1, inside) is inside
    assert Tether({7: [1.0, 1.0]}).clamp_target(1, inside) is inside  # no anchor for this robot: untouched


def test_dashboard_click_beyond_the_tether_is_rejected_like_an_out_of_area_one():
    store = WaypointStore([1, 2], {"x": [-5, 5], "y": [-1, 10]}, tether())
    with pytest.raises(ValueError, match="beyond robot 1's tether"):
        store.set(1, 0.9, 1.4)  # 1.66 m
    store.set(1, 0.6, 1.25)     # 1.39 m: inside the reach, accepted (driven to the 1.3 m circle)
    assert store.targets["1"]["x"] == 0.6
    with pytest.raises(ValueError, match="outside the configured working area"):
        store.set(2, 9.0, 1.0)  # the area check still comes first


def test_waypoint_driving_stops_short_at_the_target_circle():
    nav = {"armed": False, "targets": {"1": {"x": 0.6, "y": 1.25, "preview_only": False}}}
    targets, _ = compute_waypoints(None, 0, nav, {1: RobotController()}, tether=tether())
    assert math.hypot(targets[1].x, targets[1].y) == pytest.approx(1.3)


def test_formation_stays_inside_the_tether_with_equal_distances_to_the_user():
    p = FormationPlanner({1: "right", 2: "left"}, x_limits=[-1.9, 1.9], y_limits=[0.6, 6.0], line_y_m=1.0,
                         min_side_m=0.8, max_turn_deg=20)
    p.tether = tether()
    for ux, uy in ((0.0, 2.0), (0.0, 2.6), (0.6, 2.4), (-0.7, 2.2), (0.0, 4.0), (1.2, 3.5)):
        t = p.targets_for(ux, uy)
        assert all(math.hypot(v.x, v.y) <= 1.3 + 1e-6 for v in t.values()), (ux, uy)
        d = [math.hypot(v.x - ux, v.y - uy) for v in t.values()]
        assert d[0] == pytest.approx(d[1], abs=0.02), (ux, uy)  # still balanced around the user
    near = p.targets_for(0.0, 2.0)  # close enough that the normal line formation fits: unchanged
    assert near[1].y == pytest.approx(1.0) and near[2].y == pytest.approx(1.0)


def test_follow_step_clamps_targets_through_the_planner_tether():
    p = FormationPlanner({1: "right", 2: "left"}, line_y_m=1.0, min_side_m=0.8)
    p.tether = tether()
    msg = {"t": 0.0, "frame": 1, "user": {"x": 0.0, "y": 5.0, "age": 0.0},
           "robots": [{"id": 1, "x": -0.5, "y": 1.0, "heading": 90.0, "age": 0.0},
                      {"id": 2, "x": 0.5, "y": 1.0, "heading": 90.0, "age": 0.0}]}
    targets, _ = compute_commands(msg, 0.0, p, {1: RobotController(Limits()), 2: RobotController(Limits())})
    assert all(math.hypot(v.x, v.y) <= 1.3 + 1e-6 for v in targets.values())


# ---- per-tick guard --------------------------------------------------------------------------------------------

def test_past_the_soft_radius_the_outward_part_of_the_command_is_removed():
    t = tether()
    pose = {"x": 0.0, "y": 1.4, "heading": 90.0}  # facing straight out from the camera, 1.4 m away
    (vx, vy, wz), limited = t.guard(1, pose, (0.2, 0.1, 0.3))
    assert limited and vx == pytest.approx(0.0) and vy == pytest.approx(0.1) and wz == 0.3  # sideways kept
    assert t.guard(1, pose, (-0.2, 0.0, 0.0)) == ((-0.2, 0.0, 0.0), False)  # backing in toward the camera: allowed
    inside = {"x": 0.0, "y": 1.2, "heading": 90.0}
    assert t.guard(1, inside, (0.2, 0.0, 0.0)) == ((0.2, 0.0, 0.0), False)  # within the soft radius: untouched


def test_heading_matters_the_world_direction_is_what_counts():
    t = tether()
    pose = {"x": 1.0, "y": 1.0, "heading": 180.0}  # 1.41 m out, facing -x: forward is inward-ish
    assert t.guard(1, pose, (0.2, 0.0, 0.0)) == ((0.2, 0.0, 0.0), False)
    (vx, vy, _), limited = t.guard(1, pose, (-0.2, 0.0, 0.0))  # reversing goes outward along +x
    world = (-vx, -vy)  # body -> world for heading 180
    assert limited and world[0] * 1 + world[1] * 1 <= 1e-9  # no outward component left


def test_no_strafe_robot_has_outward_forward_motion_blocked_but_keeps_turning():
    t = tether()
    pose = {"x": 0.0, "y": 1.45, "heading": 80.0}
    assert t.guard(2, pose, (0.15, 0.0, 0.2), allow_strafe=False) == ((0.0, 0.0, 0.2), True)
    assert t.guard(2, pose, (-0.15, 0.0, 0.0), allow_strafe=False) == ((-0.15, 0.0, 0.0), False)


def test_beyond_the_reach_only_inward_motion_remains():
    t = tether()
    pose = {"x": 1.3, "y": 1.0, "heading": 0.0}  # 1.64 m: past max_radius_m (e.g. pushed)
    (vx, vy, _), limited = t.guard(1, pose, (0.3, 0.0, 0.0))  # heading 0: body = world
    n = (1.3 / math.hypot(1.3, 1.0), 1.0 / math.hypot(1.3, 1.0))
    assert limited and vx * n[0] + vy * n[1] == pytest.approx(0.0, abs=1e-9)  # nothing outward left...
    assert math.hypot(vx, vy) > 0.1                                           # ...only the sideways part
    assert t.guard(1, pose, (-0.3, 0.0, 0.0))[1] is False


def test_tick_wrapper_leaves_stops_and_unknown_poses_alone():
    t = tether()
    ctl = {1: RobotController(Limits()), 2: RobotController(Limits(allow_strafe=False))}
    results = {1: ((0.2, 0.0, 0.0), "following"), 2: (STOP, "compensated pose unavailable")}
    poses = {1: {"x": 0.0, "y": 1.4, "heading": 90.0}}
    out = apply_tether(t, results, poses, ctl)
    assert out[1] == ((0.0, 0.0, 0.0), "following; tether limit")
    assert out[2] == (STOP, "compensated pose unavailable")  # the no-fresh-pose stop is kept as it was
    no_pose = apply_tether(t, {1: ((0.2, 0.0, 0.0), "keyboard driving")}, {}, ctl)
    assert no_pose[1] == ((0.2, 0.0, 0.0), "keyboard driving")
    assert apply_tether(None, results, poses, ctl) is results


def test_tick_poses_prefer_fresh_then_dead_reckoning_then_latest_camera():
    from control.main import DeadReckoner
    reck = {1: DeadReckoner(), 2: DeadReckoner()}
    reck[2].observe({"x": 0.1, "y": 1.2, "heading": 90.0}, 10.0)
    msg = {"robots": [{"id": 1, "x": 0.0, "y": 1.4, "heading": 90.0, "age": 0.1},
                      {"id": 2, "x": 0.5, "y": 0.5, "heading": None, "age": 0.1}]}
    fresh = {1: {"id": 1, "x": 0.01, "y": 1.41, "heading": 91.0}}
    poses = tether_poses(msg, fresh, reck, 10.5)
    assert poses[1] is fresh[1] and poses[2]["y"] == 1.2  # robot 2: no heading in the message -> its estimate
    assert 2 not in tether_poses(msg, {}, reck, 20.0)    # estimate too old and no heading: no pose


def test_with_the_camera_view_too_the_robots_stay_balanced_inside_both_limits():
    """Tether + a narrow camera wedge leave only a small patch near the camera. Beyond reach of a full triangle the
    planner puts both robots the same distance from the user, mirrored about the user-camera line (turned off it
    when the wedge requires), at least 0.6 m apart -- not a per-robot clamp that unbalances them."""
    from control.view_guard import CameraView
    wedge = [[0.0, 0.0], [2.6, 2.4], [2.6, 8.0], [-3.0, 8.0], [-3.0, 2.4]]
    view = CameraView(wedge)
    p = FormationPlanner({1: "right", 2: "left"}, x_limits=[-1.9, 1.9], y_limits=[0.6, 6.0], line_y_m=1.0,
                         min_side_m=0.8, max_turn_deg=20)
    p.set_view(view, 0.35)
    p.tether = tether()
    for ux, uy in ((0.0, 2.4), (-0.6, 2.6), (0.4, 3.0), (0.0, 4.0), (1.5, 3.5)):
        t = p.targets_for(ux, uy)
        pts = list(t.values())
        assert all(math.hypot(v.x, v.y) <= 1.3 + 1e-6 for v in pts), (ux, uy)
        assert all(view.boundary(v.x, v.y)[0] >= 0.35 - 1e-6 for v in pts), (ux, uy)
        d = [math.hypot(v.x - ux, v.y - uy) for v in pts]
        assert d[0] == pytest.approx(d[1], abs=0.01), (ux, uy)
        assert math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y) >= 0.6 - 1e-6, (ux, uy)
        assert t[1].x < t[2].x  # Robot 1 (side right) stays on the camera's left


# ---- changing the reach from the dashboard -------------------------------------------------------------------

def test_new_reach_keeps_the_soft_limit_and_target_circle_inside_it():
    t = tether().with_reach(2.0)
    assert (t.max_radius_m, t.soft_radius_m, t.target_radius_m) == pytest.approx((2.0, 1.85, 1.8))
    assert t.anchors == tether().anchors
    for bad in (0.2, 9.0, float("nan")):
        with pytest.raises(ValueError):
            tether().with_reach(bad)
    assert Tether.from_dict(t.to_dict()).to_dict() == t.to_dict()


def test_config_text_changes_only_the_three_radii_and_keeps_comments():
    from pathlib import Path
    from control.tether import set_reach_in_config
    text = (Path(__file__).resolve().parent.parent / "config.yaml").read_text()
    new = set_reach_in_config(text, tether().with_reach(2.2))
    changed = [(a, b) for a, b in zip(text.splitlines(), new.splitlines()) if a != b]
    assert len(changed) == 3 and len(text.splitlines()) == len(new.splitlines())
    assert any(b.strip().startswith("max_radius_m: 2.2") and "#" in b for _, b in changed)
    import yaml
    loaded = yaml.safe_load(new)["control"]["tether"]
    assert (loaded["max_radius_m"], loaded["soft_radius_m"], loaded["target_radius_m"]) == (2.2, 2.05, 2.0)
    with pytest.raises(ValueError):
        set_reach_in_config("control:\n  limits: {}\n", tether())


def _monitor_with_config(tmp_path):
    from pathlib import Path
    import yaml
    from monitor.server import SystemMonitor
    text = (Path(__file__).resolve().parent.parent / "config.yaml").read_text()
    (tmp_path / "config.yaml").write_text(text)
    cfg = yaml.safe_load(text)
    cfg["_dir"] = str(tmp_path)
    return SystemMonitor(cfg, ssh=False, listener=False, start=False)


def test_dashboard_reach_is_saved_backed_up_and_used_for_clicks_at_once(tmp_path):
    import yaml
    monitor = _monitor_with_config(tmp_path)
    backups = []
    monitor.set_tether_reach(2.0, backup=backups.append)
    assert backups == [tmp_path / "config.yaml"]
    saved = yaml.safe_load((tmp_path / "config.yaml").read_text())["control"]["tether"]
    assert saved["max_radius_m"] == 2.0 and saved["target_radius_m"] == pytest.approx(1.8)
    monitor.waypoints.set(1, 0.0, 1.9)  # 1.9 m: refused at 1.5 m, fine at 2.0 m
    assert monitor.snapshot()["navigation"]["tether"]["max_radius_m"] == 2.0
    with pytest.raises(ValueError, match="beyond robot 1's tether"):
        monitor.waypoints.set(1, 0.0, 2.1)
    with pytest.raises(ValueError):
        monitor.set_tether_reach(0.1)


def test_tether_endpoint_through_http(tmp_path):
    import json
    import threading
    import urllib.error
    import urllib.request
    from monitor.server import CameraRelay, make_server
    monitor = _monitor_with_config(tmp_path)

    class Calibration:
        backups = []

        def _backup(self, path):
            self.backups.append(path)

    cal = Calibration()
    server = make_server(monitor, CameraRelay(monitor.cfg), "127.0.0.1", 0, calibration=cal)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_port}"

    def post(body):
        req = urllib.request.Request(base + "/api/navigation/tether", data=json.dumps(body).encode(), method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as e:
            return e.code, json.load(e)

    try:
        code, nav = post({"max_radius_m": 1.75})
        assert code == 200 and nav["tether"]["max_radius_m"] == 1.75 and cal.backups
        code, err = post({"max_radius_m": "far"})
        assert code == 400 and "number" in err["error"]
        code, err = post({"max_radius_m": 12})
        assert code == 400 and "0.5-5" in err["error"]
        with urllib.request.urlopen(base + "/api/navigation", timeout=5) as r:
            assert json.load(r)["tether"]["soft_radius_m"] == pytest.approx(1.6)
    finally:
        server.shutdown()
        server.server_close()


def test_controller_takes_a_changed_tether_from_the_dashboard():
    from control.main import tether_update
    current = tether()
    assert tether_update(current, None) is current
    assert tether_update(current, current.to_dict()) is current            # unchanged: same object
    assert tether_update(current, {"max_radius_m": "x"}) is current         # unusable: keep the one in use
    new = tether_update(current, current.with_reach(2.0).to_dict())
    assert new is not current and new.max_radius_m == 2.0 and new.anchors == current.anchors
