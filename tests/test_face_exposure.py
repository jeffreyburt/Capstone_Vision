"""Head camera exposure set from the face (camera_feed.meter) and the face-size hint from the main camera."""
import json
import math
import time
import urllib.request

import pytest

from head_tracker.camera_feed import CENTRE_TARGET, EV_RANGE, FACE_TARGET, CameraFeed


class FakeCamera:
    def __init__(self):
        self.controls = []

    def set_controls(self, c):
        self.controls.append(dict(c))


def feed(ev=0.0):
    f = CameraFeed.__new__(CameraFeed)  # no camera thread
    f.ev, f.camera, f._metered = ev, FakeCamera(), 0.0
    return f


def test_a_washed_out_face_lowers_exposure_and_a_dark_one_raises_it():
    f = feed()
    assert f.meter(0.92, FACE_TARGET, now=1.0) == pytest.approx(-0.3)   # head-on light: darker, 0.3 stop per step
    assert f.camera.controls[-1] == {"ExposureValue": -0.3}
    f2 = feed()
    assert f2.meter(0.12, FACE_TARGET, now=1.0) == pytest.approx(0.3)   # backlit: brighter
    small = feed()
    assert small.meter(0.52, FACE_TARGET, now=1.0) is None              # close enough: deadband, nothing sent
    assert small.camera.controls == []


def test_metering_is_rate_limited_and_stays_in_range():
    f = feed()
    t, evs = 0.0, []
    for _ in range(40):  # a face that stays blown out
        t += 0.3
        ev = f.meter(0.97, FACE_TARGET, now=t)
        if ev is not None:
            evs.append(ev)
    assert evs[-1] == EV_RANGE[0] and min(evs) >= EV_RANGE[0]
    assert f.meter(0.97, FACE_TARGET, now=t + 0.05) is None  # within METER_INTERVAL_S of the last step
    assert all(b < a for a, b in zip(evs, evs[1:]))           # monotonic, no overshoot


def test_metering_needs_a_running_camera_and_a_valid_brightness():
    f = feed()
    f.camera = None
    assert f.meter(0.9, now=1.0) is None
    f = feed()
    for bad in (None, "x", 0.0, 1.0, float("nan")):
        assert f.meter(bad, now=1.0) is None  # nothing to meter, nothing metered yet and at the default: no change
    assert CENTRE_TARGET < FACE_TARGET


def test_with_nothing_to_meter_the_exposure_drifts_back_to_the_default():
    from head_tracker.camera_feed import DEFAULT_EV, RELAX_AFTER_S
    f = feed(ev=1.0)
    f._metered = 10.0                                  # last real reading at t=10
    assert f.meter(None, now=10.5) is None             # too soon after it
    t, evs = 10.0 + RELAX_AFTER_S, []
    while t < 30:
        ev = f.meter(None, now=t)
        if ev is not None:
            evs.append(ev)
        t += 0.3
    assert evs[0] == pytest.approx(0.9) and evs[-1] == DEFAULT_EV and all(b < a for a, b in zip(evs, evs[1:]))


def test_observation_brightness_reaches_the_camera(monkeypatch):
    import sys
    import types
    from http.server import ThreadingHTTPServer
    import threading
    monkeypatch.setitem(sys.modules, "serial", types.SimpleNamespace(Serial=None))
    import importlib
    dash = importlib.import_module("head_tracker.dashboard")
    calls = []

    class Feed:
        def meter(self, luma, target):
            calls.append((luma, target))

        def info(self):
            return {"live": True}

    monkeypatch.setattr(dash, "camera_feed", Feed())
    dash.state["tracking"] = {"active": True, "status": "x", "center": None, "targets": None}
    server = ThreadingHTTPServer(("127.0.0.1", 0), dash.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def post(body):
        req = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/api/tracking/observation",
                                     data=json.dumps({"frameTime": time.time(), "target": "face", **body}).encode(),
                                     method="POST", headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code

    try:
        assert post({"center": [0.5, 0.5], "luma": 0.9, "lumaSource": "face"}) == 204
        assert post({"center": None, "luma": 0.2, "lumaSource": "centre"}) == 204
        assert calls == [(0.9, FACE_TARGET), (0.2, CENTRE_TARGET)]
        assert post({"center": None, "luma": 4}) == 400
        assert post({"center": None}) == 204 and calls[-1] == (None, CENTRE_TARGET)  # nothing to meter: relax
    finally:
        server.shutdown()
        server.server_close()


def test_main_camera_aim_says_how_big_the_face_should_look():
    from monitor.heads import aim_from_main_camera
    head = {"neutral_units": [400, 740], "degrees_per_unit": [0.24, 0.247], "pan_pivot_m": [0, 0, 0],
            "tilt_pivot_m": [0, 0, 0.31]}
    robot = {"x": 0.0, "y": 1.0, "heading": 90.0}
    near = aim_from_main_camera(head, robot, {"x": 0.0, "y": 2.0, "height": 1.7}, [400, 740], [-1, 1],
                                units_per_frame=(170, 117))
    far = aim_from_main_camera(head, robot, {"x": 0.0, "y": 3.5, "height": 1.7}, [400, 740], [-1, 1],
                               units_per_frame=(170, 117))
    hfov = math.radians(170 * 0.24)  # ~41 deg across the head image
    assert near["face_frac"] == pytest.approx(2 * math.atan(0.075 / near["distance_m"]) / hfov, abs=1e-3)
    assert 0.1 < near["face_frac"] < 0.25 and far["face_frac"] < near["face_frac"]
