"""Head camera exposure set from the face (camera_feed.meter) and the face-size hint from the main camera."""
import json
import math
import time
import urllib.request

import pytest

from head_tracker.camera_feed import (CENTRE_TARGET, EV_RANGE, FACE_TARGET, LOCK_BAND_STOPS, MAX_STEP_STOPS,
                                      RELEASE_AFTER_S, SETTLE_S, CameraFeed, split_exposure)


class FakeCamera:
    def __init__(self):
        self.controls = []

    def set_controls(self, c):
        self.controls.append(dict(c))


def feed(ev=0.0, ae_total=None, fps=30):
    f = CameraFeed.__new__(CameraFeed)  # no camera thread
    f.ev, f.fps, f.camera = ev, fps, FakeCamera()
    f.init_metering()
    f._ae_total = ae_total
    return f


def total(f):
    return f.lock


def test_split_exposure_prefers_a_short_shutter():
    assert split_exposure(5000) == (5000, 1.0)
    assert split_exposure(40000) == (10000, 4.0)              # 10 ms, then gain
    assert split_exposure(400000) == (33333, 8.0)             # gain at its top: shutter up to the frame time
    assert split_exposure(1e9) == (33333, 8.0) and split_exposure(1) == (100, 1.0)


def test_the_first_face_switches_auto_exposure_off_and_sets_it_from_the_face():
    f = feed(ae_total=20000)                                  # auto-exposure: 10 ms at gain 2
    sent = f.meter(0.92, "face", now=1.0)                     # face lit head-on, washed out
    assert sent["ExposureTime"] * sent["AnalogueGain"] == pytest.approx(20000 * 2 ** -MAX_STEP_STOPS, rel=0.01)
    assert f.camera.controls[-1]["AeEnable"] is False and f.lock == f.face_total
    dark = feed(ae_total=20000)
    assert dark.meter(0.12, "face", now=1.0)["AnalogueGain"] > 2  # backlit face: brighter
    ok = feed(ae_total=20000)
    assert ok.meter(0.52, "face", now=1.0) is not None and total(ok) == pytest.approx(20000, rel=0.1)  # locks, nearly unchanged
    assert ok.meter(0.52, "face", now=2.0) is None             # then the deadband holds


def test_face_metering_converges_without_overshoot():
    ideal = 8000                                              # the face reads FACE_TARGET at this exposure
    f = feed(ae_total=150000)                                 # auto-exposure ran up on a dark background
    t, totals = 0.0, []
    for _ in range(40):
        t += 0.3
        current = f.lock or 150000
        f.meter(min(0.98, FACE_TARGET * (current / ideal) ** (1 / 2.2)), "face", now=t)
        totals.append(f.lock)
    assert totals[-1] == pytest.approx(ideal, rel=0.15)        # within the deadband
    assert all(b <= a * 1.0001 for a, b in zip(totals, totals[1:]))  # only ever darker on the way: no overshoot
    assert totals.index(totals[-1]) < 15                       # there within ~4 s


def test_with_the_face_lost_the_exposure_holds_and_the_aim_spot_moves_it_at_most_one_stop():
    f = feed(ae_total=10000)
    f.meter(0.5, "face", now=1.0)                             # face well exposed at 10000
    face = f.face_total
    t = 1.0
    for _ in range(100):                                      # 30 s turned toward a dark background
        t += 0.3
        f.meter(None, "aim", now=t)                           # aim spot out of the picture: nothing to measure
        f.meter(0.04, "aim", now=t + 0.01)                    # aim spot on something dark
    assert total(f) == pytest.approx(face * 2 ** LOCK_BAND_STOPS, rel=0.02)  # Robot 1 went 25x brighter here
    for _ in range(20):
        t += 0.3
        f.meter(0.98, "aim", now=t)
    assert total(f) == pytest.approx(face / 2 ** LOCK_BAND_STOPS, rel=0.02)
    t += 0.3
    f.meter(0.5, "face", now=t)                               # the face again: set from it, and the band follows it
    assert f.face_total == f.lock


def test_frames_taken_before_the_last_change_are_ignored():
    f = feed(ae_total=20000)
    f.meter(0.9, "face", now=1.0)
    first = total(f)
    assert f.meter(0.9, "face", now=2.0, frame_time=f._changed + 0.05) is None  # still the old exposure
    assert total(f) == first
    assert f.meter(0.9, "face", now=2.0, frame_time=f._changed + SETTLE_S + 0.01) is not None


def test_tracking_stopped_returns_to_auto_exposure():
    f = feed(ae_total=20000, ev=-0.6)
    f.meter(0.8, "face", now=1.0)
    assert not f.release_if_idle(now=1.0 + RELEASE_AFTER_S - 0.1)
    assert f.release_if_idle(now=1.0 + RELEASE_AFTER_S + 0.1)
    assert f.lock is None and f.camera.controls[-1] == {"AeEnable": True, "ExposureValue": -0.6}
    assert not f.release()


def test_before_any_face_the_aim_spot_nudges_auto_exposure_within_range():
    f = feed()                                                # no face yet: auto-exposure, compensation only
    t, evs = 0.0, []
    for _ in range(40):
        t += 0.3
        ev = f.meter(0.97, "aim", now=t)
        if ev is not None:
            evs.append(ev["ExposureValue"])
    assert evs[-1] == EV_RANGE[0] and all(b < a for a, b in zip(evs, evs[1:])) and f.lock is None
    assert f.meter(0.97, "aim", now=t + 0.05) is None          # within METER_INTERVAL_S of the last step


def test_metering_needs_a_running_camera_and_a_valid_brightness():
    f = feed(ae_total=20000)
    f.camera = None
    assert f.meter(0.9, now=1.0) is None
    f = feed(ae_total=20000)
    for bad in (None, "x", 0.0, 1.0, float("nan")):
        assert f.meter(bad, "face", now=1.0) is None and f.lock is None
    assert CENTRE_TARGET < FACE_TARGET


def test_with_nothing_to_meter_auto_exposure_drifts_back_to_the_default():
    from head_tracker.camera_feed import DEFAULT_EV, RELAX_AFTER_S
    f = feed(ev=1.0)
    f._metered = 10.0                                  # last real reading at t=10
    assert f.meter(None, now=10.5) is None             # too soon after it
    t, evs = 10.0 + RELAX_AFTER_S, []
    while t < 30:
        ev = f.meter(None, now=t)
        if ev is not None:
            evs.append(ev["ExposureValue"])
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
        def meter(self, luma, source, frame_time=None):
            calls.append((luma, source, frame_time is not None))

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
        assert calls == [(0.9, "face", True), (0.2, "aim", True)]
        assert post({"center": None, "luma": 4}) == 400
        assert post({"center": None}) == 204 and calls[-1] == (None, "aim", True)  # nothing to meter: relax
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


def test_the_camera_is_not_restarted_while_its_first_frame_is_on_the_way(monkeypatch):
    """The metadata loop runs every 0.25 s; its 'no frames' check once fired before the first frame and restarted
    both head cameras every ~5 s (2026-12-04)."""
    import sys
    import threading
    import types
    opened = []

    class Picamera2:
        @staticmethod
        def global_camera_info():
            return [{"Num": 0, "Model": "fake"}]

        def __init__(self, num):
            opened.append(self)
            self.stop = threading.Event()

        def create_video_configuration(self, **kw):
            return kw

        def configure(self, config):
            pass

        def start_recording(self, encoder, output):
            def frames():
                self.stop.wait(0.6)  # the first frame takes a moment
                while not self.stop.is_set():
                    output.write(b"\xff\xd8frame\xff\xd9")
                    self.stop.wait(0.05)
            threading.Thread(target=frames, daemon=True).start()

        def capture_metadata(self):
            return {"ExposureTime": 10000, "AnalogueGain": 2.0, "Lux": 300}

        def set_controls(self, c):
            pass

        def stop_recording(self):
            self.stop.set()

        def close(self):
            pass

    monkeypatch.setitem(sys.modules, "picamera2", types.SimpleNamespace(Picamera2=Picamera2))
    monkeypatch.setitem(sys.modules, "picamera2.encoders", types.SimpleNamespace(JpegEncoder=lambda: None))
    monkeypatch.setitem(sys.modules, "picamera2.outputs", types.SimpleNamespace(FileOutput=lambda o: o))
    f = CameraFeed()
    deadline = time.time() + 3
    while time.time() < deadline and not f._ae_total:
        time.sleep(0.05)
    time.sleep(0.5)
    assert len(opened) == 1 and f.camera is opened[0] and f._ae_total == 20000 and f.info()["live"]
    opened[0].stop.set()
