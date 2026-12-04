"""Run the central vision system.

Normally runs on the controller laptop, processing the master Pi's birds-eye stream
(the master Pi runs `python -m camstream.sender birdseye`).

Examples:
    python -m vision.main --show                   # birds-eye stream (config camera.source), debug window
    python -m vision.main --stream                 # ...or debug view in a browser at http://localhost:8080/
    python -m vision.main --gui                    # live GUI: all camera streams + 3D view, http://localhost:8080/
    python -m vision.main --source webcam --show   # laptop webcam
    python -m vision.main --source clip.mp4 --show # replay a recording
    python -m vision.main --source picam           # run directly on a Pi with its own camera
"""

import argparse
import time

import cv2

from monitor.beacon import StatusBeacon, status_port

from .camera import open_source
from .config import load_config
from .gui import scene_info
from .output import UdpPublisher
from .pipeline import VisionPipeline


def main(argv=None):
    ap = argparse.ArgumentParser(description="Central camera vision system")
    ap.add_argument("--config", help="path to config.yaml (default: repo config.yaml)")
    ap.add_argument("--source", help="picam | webcam | camera index | video file | stream URL (overrides config)")
    ap.add_argument("--show", action="store_true", help="show a debug window (needs a display)")
    ap.add_argument("--stream", nargs="?", const=-1, type=int, metavar="PORT",
                    help="serve the debug view over HTTP (default port from config)")
    ap.add_argument("--gui", nargs="?", const=-1, type=int, metavar="PORT",
                    help="live browser GUI with camera streams and a 3D view (default port from config)")
    ap.add_argument("--host", help="UDP destination host (overrides config)")
    ap.add_argument("--port", type=int, help="UDP destination port (overrides config)")
    ap.add_argument("--loop", action="store_true", help="loop video files")
    ap.add_argument("--max-frames", type=int, help="stop after this many frames")
    ap.add_argument("--print", dest="print_msgs", action="store_true", help="print every published message")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    out_cfg = cfg.get("output", {})
    dbg_cfg = cfg.get("debug", {})
    publisher = UdpPublisher(args.host or out_cfg.get("host", "127.0.0.1"), args.port or out_cfg.get("port", 5005),
                             out_cfg.get("broadcast", False))
    publish_period = 1.0 / float(out_cfg.get("rate_hz", 10))
    lost_after = cfg.get("tracking", {}).get("lost_after_s", 1.0)
    robot_size = 2 * max([r.get("center_offset_m", 0.15) for r in cfg.get("robots", [])] or [0.15])

    pipeline = VisionPipeline(cfg)
    source = open_source(cfg, args.source, loop=args.loop)

    server = None
    if args.stream is not None:
        from .debug_view import MjpegServer
        server = MjpegServer(dbg_cfg.get("stream_port", 8080) if args.stream == -1 else args.stream)
    gui = gui_port = None
    if args.gui is not None:
        from .gui import GuiServer
        gui_port = dbg_cfg.get("stream_port", 8080) if args.gui == -1 else args.gui
        gui = GuiServer(cfg, gui_port)
    floor_map = None

    # Status for the system GUI (python -m monitor). The stream statistics are read live by the beacon's
    # thread, so they keep updating while read() below is still waiting for the first frame.
    source_label = str(args.source or cfg.get("camera", {}).get("source", "picam"))
    beacon = StatusBeacon("vision", status_port(cfg),
                          extra=lambda: {"stream": source.rx.stats(source.name)} if hasattr(source, "rx") else {})
    static_status = {"camera": source_label, "gui_port": gui_port, "people": pipeline.people is not None}
    beacon.update({"state": "waiting", **static_status})
    scene, scene_geometry = None, False  # scene info for the GUI map, recomputed when the geometry changes

    print(f"Sending UDP to {publisher.addr[0]}:{publisher.addr[1]} at {1 / publish_period:.0f} Hz. Ctrl+C to stop.")
    last_publish = last_status = last_stream = last_snapshot = last_gui = 0.0
    frames_since_status = 0
    fps = None
    try:
        while True:
            got = source.read()
            if got is None:
                print("End of stream.")
                break
            frame, ts = got
            result = pipeline.process(frame, ts)
            frames_since_status += 1
            now = time.time()

            if pipeline.geometry is not scene_geometry:  # first frame, or a new lens calibration was loaded
                scene_geometry = pipeline.geometry
                scene = scene_info(cfg, pipeline.geometry, (frame.shape[1], frame.shape[0]))
            beacon.update({"state": "running", **static_status, "fps": fps, "last_frame_t": now,
                           "frame_size": [frame.shape[1], frame.shape[0]],
                           "markers": sorted({int(m.id) for m in result.markers}), "message": result.message,
                           "people_count": len(result.people),
                           "detection_error": str(pipeline.async_people.error) if pipeline.async_people and pipeline.async_people.error else None,
                           "calibrated": pipeline.geometry is not None and pipeline.geometry.approximation is None,
                           "scene": scene})
            beacon.send_now()  # publish this frame immediately; do not add the heartbeat period to navigation latency

            if now - last_publish >= publish_period:
                publisher.send(result.message)
                last_publish = now
                if args.print_msgs:
                    print(result.message)

            if now - last_status >= 1.0:
                fps = frames_since_status / (now - last_status) if last_status else None
                robots = ", ".join(f"R{r['id']} ({r['x']:.2f}, {r['y']:.2f}) " +
                                   ("heading unknown" if r['heading'] is None else f"{r['heading']:.0f}deg") + f" age {r['age']:.1f}s"
                                   for r in result.message["robots"]) or "no robots"
                u = result.message["user"]
                user = f"user ({u['x']:.2f}, {u['y']:.2f}) age {u['age']:.1f}s" if u else "no user"
                print(f"[{fps or 0:5.1f} fps] markers {[m.id for m in result.markers]}  {robots}  {user}")
                last_status, frames_since_status = now, 0

            if gui is not None and now - last_gui >= 0.1:  # ~10 fps is plenty for viewing
                from .debug_view import draw_overlay
                if last_gui == 0.0:
                    gui.set_scene(scene_info(cfg, pipeline.geometry, (frame.shape[1], frame.shape[0])))
                overlay = draw_overlay(frame, result, pipeline.geometry, fps)
                if gui.calib.active:  # lens calibration mode: live checkerboard detection + coverage
                    gui.calib.preview(frame)
                    gui.calib.draw(overlay)
                gui.update(overlay, result.message, fps, raw=frame)
                last_gui = now
                if gui.user_repick:  # dashboard "Re-pick user": the tracked user was the wrong person
                    gui.user_repick = False
                    pipeline.repick_user()
                    print("Re-picking the user (dashboard): the person nearest the camera, not the previous one")
                if gui.intrinsics_changed:  # new lens calibration saved: use it from the next frame
                    gui.intrinsics_changed = False
                    pipeline.reload_geometry()
                    last_gui = 0.0  # ...and resend the scene info (camera view cone) after the reload

            want_stream = server is not None and now - last_stream >= 0.1  # ~10 fps is plenty for viewing
            if args.show or want_stream:
                from .debug_view import FloorMap, compose, draw_overlay
                if floor_map is None:
                    floor_map = FloorMap(dbg_cfg.get("map_x", (-3, 3)), dbg_cfg.get("map_y", (-0.5, 7)),
                                         dbg_cfg.get("map_px_per_m", 70), pipeline.geometry,
                                         (frame.shape[1], frame.shape[0]))
                view = compose(draw_overlay(frame, result, pipeline.geometry, fps),
                               floor_map.draw(result.message, robot_size, lost_after))
                if want_stream:
                    snapshot = frame if now - last_snapshot >= 2.0 else None
                    server.update(view, snapshot)
                    last_stream = now
                    if snapshot is not None:
                        last_snapshot = now
                if args.show:
                    cv2.imshow("vision", view)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break

            if args.max_frames and pipeline.frame_index >= args.max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        beacon.close()
        source.close()
        pipeline.close()
        publisher.close()
        if server:
            server.close()
        if gui:
            gui.close()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
