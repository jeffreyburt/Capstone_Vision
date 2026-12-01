"""Tether limit: the robots are on physical tethers to the camera and must stay within `max_radius_m` of it.

config.yaml `control.tether`:
    enabled: true
    max_radius_m: 1.5      # the tether's reach (robot centre to anchor)
    soft_radius_m: 1.35    # past this, any command that would take the robot further out loses that part
    target_radius_m: 1.3   # targets (formation spots, waypoints) are kept this close to the anchor
    anchors: {1: [x, y], 2: [x, y]}   # per robot, vision floor frame (m); the camera is at [0, 0]

Three layers, all on the laptop (drive_server.py is unchanged):
  1. Targets: FormationPlanner treats the tether like the walls and the camera view (both robots resize together,
     so their distances to the user stay equal); any target still beyond target_radius_m is clamped onto that
     circle (clamp_target).
  2. Dashboard clicks: WaypointStore rejects a destination beyond max_radius_m like an out-of-area one (reject).
  3. Every control tick: guard() removes the outward part of the command once a robot is past soft_radius_m.
     Inward and tangential motion and rotation stay allowed. A robot without a pose this tick is not touched here:
     the existing rule (no fresh compensated pose -> zero velocity) already stops it.
"""
import math
import re

from .planner import Target

MIN_REACH_M, MAX_REACH_M = 0.5, 5.0  # what the dashboard accepts for the tether reach


class Tether:
    def __init__(self, anchors, max_radius_m=1.5, soft_radius_m=1.35, target_radius_m=1.3, enabled=True):
        if not 0 < target_radius_m <= soft_radius_m <= max_radius_m:
            raise ValueError("tether radii must satisfy 0 < target_radius_m <= soft_radius_m <= max_radius_m")
        self.anchors = {int(rid): (float(a[0]), float(a[1])) for rid, a in (anchors or {}).items()}
        for rid, (x, y) in self.anchors.items():
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError(f"robot {rid}: tether anchor must be two finite numbers")
        self.max_radius_m, self.soft_radius_m, self.target_radius_m = max_radius_m, soft_radius_m, target_radius_m
        self.enabled = bool(enabled)

    @classmethod
    def from_config(cls, cfg):
        """control.tether from config.yaml, or None when absent or disabled."""
        t = ((cfg or {}).get("control") or {}).get("tether")
        if not t or t.get("enabled", True) is False:
            return None
        anchors = t.get("anchors") or {}
        if not anchors:
            raise ValueError("control.tether needs anchors: {robot_id: [x, y]}")
        return cls(anchors, float(t.get("max_radius_m", 1.5)), float(t.get("soft_radius_m", 1.35)),
                   float(t.get("target_radius_m", 1.3)))

    def anchor(self, rid):
        return self.anchors.get(int(rid))

    def distance(self, rid, x, y):
        a = self.anchor(rid)
        return 0.0 if a is None else math.hypot(x - a[0], y - a[1])

    def within(self, rid, x, y, radius=None):
        return self.distance(rid, x, y) <= (self.target_radius_m if radius is None else radius) + 1e-9

    def clamp_target(self, rid, target):
        """Target moved onto the target_radius_m circle if it lies beyond it (heading kept)."""
        a = self.anchor(rid)
        if a is None:
            return target
        dx, dy = target.x - a[0], target.y - a[1]
        d = math.hypot(dx, dy)
        if d <= self.target_radius_m:
            return target
        k = self.target_radius_m / d
        return Target(a[0] + dx * k, a[1] + dy * k, target.heading_deg)

    def reject(self, rid, x, y):
        """Error text for a dashboard destination beyond the tether, else None."""
        if self.anchor(rid) is not None and self.distance(rid, x, y) > self.max_radius_m:
            return (f"Target is beyond robot {rid}'s tether ({self.distance(rid, x, y):.2f} m from its anchor; "
                    f"limit {self.max_radius_m:.2f} m)")
        return None

    def guard(self, rid, pose, cmd, allow_strafe=True):
        """(cmd, limited) for a body-frame command (vx forward, vy left, wz) given the robot's pose
        {x, y, heading deg}. Past soft_radius_m the outward (away-from-anchor) part is removed; with no strafing,
        forward/backward motion that points outward is blocked instead. Rotation is never limited."""
        a = self.anchor(rid)
        if a is None or pose is None or pose.get("heading") is None:
            return cmd, False
        dx, dy = pose["x"] - a[0], pose["y"] - a[1]
        d = math.hypot(dx, dy)
        if d < self.soft_radius_m or d < 1e-9:
            return cmd, False
        nx, ny = dx / d, dy / d  # outward unit vector
        vx, vy, wz = cmd
        h = math.radians(pose["heading"])
        c, s = math.cos(h), math.sin(h)
        wx, wy = vx * c - vy * s, vx * s + vy * c  # body -> world
        outward = wx * nx + wy * ny
        if outward <= 1e-9:
            return cmd, False
        if not allow_strafe:
            # Turn-then-drive robots can't slide along the circle: drop each body axis that points outward.
            fwd_out = vx * (c * nx + s * ny) > 1e-9
            side_out = vy * (-s * nx + c * ny) > 1e-9
            return (0.0 if fwd_out else vx, 0.0 if side_out else vy, wz), True
        wx, wy = wx - outward * nx, wy - outward * ny
        bx, by = wx * c + wy * s, -wx * s + wy * c
        return (0.0 if abs(bx) < 1e-9 else bx, 0.0 if abs(by) < 1e-9 else by, wz), True

    def to_dict(self):
        """JSON form shared by the dashboard (GET /api/navigation) and control.main (live updates)."""
        return {"max_radius_m": self.max_radius_m, "soft_radius_m": self.soft_radius_m,
                "target_radius_m": self.target_radius_m,
                "anchors": {str(rid): list(a) for rid, a in self.anchors.items()}}

    @classmethod
    def from_dict(cls, d):
        return cls(d["anchors"], float(d["max_radius_m"]), float(d["soft_radius_m"]), float(d["target_radius_m"]))

    def with_reach(self, max_radius_m):
        """The same tether with a new reach. The soft limit and the target circle keep their distance inside the
        reach (0.15 / 0.20 m with the defaults)."""
        max_radius_m = float(max_radius_m)
        if not math.isfinite(max_radius_m) or not MIN_REACH_M <= max_radius_m <= MAX_REACH_M:
            raise ValueError(f"tether reach must be {MIN_REACH_M:g}-{MAX_REACH_M:g} m")
        soft_in = self.max_radius_m - self.soft_radius_m
        target_in = self.max_radius_m - self.target_radius_m
        return Tether(self.anchors, round(max_radius_m, 3), round(max(0.05, max_radius_m - soft_in), 3),
                      round(max(0.05, max_radius_m - target_in), 3))


def set_reach_in_config(text, tether):
    """config.yaml text with control.tether's three radii set from `tether` (only inside the tether block)."""
    block = re.search(r"^  tether:[^\n]*\n((?:    [^\n]*\n|[ \t]*\n)*)", text, flags=re.M)
    if block is None:
        raise ValueError("config.yaml has no control.tether section")
    body = block.group(1)
    for key in ("max_radius_m", "soft_radius_m", "target_radius_m"):
        value = round(getattr(tether, key), 3)
        body, n = re.subn(rf"^(    {key}:)\s*[^#\n]*?(\s*(#.*)?)$", lambda m: f"{m.group(1)} {value}{m.group(2)}",
                          body, count=1, flags=re.M)
        if n == 0:
            body = f"    {key}: {value}\n" + body
    return text[:block.start(1)] + body + text[block.end(1):]
