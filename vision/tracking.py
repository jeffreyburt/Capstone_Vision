"""Smoothing and bookkeeping for tracked objects.

Each object gets a small alpha-beta filter: a lightweight cousin of the Kalman filter that keeps a
position and a velocity estimate. On each new measurement it predicts where the object should be,
then nudges the prediction toward the measurement:
    alpha = how much to trust a new position (1.0 = no smoothing)
    beta  = how fast the velocity estimate adapts
"""

import math

import numpy as np

from .robots import wrap_deg


class Track:
    def __init__(self, alpha=0.5, beta=0.05, heading_alpha=0.4, lost_after_s=1.0, max_jump_m=0.75,
                 rejects_before_reset=3):
        self.alpha, self.beta, self.heading_alpha = alpha, beta, heading_alpha
        self.lost_after_s, self.max_jump_m = lost_after_s, max_jump_m
        self.rejects_before_reset = rejects_before_reset
        self.pos = None  # np.array([x, y])
        self.vel = np.zeros(2)
        self.heading = None
        self.t = None  # time of the last accepted measurement
        self.heading_t = None  # time of the last measurement that carried a heading
        self.rejects = 0

    def _reset(self, t, xy, heading):
        self.pos, self.vel, self.t, self.rejects = xy, np.zeros(2), t, 0
        if heading is not None or self.heading_t is None or t - self.heading_t > self.lost_after_s:
            self.heading, self.heading_t = heading, (t if heading is not None else None)

    def update(self, t, xy, heading=None):
        """Feed a measurement. Returns False if it was rejected as an outlier."""
        xy = np.asarray(xy, dtype=float)
        if self.pos is None or self.age(t) > self.lost_after_s:
            self._reset(t, xy, heading)
            return True

        dt = max(t - self.t, 1e-3)
        pred = self.pos + self.vel * dt
        residual = xy - pred
        if np.linalg.norm(residual) > self.max_jump_m:
            # A single big jump is probably a bad detection. If it keeps happening, the object really moved.
            self.rejects += 1
            if self.rejects >= self.rejects_before_reset:
                self._reset(t, xy, heading)
                return True
            return False

        self.rejects = 0
        self.pos = pred + self.alpha * residual
        self.vel = self.vel + (self.beta / dt) * residual
        if heading is not None:
            self.heading_t = t
            if self.heading is None:
                self.heading = heading
            else:
                self.heading = wrap_deg(self.heading + self.heading_alpha * wrap_deg(heading - self.heading))
        self.t = t
        return True

    def age(self, t):
        return math.inf if self.t is None else t - self.t

    def heading_age(self, t):
        """Seconds since a measurement last carried a heading (a tag-centre fix moves the position only)."""
        return math.inf if self.heading_t is None else t - self.heading_t


class UserTracker:
    """Tracks the one user. Position is smoothed like the robots; height and confidence with a simple average.

    Who the user is (see select): only people inside `area` (the hallway) count. While the user is tracked, other
    people are ignored: only a detection within the jump gate of the predicted position is the user. After the
    user is lost, someone near the last position is preferred, the gate growing at walk_speed_m_s, until
    forget_after_s. With no user, the person nearest the camera becomes the user once seen in confirm_frames
    consecutive detections (not the most confident one: that was often a fully visible person far behind).

    Crowds (2026-12-04):
    - Right after a sighting the gate is only as large as the user could have moved since (gate_m +
      gate_speed_m_s * time since the last sighting, at most max_jump_m).
    - The other people are tracked too (`others`, position + velocity each). While the user is tracked, a
      detection nearer another person's predicted position than the user's is that person: someone walking past
      in front of a hidden user keeps their own identity instead of taking over the user's track. A track that
      only started after the user's last sighting doesn't count (it may be the user, found again a little off),
      and when the user takes a detection, a track of someone else that just lost sight of that spot is dropped
      (it was following the user). separate_people: false = off.
    Before, the moment someone walked between the camera and the user, a passer-by up to 1 m away took over."""

    OTHER = dict(alpha=0.7, beta=0.3, lost_after_s=1.0, max_jump_m=1.0)  # other people: quick to follow walkers
    MERGE_M = 0.3  # another track this close to the user's new detection (and not seen this time) was the user

    def __init__(self, tracking_cfg=None, area=None):
        c = dict(tracking_cfg or {})
        self.forget_after_s = c.pop("forget_after_s", 5.0)
        self.walk_speed_m_s = c.pop("walk_speed_m_s", 0.5)
        self.gate_m = c.pop("gate_m", 0.4)                  # position noise allowance (feet vs head placement)
        self.gate_speed_m_s = c.pop("gate_speed_m_s", 1.5)  # fastest plausible walk; None/0 = old fixed gate
        self.separate = bool(c.pop("separate_people", True))
        self.confirm_frames = int(c.pop("confirm_frames", 2))
        self._track_cfg = c
        self.track = Track(**c)
        self.area = area
        self.height, self.confidence = None, None
        self.candidate = None  # (x, y, consecutive count, t) of a possible new user
        self.others = []       # Track per other person, with .born = time first seen

    REPICK_EXCLUDE_S = 10.0

    def repick(self, t):
        """Operator (dashboard "Re-pick user"): the tracked user is the wrong person. Forget them; as at start-up,
        the person nearest the camera becomes the user, except the person just dropped, who is kept as another
        person and can't be picked again for REPICK_EXCLUDE_S (while still tracked)."""
        old = self.track
        if old.pos is not None and old.age(t) <= old.lost_after_s:
            x = Track(**self.OTHER)
            x.pos, x.vel, x.t = old.pos.copy(), old.vel.copy(), old.t
            x.born, x.excluded_until = old.t, t + self.REPICK_EXCLUDE_S
            self.others.append(x)
        self.track = Track(**self._track_cfg)
        self.candidate, self.height, self.confidence = None, None, None

    def _gate(self, tr, t, walk_after_lost=True):
        """How far from its prediction a detection may be and still be this track's person."""
        age = tr.age(t)
        gate = tr.max_jump_m + (self.walk_speed_m_s * max(0.0, age - tr.lost_after_s) if walk_after_lost else 0.0)
        if self.gate_speed_m_s and age <= tr.lost_after_s:
            gate = min(gate, self.gate_m + self.gate_speed_m_s * age)
        return gate

    @staticmethod
    def _predict(tr, t):
        return tr.pos + tr.vel * min(tr.age(t), tr.lost_after_s)

    def select(self, observations, t):
        from .people import in_area

        obs = [o for o in observations if in_area(o, self.area)]
        tr = self.track
        if tr.pos is not None and tr.age(t) <= self.forget_after_s:
            pred, gate = self._predict(tr, t), self._gate(tr, t)
            dist = {id(o): math.hypot(o.x - pred[0], o.y - pred[1]) for o in obs}
            near = [o for o in obs if dist[id(o)] <= gate]
            if self.separate and near and tr.age(t) <= tr.lost_after_s:
                rivals = [self._predict(o_tr, t) for o_tr in self.others if o_tr.born <= tr.t]
                near = [o for o in near
                        if all(math.hypot(o.x - r[0], o.y - r[1]) >= dist[id(o)] for r in rivals)]
            return min(near, key=lambda o: dist[id(o)]) if near else None
        excluded = [(self._predict(o_tr, t), self._gate(o_tr, t, walk_after_lost=False)) for o_tr in self.others
                    if getattr(o_tr, "excluded_until", -math.inf) > t]
        obs = [o for o in obs if all(math.hypot(o.x - p[0], o.y - p[1]) > g for p, g in excluded)]
        if not obs:
            self.candidate = None
            return None
        best = min(obs, key=lambda o: math.hypot(o.x, o.y))
        c = self.candidate
        count = c[2] + 1 if c and t - c[3] <= 1.0 and math.hypot(best.x - c[0], best.y - c[1]) <= 0.6 else 1
        self.candidate = (best.x, best.y, count, t)
        return best if count >= self.confirm_frames else None

    def _update_others(self, t, observations, user_obs):
        """Everyone but the user: each detection to the nearest predicted track within its gate (nearest pairs
        first), the rest start new tracks; tracks not seen for OTHER lost_after_s are dropped."""
        if not self.separate:
            return
        from .people import in_area

        obs = [o for o in observations if o is not user_obs and in_area(o, self.area)]
        self.others = [o_tr for o_tr in self.others if o_tr.age(t) <= o_tr.lost_after_s]
        pairs = []
        if obs and self.others:
            xy = np.array([[o.x, o.y] for o in obs])
            preds = np.array([self._predict(o_tr, t) for o_tr in self.others])
            gates = np.array([self._gate(o_tr, t, walk_after_lost=False) for o_tr in self.others])
            d = np.hypot(*(xy[:, None, :] - preds[None, :, :]).transpose(2, 0, 1))
            i, j = np.nonzero(d <= gates[None, :])
            pairs = sorted(zip(d[i, j], i, j))
        used_obs, used_tracks = set(), set()
        for _, i, j in pairs:
            if i in used_obs or j in used_tracks:
                continue
            used_obs.add(i)
            used_tracks.add(j)
            self.others[j].update(t, (obs[i].x, obs[i].y))
        if user_obs is not None and self.track.t == t:  # the user's own old track under another name: drop it
            self.others = [o_tr for j, o_tr in enumerate(self.others) if j in used_tracks or
                           math.hypot(*(self._predict(o_tr, t) - (user_obs.x, user_obs.y))) > self.MERGE_M]
        for i, o in enumerate(obs):
            if i not in used_obs:
                o_tr = Track(**self.OTHER)
                o_tr.update(t, (o.x, o.y))
                o_tr.born = t
                self.others.append(o_tr)

    def update(self, t, observations):
        o = self.select(observations, t)
        if o is not None:
            if self.track.age(t) > self.track.lost_after_s:
                self.track.pos = None  # (re)acquired: start fresh from this person, no velocity from before
            if self.track.update(t, (o.x, o.y)):
                self.candidate = None
                if o.height is not None and 1.0 <= o.height <= 2.2:
                    self.height = o.height if self.height is None else 0.8 * self.height + 0.2 * o.height
                self.confidence = o.confidence
        self._update_others(t, observations, o)
        return o

    def head_height(self, default):
        """Learned user height for placing a person by the head when their feet are hidden or out of view."""
        return self.height if self.height is not None else default

    def state(self, t):
        """User dict for the output message, or None if not seen recently."""
        age = self.track.age(t)
        if age > self.forget_after_s:
            return None
        p, v = self.track.pos, self.track.vel
        return {"x": float(p[0]), "y": float(p[1]), "height": self.height, "vx": float(v[0]),
                "vy": float(v[1]), "age": age, "confidence": self.confidence}


class RobotTracker:
    def __init__(self, robot_ids, tracking_cfg=None):
        c = dict(tracking_cfg or {})
        self.forget_after_s = c.pop("forget_after_s", 5.0)
        self.tracks = {rid: Track(**c) for rid in robot_ids}

    def update(self, t, observations):
        for o in observations:
            if o.robot_id in self.tracks:
                self.tracks[o.robot_id].update(t, (o.x, o.y), o.heading_deg)

    def state(self, t):
        """Robots seen within forget_after_s, as plain dicts for the output message."""
        out = []
        for rid, tr in sorted(self.tracks.items()):
            age = tr.age(t)
            if age <= self.forget_after_s:
                out.append({"id": rid, "x": float(tr.pos[0]), "y": float(tr.pos[1]),
                            "heading": tr.heading, "vx": float(tr.vel[0]), "vy": float(tr.vel[1]),
                            "age": age, "heading_age": (round(tr.heading_age(t), 3)
                                                        if tr.heading is not None else None)})
        return out
