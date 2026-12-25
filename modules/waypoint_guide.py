"""waypoint_guide.py — Opsi 2a: waypoint lokal NED + ALOS/ILOS ringan.

Frame lokal: origin = posisi jangkar saat start; s = sumbu utara/leg-1,
d = sumbu timur (kanan). Untuk Track A, track_sign=-1 mencerminkan target d.
Kontrol lintas-track ada di Rust (alos_step); modul ini hanya memilih target
waypoint, memicu corner, dan menyediakan handover visual.
"""
import math

from . import rust_core as rc

# Koordinat relatif titik jangkar start nominal (2.5, 4.5), heading leg-1 utara.
# Nilai d adalah basis Track B; ALOS mengalikan track_sign untuk Track A.
CORNER1_WPS = ((17.5, 0.0), (17.5, 3.5), (17.5, 6.0),
               (18.5, 9.0), (18.5, 11.3), (17.9, 14.0))
CORNER2_WPS = ((12.8, 18.8),)
POST_GATE10_WPS = (
    (5.5, 19.0),    # gate10 center: (21.5, 10.0) -> (s=y-4.5, d=x-2.5)
    (2.5, 17.3),    # mission_green_box (19.8, 7.0)
    (0.8, 17.8),    # approach green box setelah lewat
    (0.1, 19.0),    # mission_blue_box (21.5, 4.6)
    (-0.8, 15.0),   # keluar area blue box menuju dock
    (-1.8, 4.0),    # pendekatan dock dari utara
    (-2.4, 0.6),    # dock_blue_1..3 + platform (x~3.1, y~2.0)
)


class WaypointGuide:
    def __init__(self, config):
        self.config = config
        self.cfg = dict(getattr(config, 'CORNER_2A', {}) or {})
        self.enabled = bool(self.cfg.get('enabled', True))
        self.sign = -1 if str(getattr(config, 'TRACK', 'B')).upper() == 'A' else 1
        self.alos = rc.ALOSCore(config, track_sign=self.sign)
        self.anchor_lat = None
        self.anchor_lon = None
        self.leg_heading = 0.0
        self.s = 0.0
        self.d = 0.0
        self.gps_age_s = 0.0
        self.pos_valid = False
        self.corner_done = [False, False]
        self.corner_queue = []
        self.wp_idx = 0
        self.seg_start = (0.0, 0.0)
        self.mission_route = False
        self.mission_wp_idx = 0
        self.post_gate10_entered = False
        self._last_yaw_cmd = 0.0
        self._last_thrust = 0.0
        self._last_mode = 0
        self._last_target = None

    # -------------------------------------------------------------- posisi
    def set_anchor(self, now, yaw_ned, lat, lon):
        if self.anchor_lat is not None:
            return
        if lat is None or lon is None:
            return
        self.anchor_lat, self.anchor_lon = float(lat), float(lon)
        # Frame waypoint memakai sumbu NED arena (leg-1 = utara), bukan yaw awal
        # kapal yang bisa punya offset kompas; offset yaw awal membuat s/d melenceng
        # saat leg timur (mis. 6 deg -> +1.4 m palsu di s setelah 14 m ke timur).
        self.leg_heading = 0.0
        self.s = 0.0
        self.d = 0.0
        self.alos.reset(0.0, 0.0, float(now))

    def update_position(self, lat, lon, gps_age_s):
        self.gps_age_s = max(0.0, float(gps_age_s)) if math.isfinite(float(gps_age_s)) else 1e9
        self.pos_valid = (self.anchor_lat is not None and lat is not None and lon is not None
                          and self.gps_age_s <= float(self.cfg.get('gps_stale_s', 1.0)))
        if self.anchor_lat is None or lat is None or lon is None:
            return False
        try:
            dist, bearing = rc.distance_bearing(
                self.anchor_lat, self.anchor_lon, float(lat), float(lon))
        except Exception:
            self.pos_valid = False
            return False
        if not math.isfinite(dist) or not math.isfinite(bearing):
            self.pos_valid = False
            return False
        north = dist * math.cos(bearing)
        east = dist * math.sin(bearing)
        ch, sh = math.cos(self.leg_heading), math.sin(self.leg_heading)
        self.s = north * ch + east * sh
        self.d = east * ch - north * sh
        return True

    def set_local(self, s, d, pos_valid=True):
        """Untuk unit test deterministik."""
        self.s, self.d, self.pos_valid = float(s), float(d), bool(pos_valid)

    # -------------------------------------------------------------- target
    def _next_route_target(self):
        """Return (target_s, target_d_base, tag) atau None."""
        if self.corner_queue:
            ts, td = self.corner_queue[0]
            return ts, td, 'corner'
        if self.mission_route:
            if self.mission_wp_idx >= len(POST_GATE10_WPS):
                return None
            ts, td = POST_GATE10_WPS[self.mission_wp_idx]
            return ts, td, 'mission'
        if not self.corner_done[0]:
            return 17.5, 0.0, 'leg1'
        if not self.corner_done[1]:
            return 12.8, 18.8, 'leg2'
        return 5.2, 18.8, 'leg3'

    def maybe_trigger_corners(self, target_lost_s):
        if not self.enabled:
            return False
        lost = max(0.0, float(target_lost_s)) if math.isfinite(float(target_lost_s)) else 0.0
        thr = float(self.cfg.get('corner_lost_s', 0.35))
        changed = False
        dprog = self.d * self.sign
        if (not self.corner_done[0] and self.s >= 12.5 and lost >= thr):
            self.corner_done[0] = True
            self.corner_queue = list(CORNER1_WPS)
            self.alos.reset(self.s, self.d, 0.0)
            self.seg_start = (self.s, self.d)
            changed = True
        if (self.corner_done[0] and not self.corner_done[1]
                and not self.corner_queue and dprog >= 14.0
                and lost >= thr):
            self.corner_done[1] = True
            self.corner_queue = list(CORNER2_WPS)
            self.alos.reset(self.s, self.d, 0.0)
            self.seg_start = (self.s, self.d)
            changed = True
        return changed

    def advance_progress(self):
        """Maju-kan queue waypoint yang sudah tercapai walau vision sedang aktif."""
        if not self.enabled or not self.pos_valid:
            return False
        accept = float(self.cfg.get('wp_accept_r_m', 1.2))
        changed = False
        while self.corner_queue:
            ts, td = self.corner_queue[0]
            if math.hypot(ts - self.s, td * self.sign - self.d) <= accept:
                self.corner_queue.pop(0)
                self.seg_start = (self.s, self.d)
                changed = True
            else:
                break
        if self.mission_route and self.mission_wp_idx < len(POST_GATE10_WPS) - 1:
            ts, td = POST_GATE10_WPS[self.mission_wp_idx]
            if math.hypot(ts - self.s, td * self.sign - self.d) <= accept:
                self.mission_wp_idx += 1
                self.seg_start = (self.s, self.d)
                changed = True
        return changed

    def skip_to_dock(self):
        """Setelah foto box biru, langsung ikuti waypoint keluar menuju dock."""
        if not self.mission_route:
            self.enter_post_gate10()
        if self.mission_wp_idx < 4:
            self.mission_wp_idx = 4
            self.seg_start = (self.s, self.d)
            self.alos.reset(self.s, self.d, 0.0)

    def enter_post_gate10(self):
        if self.post_gate10_entered:
            return
        self.post_gate10_entered = True
        self.mission_route = True
        self.corner_queue = []
        self.mission_wp_idx = 0
        self.alos.reset(self.s, self.d, 0.0)
        self.seg_start = (self.s, self.d)

    def target_for_mission_state(self):
        """Target lokal untuk fase search box/dock (handover visual tetap prioritas)."""
        if not self.mission_route:
            self.enter_post_gate10()
        return self._next_route_target()

    # -------------------------------------------------------------- step
    def step(self, current_yaw, dt, now, target_lost_s=0.0, force_target=None):
        if not self.enabled:
            return None
        self.maybe_trigger_corners(target_lost_s)
        if force_target is not None:
            ts, td, tag = force_target
        else:
            tgt = self._next_route_target()
            if tgt is None:
                return None
            ts, td, tag = tgt
        accept = float(self.cfg.get('wp_accept_r_m', 1.2))
        # advance waypoint jika sudah dalam radius (kecuali target terakhir mission)
        dist = math.hypot(ts - self.s, td * self.sign - self.d)
        if dist <= accept:
            if self.corner_queue:
                self.corner_queue.pop(0)
                self.seg_start = (self.s, self.d)
                tgt = self._next_route_target()
                if tgt is None:
                    self.alos.reset(self.s, self.d, float(now))
                    return None
                ts, td, tag = tgt
            elif self.mission_route:
                if self.mission_wp_idx < len(POST_GATE10_WPS) - 1:
                    self.mission_wp_idx += 1
                    self.seg_start = (self.s, self.d)
                    ts, td = POST_GATE10_WPS[self.mission_wp_idx]
                    tag = 'mission'
                else:
                    self._last_thrust = 0.0
                    self._last_yaw_cmd = self.alos.state.yaw_cmd
                    self._last_mode = 4
                    return {"code": 4, "thrust": 0.0, "yaw": float(current_yaw),
                            "target": (ts, td), "tag": tag, "psi_leg": self.leg_heading,
                            "mode": 4}
        # heading segmen dari seg_start ke target (base d * sign)
        seg_ds = ts - self.seg_start[0]
        seg_dd = td * self.sign - self.seg_start[1]
        psi_leg = (math.atan2(seg_dd, seg_ds) if (abs(seg_ds) + abs(seg_dd) > 1e-6)
                   else self.leg_heading)
        out = self.alos.step(self.s, self.d, float(current_yaw), ts, td, psi_leg,
                             dt, 1 if self.pos_valid else 0, self.gps_age_s,
                             target_lost_s, now)
        self._last_yaw_cmd = out['yaw']
        self._last_thrust = out['thrust']
        self._last_mode = out['mode']
        self._last_target = (ts, td, tag, psi_leg)
        return {"code": out['code'], "thrust": out['thrust'], "yaw": out['yaw'],
                "target": (ts, td), "tag": tag, "psi_leg": psi_leg,
                "mode": out['mode']}

    def heading_cone_ok(self, current_yaw, target_yaw=None):
        psi = self.leg_heading if target_yaw is None else target_yaw
        return self.alos.heading_cone_ok(
            float(current_yaw), float(psi),
            float(self.cfg.get('heading_cone_deg', 45.0)))

    def leg_heading_for(self):
        tgt = self._next_route_target()
        if tgt is None:
            return self.leg_heading
        ts, td, _ = tgt
        seg_ds = ts - self.seg_start[0]
        seg_dd = td * self.sign - self.seg_start[1]
        if abs(seg_ds) + abs(seg_dd) <= 1e-6:
            return self.leg_heading
        return math.atan2(seg_dd, seg_ds)

    def near_gate10(self):
        return self.s <= 6.2 and self.d * self.sign >= 18.4

    @property
    def last(self):
        return {"yaw": self._last_yaw_cmd, "thrust": self._last_thrust,
                "mode": self._last_mode, "target": self._last_target}
