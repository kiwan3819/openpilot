#!/usr/bin/env python3
import json
import math
import os
import select
import socket
import threading
import numpy as np

from common.numpy_fast import clip, interp
from common.params import Params
from common.realtime import DT_MDL, sec_since_boot
from selfdrive.config import Conversions as CV

FOLLOW_GAP_TMP_PATH = "/tmp/follow_gap_level"
HUD_JSON_PATH = "/tmp/pilot_hud.json"

UDP_PORTS = (7707, 8433)
DISCOVERY_PORT = 7706
NAVI_TIMEOUT_S = 5.0
CAM_PASS_HOLD_M = 100.0
BUMP_PASS_HOLD_M = 12.0
CAM_PASS_HOLD_MAX_S = 25.0

# Follow gap profiles: level -> (T_FOLLOW [s], STOP_DISTANCE [m])
GAP_PROFILES = {
  1: (0.90, 5.5),
  2: (1.20, 6.0),
  3: (1.60, 6.5),
  4: (2.05, 7.5),
}

# TMAP / CarrotMan / NDA SDI camera type codes
BUMP_CAM_TYPES = {7, 22}
SCHOOL_CAM_TYPES = {19, 20, 21, 30}
SECTION_CAM_TYPES = {4, 5, 8}

# Common TMAP / CarrotMan / OPKR turn type codes
TOLL_TURN_TYPES = {35, 36, 153, 154}
IC_TURN_TYPES = {1, 2, 3, 4, 5, 6, 61, 62, 101, 102, 103, 104, 105, 106, 111, 112, 113, 114, 115, 116, 117, 118, 119}
LEFT_TURN_TYPES = {12, 16, 17}
RIGHT_TURN_TYPES = {13, 18, 19}
UTURN_TURN_TYPES = {14}


def _to_float(val, default=0.0):
  try:
    if val is None or val == "":
      return default
    return float(val)
  except Exception:
    return default


def _to_int(val, default=0):
  try:
    if val is None or val == "":
      return default
    return int(float(val))
  except Exception:
    return default


def _pick(data, keys, default=None):
  for k in keys:
    if k in data and data[k] is not None and data[k] != "":
      return data[k]
  return default


def _classify_turn(turn_raw):
  """Returns (label, target_speed_kph) or ('', 0.0)."""
  if turn_raw is None or turn_raw == "":
    return "", 0.0

  if isinstance(turn_raw, str) and not turn_raw.lstrip("-").isdigit():
    s = turn_raw.strip().lower()
    if any(k in s for k in ("toll", "hipass", "hi-pass", "tg")):
      return "TOLL", 40.0
    if any(k in s for k in ("ic", "jc", "exit", "ramp", "branch")):
      return "IC", 60.0
    if "uturn" in s or "u-turn" in s:
      return "UTURN", 30.0
    if "left" in s:
      return "LEFT", 35.0
    if "right" in s:
      return "RIGHT", 35.0
    return "", 0.0

  code = _to_int(turn_raw, 0)
  if code in TOLL_TURN_TYPES:
    return "TOLL", 40.0
  if code in IC_TURN_TYPES:
    return "IC", 60.0
  if code in UTURN_TURN_TYPES:
    return "UTURN", 30.0
  if code in LEFT_TURN_TYPES:
    return "LEFT", 35.0
  if code in RIGHT_TURN_TYPES:
    return "RIGHT", 35.0
  return "", 0.0


class NaviSpeedController:
  def __init__(self):
    self.params = Params()
    self.lock = threading.Lock()

    # Toggles (refreshed periodically)
    self.navi_enabled = self.params.get_bool("NaviSpeedLimitEnabled")
    self.navi_margin_5 = self.params.get_bool("NaviSpeedMargin5")
    self.curve_enabled = self.params.get_bool("VisionCurveDecel")
    self.gap_level = 2
    self._last_param_refresh = 0.0
    self._last_hud_write = 0.0

    # Live navi packet state (protected by self.lock)
    self.last_rx_t = 0.0
    self.road_limit_kph = 0.0
    self.cam_limit_kph = 0.0
    self.cam_dist_m = 0.0
    self.cam_type = 0
    self.cam_tag = ""
    self.section_limit_kph = 0.0
    self.section_dist_m = 0.0
    self.turn_tag = ""
    self.turn_target_kph = 0.0
    self.turn_dist_m = 0.0

    # Dead-reckoning & post-camera distance hold (100m for rear-facing cameras)
    self._last_update_t = sec_since_boot()
    self._cam_hold_dist_m = 0.0
    self._cam_hold_start_t = 0.0
    self._cam_hold_limit_kph = 0.0
    self._cam_hold_tag = ""
    self._prev_cam_dist_m = 0.0
    self._prev_cam_limit_kph = 0.0
    self._prev_cam_tag = ""

    # Vision curve state
    self._curv_smooth = 0.0
    self._curve_active = False
    self._curve_confirm_t = 0.0

    # Output speed smoother
    self._v_limit_smooth = 0.0
    self._v_limit_initialized = False

    # Latest HUD state
    self.active_reason = ""
    self.active_target_kph = 0
    self.required_decel = 0.0
    self._req_decel_smooth = 0.0
    self._steer_sat_target_kph = 0

    self._stop_event = threading.Event()
    self._rx_thread = threading.Thread(target=self._udp_loop, daemon=True)
    self._rx_thread.start()

  def _refresh_params(self, now):
    if now - self._last_param_refresh < 0.2:
      return
    self._last_param_refresh = now

    # Fast RAM file read for follow gap level
    gap = None
    try:
      if os.path.exists(FOLLOW_GAP_TMP_PATH):
        with open(FOLLOW_GAP_TMP_PATH, "r") as f:
          gap = int(f.read().strip())
    except Exception:
      gap = None

    if gap is None:
      try:
        gap = int(self.params.get("FollowGapLevel", encoding="utf8") or "2")
      except Exception:
        gap = 2
    self.gap_level = max(1, min(4, gap))

    # Refresh toggles every ~1s via cheap modulo check
    if int(now * 5) % 5 == 0:
      try:
        self.navi_enabled = self.params.get_bool("NaviSpeedLimitEnabled")
        self.navi_margin_5 = self.params.get_bool("NaviSpeedMargin5")
        self.curve_enabled = self.params.get_bool("VisionCurveDecel")
      except Exception:
        pass

  def set_steer_sat_hud(self, target_kph):
    self._steer_sat_target_kph = int(target_kph) if target_kph > 0 else 0

  def get_gap_profile(self):
    return GAP_PROFILES.get(self.gap_level, GAP_PROFILES[2])

  def _parse_packet(self, raw_bytes):
    try:
      text = raw_bytes.decode("utf-8", errors="ignore").strip()
      if not text or not text.startswith("{"):
        return
      payload = json.loads(text)
      if not isinstance(payload, dict):
        return
      if isinstance(payload.get("resp"), dict):
        payload = payload["resp"]
      elif isinstance(payload.get("data"), dict):
        payload = payload["data"]

      road_limit = _to_float(_pick(payload, ("road_limit_speed", "nRoadLimitSpeed", "roadLimitSpeed")), 0.0)
      cam_limit = _to_float(_pick(payload, ("cam_limit_speed", "nSdiSpeedLimit", "xSpdLimit", "limit_speed", "speed_limit")), 0.0)
      cam_dist = _to_float(_pick(payload, ("cam_limit_speed_left_dist", "nSdiDist", "xSpdDist", "camera_dist", "cam_dist")), 0.0)
      cam_type_raw = _pick(payload, ("cam_type", "nSdiType", "xSpdType", "camera_type"), 0)

      # Secondary SDI camera (CarrotMan nSdiPlus*)
      cam2_limit = _to_float(_pick(payload, ("nSdiPlusSpeedLimit",)), 0.0)
      cam2_dist = _to_float(_pick(payload, ("nSdiPlusDist",)), 0.0)
      cam2_type = _to_int(_pick(payload, ("nSdiPlusType",)), 0)
      if cam_dist <= 0.0 and cam2_dist > 0.0:
        cam_limit = cam2_limit
        cam_dist = cam2_dist
        cam_type_raw = cam2_type

      section_limit = _to_float(_pick(payload, ("section_limit_speed", "nSdiBlockSpeed", "sectionSpeed")), 0.0)
      section_dist = _to_float(_pick(payload, ("section_left_dist", "nSdiBlockDist", "sectionDist")), 0.0)

      turn_raw = _pick(payload, ("turn_info", "nTBTTurnType", "nTBTType", "xTurnInfo"))
      turn_dist = _to_float(_pick(payload, ("turn_dist", "nTBTDist", "xDistToTurn")), 0.0)
      turn_tag, turn_target = _classify_turn(turn_raw)

      cam_type_str = str(cam_type_raw).lower() if isinstance(cam_type_raw, str) else ""
      cam_type = _to_int(cam_type_raw, 0)
      is_bump = (cam_type in BUMP_CAM_TYPES) or ("bump" in cam_type_str)
      is_school = (cam_type in SCHOOL_CAM_TYPES) or ("school" in cam_type_str)
      is_section = (cam_type in SECTION_CAM_TYPES) or (section_limit > 0.0 and section_dist > 0.0)

      cam_tag = ""
      if is_bump and cam_dist > 0.0:
        cam_tag = "BUMP"
        if cam_limit <= 0.0:
          cam_limit = 30.0
      elif is_school and (cam_limit > 0.0 or cam_dist > 0.0):
        cam_tag = "ZONE"
        if cam_limit <= 0.0:
          cam_limit = 30.0
      elif is_section:
        cam_tag = "AVG"
      elif cam_limit > 0.0 and cam_dist > 0.0:
        cam_tag = "CAM"
      elif road_limit > 0.0:
        cam_tag = "LIMIT"

      # Sanity bounds (ignore corrupted or bogus < 20 km/h / > 160 km/h values)
      if road_limit < 20.0 or road_limit > 160.0:
        road_limit = 0.0
      if cam_limit < 20.0 or cam_limit > 160.0:
        cam_limit = 0.0
      if section_limit < 20.0 or section_limit > 160.0:
        section_limit = 0.0
      if cam_dist < 0.0 or cam_dist > 5000.0:
        cam_dist = 0.0
      if section_dist < 0.0 or section_dist > 50000.0:
        section_dist = 0.0
      if turn_dist < 0.0 or turn_dist > 5000.0:
        turn_dist = 0.0
      if cam_tag in ("CAM", "BUMP", "ZONE") and (cam_limit <= 0.0 or cam_dist <= 0.0):
        cam_limit = 0.0
        cam_dist = 0.0
        cam_tag = "LIMIT" if road_limit >= 20.0 else ""
      elif cam_tag == "AVG" and (section_limit <= 0.0 or section_dist <= 0.0):
        section_limit = 0.0
        section_dist = 0.0
        cam_tag = "LIMIT" if road_limit >= 20.0 else ""

      now = sec_since_boot()
      with self.lock:
        self.last_rx_t = now
        self.road_limit_kph = road_limit
        self.cam_limit_kph = cam_limit
        self.cam_dist_m = cam_dist
        self.cam_type = cam_type
        self.cam_tag = cam_tag
        self.section_limit_kph = section_limit
        self.section_dist_m = section_dist
        self.turn_tag = turn_tag
        self.turn_target_kph = turn_target
        self.turn_dist_m = turn_dist
    except Exception:
      pass

  def _udp_loop(self):
    sockets = []
    for port in UDP_PORTS:
      try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
          sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except Exception:
          pass
        sock.bind(("0.0.0.0", port))
        sock.setblocking(False)
        sockets.append(sock)
      except Exception:
        pass

    beacon_sock = None
    try:
      beacon_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
      beacon_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
      beacon_sock.setblocking(False)
    except Exception:
      beacon_sock = None

    last_beacon_t = 0.0
    beacon_payload = json.dumps({"cmd": "hello", "port": 7707, "app": "pilot_custom"}).encode("utf-8")

    while not self._stop_event.is_set():
      try:
        if sockets:
          readable, _, _ = select.select(sockets, [], [], 0.25)
          for sock in readable:
            while True:
              try:
                data, _ = sock.recvfrom(4096)
                if data:
                  self._parse_packet(data)
              except BlockingIOError:
                break
              except Exception:
                break
        else:
          self._stop_event.wait(0.5)

        now = sec_since_boot()
        if beacon_sock is not None and (now - last_beacon_t > 3.0):
          last_beacon_t = now
          try:
            beacon_sock.sendto(beacon_payload, ("255.255.255.255", DISCOVERY_PORT))
          except Exception:
            pass
      except Exception:
        self._stop_event.wait(0.25)

  def _compute_vision_curve_speed(self, v_ego, v_cruise, md, dt):
    # Only skip entering a new curve below 8 m/s; if already inside a curve, hold smoothly down to 5 m/s
    # until the road actually straightens so the car never shuts off curve control and floors gas mid-turn
    if (not self.curve_enabled) or v_ego < (5.0 if self._curve_active else 8.0):
      self._curv_smooth *= 0.8
      self._curve_active = False
      self._curve_confirm_t = 0.0
      return v_cruise

    try:
      # pycapnp DynamicListReader does not support Python slicing directly; convert to list first
      vel_x = list(md.velocity.x)
      yaw_rate = list(md.orientationRate.z)
      if len(vel_x) < 20 or len(yaw_rate) < 20:
        return v_cruise

      # Use reliable near-to-mid horizon only (4:20) and 80th percentile to reject distant horizon noise
      v_arr = np.maximum(np.array(vel_x[4:20], dtype=np.float32), 2.0)
      yr_arr = np.abs(np.array(yaw_rate[4:20], dtype=np.float32))
      curvs = yr_arr / v_arr
      curv_peak = float(np.percentile(curvs, 80))
    except Exception:
      return v_cruise

    self._curv_smooth = 0.88 * self._curv_smooth + 0.12 * curv_peak
    if self._curv_smooth < 2e-4:
      self._curve_active = False
      self._curve_confirm_t = 0.0
      return v_cruise

    # Ignore gentle highway sweepers (only trigger on genuine tight curves / IC ramps)
    a_lat_max = interp(v_ego, [6.0, 20.0, 35.0], [1.80, 2.15, 2.40])
    v_curve = math.sqrt(a_lat_max / self._curv_smooth)
    v_curve = max(v_curve, 7.8)  # floor at ~28 km/h

    if self._curve_active:
      if v_curve > v_cruise - 0.5 and self._curv_smooth < 0.0045:
        self._curve_active = False
        self._curve_confirm_t = 0.0
        return v_cruise
      return min(v_cruise, v_curve)
    else:
      # Require >= 6 km/h speed reduction sustained for 0.8s so gentle bends / road jitter never trigger phantom braking
      if v_curve < v_cruise - 1.7:
        self._curve_confirm_t += dt
        if self._curve_confirm_t >= 0.8:
          self._curve_active = True
          return min(v_cruise, v_curve)
      else:
        self._curve_confirm_t = max(0.0, self._curve_confirm_t - 2.0 * dt)
      return v_cruise

  def _kinematic_speed_cap(self, target_kph, dist_m, margin_mult=1.0, buffer_m=35.0, decel=1.1):
    v_target = (target_kph * margin_mult) * CV.KPH_TO_MS
    d_eff = max(dist_m - buffer_m, 0.0)
    return math.sqrt(max(v_target * v_target + 2.0 * decel * d_eff, 0.0))

  def update(self, v_ego, v_cruise, acc_active, gas_pressed, md):
    now = sec_since_boot()
    dt = clip(now - self._last_update_t, 0.0, 0.2)
    self._last_update_t = now
    self._refresh_params(now)

    # Read and dead-reckon live navi data
    with self.lock:
      navi_ok = (self.last_rx_t > 0.0) and ((now - self.last_rx_t) < NAVI_TIMEOUT_S)
      if navi_ok:
        if self.cam_dist_m > 0.0:
          self.cam_dist_m = max(0.0, self.cam_dist_m - v_ego * dt)
        if self.section_dist_m > 0.0:
          self.section_dist_m = max(0.0, self.section_dist_m - v_ego * dt)
        if self.turn_dist_m > 0.0:
          self.turn_dist_m = max(0.0, self.turn_dist_m - v_ego * dt)
        road_limit_kph = self.road_limit_kph
        cam_limit_kph = self.cam_limit_kph
        cam_dist_m = self.cam_dist_m
        cam_tag = self.cam_tag
        section_limit_kph = self.section_limit_kph
        section_dist_m = self.section_dist_m
        turn_tag = self.turn_tag
        turn_target_kph = self.turn_target_kph
        turn_dist_m = self.turn_dist_m
      else:
        road_limit_kph = 0.0
        cam_limit_kph = 0.0
        cam_dist_m = 0.0
        cam_tag = ""
        section_limit_kph = 0.0
        section_dist_m = 0.0
        turn_tag = ""
        turn_target_kph = 0.0
        turn_dist_m = 0.0

    # Highway false-bump defense: ignore screen/UDP speed-bump alerts above 80 km/h (22.2 m/s)
    if v_ego > 22.2:
      if cam_tag == "BUMP":
        cam_limit_kph = 0.0
        cam_dist_m = 0.0
        cam_tag = "LIMIT" if road_limit_kph >= 20.0 else ""
      if self._cam_hold_tag == "BUMP":
        self._cam_hold_dist_m = 0.0

    margin_mult = 1.05 if self.navi_margin_5 else 1.0
    v_cap = v_cruise
    reason = ""
    target_kph_disp = 0
    req_decel = 0.0

    # 1) Vision curve speed control (always gentle, never hard braking)
    v_curve = self._compute_vision_curve_speed(v_ego, v_cruise, md, dt)
    if v_curve < v_cap - 0.3:
      v_cap = v_curve
      reason = "CURVE"
      target_kph_disp = int(round(v_curve * CV.MS_TO_KPH))
      if v_ego > v_curve + 0.20:
        req_decel = max(req_decel, interp(v_ego - v_curve, [0.20, 1.5, 4.0], [0.0, 0.35, 0.68]))

    # Update post-camera distance hold countdown (canceled immediately if driver presses gas)
    if gas_pressed:
      self._cam_hold_dist_m = 0.0
    elif self._cam_hold_dist_m > 0.0:
      self._cam_hold_dist_m = max(0.0, self._cam_hold_dist_m - max(v_ego, 0.0) * dt)
      if (now - self._cam_hold_start_t) > CAM_PASS_HOLD_MAX_S:
        self._cam_hold_dist_m = 0.0

    # 2) Navi speed limit / camera / section / bump / turn pre-deceleration
    if self.navi_enabled and navi_ok:
      # Latch 100m post-pass hold for cameras/school zones (8m for bumps) to cover rear-facing enforcement
      if cam_limit_kph > 0.0 and 0.0 < cam_dist_m <= 25.0:
        hold_m = BUMP_PASS_HOLD_M if (cam_tag == "BUMP") else CAM_PASS_HOLD_M
        self._cam_hold_dist_m = hold_m + cam_dist_m
        self._cam_hold_start_t = now
        self._cam_hold_limit_kph = cam_limit_kph
        self._cam_hold_tag = cam_tag or "CAM"
      elif (cam_limit_kph <= 0.0 or cam_dist_m <= 0.0) and self._prev_cam_limit_kph > 0.0 and 0.0 < self._prev_cam_dist_m <= (140.0 if self._prev_cam_tag == "BUMP" else 65.0):
        # Camera passed between GPS updates (or Naver bump banner vanished early): still latch full distance hold
        hold_m = BUMP_PASS_HOLD_M if (self._prev_cam_tag == "BUMP") else CAM_PASS_HOLD_M
        if self._cam_hold_dist_m <= 0.0:
          self._cam_hold_dist_m = hold_m + self._prev_cam_dist_m
          self._cam_hold_start_t = now
          self._cam_hold_limit_kph = self._prev_cam_limit_kph
          self._cam_hold_tag = self._prev_cam_tag or "CAM"

      self._prev_cam_dist_m = cam_dist_m if cam_limit_kph > 0.0 else 0.0
      self._prev_cam_limit_kph = cam_limit_kph if cam_dist_m > 0.0 else 0.0
      self._prev_cam_tag = cam_tag if (cam_limit_kph > 0.0 and cam_dist_m > 0.0) else ""

      # Active camera / bump / school zone (gentle early slowdown, never abrupt hard braking)
      if cam_limit_kph > 0.0 and cam_dist_m > 0.0:
        is_bump = (cam_tag == "BUMP")
        cam_mult = 1.0 if is_bump else margin_mult
        v_cam = self._kinematic_speed_cap(
          cam_limit_kph,
          cam_dist_m,
          margin_mult=cam_mult,
          buffer_m=(35.0 if is_bump else 95.0),
          decel=(0.28 if is_bump else 0.28),
        )
        if v_cam < v_cap - 0.2:
          v_cap = v_cam
          reason = cam_tag if cam_tag else "CAM"
          target_kph_disp = int(round(cam_limit_kph * cam_mult))
          v_cam_target = (cam_limit_kph * cam_mult) * CV.KPH_TO_MS
          dv_cam = v_ego - v_cam_target
          if dv_cam > 0.0:
            d_rem = max(cam_dist_m - (15.0 if is_bump else 45.0), 12.0 if is_bump else 15.0)
            kin_decel = (v_ego * v_ego - v_cam_target * v_cam_target) / (2.0 * d_rem)
            # Feather decel smoothly to 0 in the last ~5 km/h so speed lands on target with zero undershoot
            near_fade = interp(dv_cam, [0.0, 0.4, 1.5], [0.0, 0.28, 1.0])
            base_decel = kin_decel * near_fade + (0.10 if is_bump else 0.08) * near_fade
            if is_bump and cam_dist_m <= 135.0:
              base_decel = max(base_decel, interp(dv_cam, [0.0, 0.6, 2.5], [0.0, 0.20, 0.48]))
            max_nav_decel = 1.00 if is_bump else 1.15
            req_decel = max(req_decel, clip(base_decel, 0.0, max_nav_decel))

      # Post-camera 100m rear-enforcement hold (runs even if next camera is far ahead)
      if self._cam_hold_dist_m > 0.0 and self._cam_hold_limit_kph > 0.0:
        hold_is_bump = (self._cam_hold_tag == "BUMP")
        hold_mult = 1.0 if hold_is_bump else margin_mult
        v_hold = (self._cam_hold_limit_kph * hold_mult) * CV.KPH_TO_MS
        if v_hold < v_cap - 0.2:
          v_cap = v_hold
          reason = "BUMP" if hold_is_bump else "REAR"
          target_kph_disp = int(round(self._cam_hold_limit_kph * hold_mult))
          if v_ego > v_hold + 0.10:
            max_h = 0.95 if hold_is_bump else 1.15
            req_decel = max(req_decel, interp(v_ego - v_hold, [0.10, 1.0, 3.0, 5.5], [0.0, 0.30, 0.70, max_h]))

      # Section average speed control
      if section_limit_kph > 0.0 and section_dist_m > 0.0:
        v_sec = (section_limit_kph * margin_mult) * CV.KPH_TO_MS
        if v_sec < v_cap - 0.2:
          v_cap = v_sec
          reason = "AVG"
          target_kph_disp = int(round(section_limit_kph * margin_mult))
          if v_ego > v_sec + 0.10:
            req_decel = max(req_decel, interp(v_ego - v_sec, [0.10, 1.0, 3.0, 5.5], [0.0, 0.30, 0.75, 1.15]))

      # Turn / IC / Tollgate early pre-deceleration within 500m
      if turn_target_kph > 0.0 and 0.0 < turn_dist_m <= 500.0:
        v_turn = self._kinematic_speed_cap(
          turn_target_kph,
          turn_dist_m,
          margin_mult=1.0,
          buffer_m=55.0,
          decel=0.45,
        )
        if v_turn < v_cap - 0.3:
          v_cap = v_turn
          reason = turn_tag if turn_tag else "TURN"
          target_kph_disp = int(round(turn_target_kph))

    # Smooth output limit so transitions glide smoothly without jerking or creating an MPC wall
    if (not acc_active) or gas_pressed or (not self._v_limit_initialized):
      self._v_limit_smooth = v_cruise
      self._v_limit_initialized = True
    else:
      self._v_limit_smooth = min(self._v_limit_smooth, v_cruise)
      if v_cap < self._v_limit_smooth:
        if self._v_limit_smooth > max(v_ego, v_cap) + 0.5:
          self._v_limit_smooth = max(v_ego, v_cap)
        drop_rate = 0.75 if (reason == "CURVE") else (0.95 if (reason == "BUMP") else 1.05)
        self._v_limit_smooth = max(v_cap, self._v_limit_smooth - drop_rate * DT_MDL)
      else:
        self._v_limit_smooth = min(v_cap, self._v_limit_smooth + 1.4 * DT_MDL)

    v_out = min(v_cruise, max(self._v_limit_smooth, 0.0))

    # Determine displayed speed limit sign (camera > section > road limit)
    disp_limit = 0
    disp_cam_dist = 0
    disp_cam_tag = ""
    if navi_ok:
      if cam_limit_kph > 0.0 and cam_dist_m > 0.0:
        disp_limit = int(round(cam_limit_kph))
        disp_cam_dist = int(round(cam_dist_m))
        disp_cam_tag = cam_tag or "CAM"
      elif self._cam_hold_dist_m > 0.0 and self._cam_hold_limit_kph > 0.0:
        disp_limit = int(round(self._cam_hold_limit_kph))
        disp_cam_dist = int(round(self._cam_hold_dist_m))
        disp_cam_tag = "BUMP" if (self._cam_hold_tag == "BUMP") else "REAR"
      elif section_limit_kph > 0.0 and section_dist_m > 0.0:
        disp_limit = int(round(section_limit_kph))
        disp_cam_dist = int(round(section_dist_m))
        disp_cam_tag = "AVG"
      elif road_limit_kph > 0.0:
        disp_limit = int(round(road_limit_kph))
        disp_cam_dist = 0
        disp_cam_tag = "LIMIT"

    is_slowing = (v_out < v_cruise - 0.4) and bool(reason)
    self.active_reason = reason if is_slowing else ""
    self.active_target_kph = target_kph_disp if is_slowing else 0
    target_req = req_decel if is_slowing else 0.0
    if (not acc_active) or gas_pressed:
      self._req_decel_smooth = 0.0
    elif target_req > self._req_decel_smooth:
      ramp_up = 0.025 if (reason == "CURVE") else 0.030
      self._req_decel_smooth = min(target_req, self._req_decel_smooth + ramp_up)
    else:
      self._req_decel_smooth = max(target_req, self._req_decel_smooth - 0.055)
    self.required_decel = self._req_decel_smooth if is_slowing else 0.0

    # Publish compact HUD state at 5Hz
    if now - self._last_hud_write >= 0.2:
      self._last_hud_write = now
      hud_reason = self.active_reason
      hud_target = self.active_target_kph
      if not hud_reason and self._steer_sat_target_kph > 0:
        hud_reason = "TORQ"
        hud_target = self._steer_sat_target_kph
      hud_payload = {
        "gap": int(self.gap_level),
        "navi_ok": bool(navi_ok and self.navi_enabled),
        "speed_limit": int(disp_limit),
        "cam_dist": int(disp_cam_dist),
        "cam_tag": disp_cam_tag,
        "active_target": int(hud_target),
        "active_reason": hud_reason,
        "turn_tag": turn_tag if (navi_ok and 0.0 < turn_dist_m <= 600.0) else "",
        "turn_dist": int(round(turn_dist_m)) if (navi_ok and 0.0 < turn_dist_m <= 600.0) else 0,
        "curve_active": bool(self._curve_active),
      }
      try:
        tmp_path = HUD_JSON_PATH + ".tmp"
        with open(tmp_path, "w") as f:
          json.dump(hud_payload, f, separators=(",", ":"))
        os.replace(tmp_path, HUD_JSON_PATH)
      except Exception:
        pass

    return v_out
