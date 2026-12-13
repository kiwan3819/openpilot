#!/usr/bin/env python3
import math
import numpy as np
from common.numpy_fast import clip, interp

import cereal.messaging as messaging
from common.realtime import DT_MDL, sec_since_boot
from selfdrive.modeld.constants import T_IDXS
from selfdrive.config import Conversions as CV
from selfdrive.controls.lib.longcontrol import LongCtrlState
from selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from selfdrive.controls.lib.drive_helpers import V_CRUISE_MAX, CONTROL_N
from selfdrive.controls.lib.navi_speed_controller import NaviSpeedController
from selfdrive.swaglog import cloudlog
from common.params import Params

LON_MPC_STEP = 0.2  # first step is 0.2s
AWARENESS_DECEL = -0.2  # car smoothly decel at .2m/s^2 when user is distracted
A_CRUISE_MIN = -3.2
_HIGHER_MAX_ACCEL = Params().get_bool('HigherMaxAccel')
_FAST_START = Params().get_bool('FastStartEnabled')
if _HIGHER_MAX_ACCEL:
  A_CRUISE_MAX_VALS = [1.7, 1.9, 1.9, 2.0, 2.1] if _FAST_START else [1.2, 1.7, 1.8, 2.0, 2.1]
  A_CRUISE_MAX_BP = [0., 5., 11., 24., 37.]
elif _FAST_START:
  # Crisp standstill launch, responsive city re-accel, and confident open-road highway recovery
  A_CRUISE_MAX_VALS = [1.75, 1.85, 1.55, 1.35, 1.15, 0.95]
  A_CRUISE_MAX_BP = [0., 3.5, 7.0, 14.0, 24.0, 37.0]
else:
  A_CRUISE_MAX_VALS = [1.2, 1.2, 0.8, 0.6]
  A_CRUISE_MAX_BP = [0., 15., 25., 40.]

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]


def get_max_accel(v_ego):
  return interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)


def limit_accel_in_turns(v_ego, angle_steers, a_target, CP):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """

  a_total_max = interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


class Planner:
  def __init__(self, CP, init_v=0.0, init_a=0.0):
    self.CP = CP
    self.mpc = LongitudinalMpc()
    self.navi_ctrl = NaviSpeedController()
    self.params = Params()
    self.fast_start = self.params.get_bool('FastStartEnabled')
    self.overtake_boost = self.params.get_bool('OvertakeBoostEnabled')
    self.steer_sat_slowdown = self.params.get_bool('SteerSatSlowdownEnabled')
    self._last_param_check_t = 0.0
    self._lane_change_boost_until = 0.0
    self._steer_sat_level = 0.0

    self.fcw = False

    self.v_desired = init_v
    self.a_desired = init_a
    self.a_max_smooth = 1.0
    self._navi_decel_cap = 0.0
    self.alpha = np.exp(-DT_MDL / 2.0)

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    a_ego = sm['carState'].aEgo

    v_cruise_kph = sm['controlsState'].vCruise
    v_cruise_kph = min(v_cruise_kph, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS

    long_control_state = sm['controlsState'].longControlState
    force_slow_decel = sm['controlsState'].forceDecel

    acc_active = (long_control_state != LongCtrlState.off) and sm['carState'].cruiseState.enabled
    v_cruise_eff = self.navi_ctrl.update(v_ego, v_cruise, acc_active, sm['carState'].gasPressed, sm['modelV2'])
    t_follow, stop_dist = self.navi_ctrl.get_gap_profile()

    prev_accel_constraint = True
    if long_control_state == LongCtrlState.off or sm['carState'].gasPressed:
      self.v_desired = v_ego
      self.a_desired = a_ego
      # Smoothly changing between accel trajectory is only relevant when OP is driving
      prev_accel_constraint = False

    # Prevent divergence, smooth in current v_ego
    self.v_desired = self.alpha * self.v_desired + (1 - self.alpha) * v_ego
    self.v_desired = max(0.0, self.v_desired)

    accel_limits = [A_CRUISE_MIN, get_max_accel(v_ego)]
    now = sec_since_boot()
    if now - self._last_param_check_t >= 1.0:
      self._last_param_check_t = now
      try:
        self.overtake_boost = self.params.get_bool('OvertakeBoostEnabled')
        self.steer_sat_slowdown = self.params.get_bool('SteerSatSlowdownEnabled')
      except Exception:
        pass

    # Torque-saturation curve slowdown: if EPS hits steering limit in a curve, smoothly reduce speed
    # so lateral force (~v^2/R) drops and the vehicle completes the turn safely within its lane
    lat_active = False
    lat_output = 0.0
    lat_saturated = False
    try:
      lcs = sm['controlsState'].lateralControlState
      w = lcs.which()
      if w == 'pidState':
        lat_active = lcs.pidState.active
        lat_output = abs(lcs.pidState.output)
        lat_saturated = lcs.pidState.saturated
      elif w == 'indiState':
        lat_active = lcs.indiState.active
        lat_output = abs(lcs.indiState.output)
        lat_saturated = lcs.indiState.saturated
      elif w == 'lqrState':
        lat_active = lcs.lqrState.active
        lat_output = abs(lcs.lqrState.output)
        lat_saturated = lcs.lqrState.saturated
      elif w == 'angleState':
        lat_active = lcs.angleState.active
        lat_saturated = lcs.angleState.saturated
    except Exception:
      pass

    in_curve_sat = (
      self.steer_sat_slowdown and acc_active and lat_active
      and (not sm['carState'].gasPressed) and (not sm['carState'].steeringPressed)
      and v_ego > 8.3 and abs(sm['carState'].steeringAngleDeg) > 6.0
    )
    if in_curve_sat and (lat_saturated or lat_output >= 0.84):
      self._steer_sat_level = min(1.0, self._steer_sat_level + 0.12)
    elif in_curve_sat and lat_output >= 0.76:
      pass  # Hysteresis band prevents mid-curve gas/brake oscillation
    else:
      decay = 0.15 if (not in_curve_sat) else 0.06
      self._steer_sat_level = max(0.0, self._steer_sat_level - decay)

    steer_sat_decel = None
    if self._steer_sat_level > 0.15:
      v_sat_target = max(v_ego - 2.2 * self._steer_sat_level, 8.3)
      v_cruise_eff = min(v_cruise_eff, v_sat_target)
      steer_sat_decel = interp(self._steer_sat_level, [0.15, 0.50, 1.0], [-0.35, -0.85, -1.35])
      self.navi_ctrl.set_steer_sat_hud(int(round(v_sat_target * CV.MS_TO_KPH)))
    else:
      self.navi_ctrl.set_steer_sat_hud(0)

    # Safe 2-tier Overtake / Clear-Lane Pass Assist (4-gate safety: clear lane, no camera/curve, speed gap, turn limit)
    lead_one = sm['radarState'].leadOne
    if acc_active and v_ego >= 11.1 and (sm['carState'].leftBlinker or sm['carState'].rightBlinker):
      self._lane_change_boost_until = now + 6.0
    elif not acc_active:
      self._lane_change_boost_until = 0.0

    lane_clear_for_pass = (not lead_one.status) or (
      lead_one.dRel > max(40.0, 1.6 * v_ego) and lead_one.vLead > v_ego - 1.5
    )
    speed_gap = v_cruise_eff - v_ego
    boost_active = False
    swell_step = 0.09

    if acc_active and (not sm['carState'].gasPressed) and self.overtake_boost and (not self.navi_ctrl.active_reason) and (steer_sat_decel is None) and lane_clear_for_pass:
      if now < self._lane_change_boost_until and v_ego >= 11.1 and speed_gap >= 1.8:
        # Tier 1: Blinker / post-lane-change overtake boost, tapered cleanly near set speed to prevent overshoot
        boost_cap = interp(v_ego, [11.0, 22.0, 35.0], [1.75, 1.55, 1.30])
        taper = interp(speed_gap, [1.2, 3.5], [0.0, 1.0])
        accel_limits[1] = max(accel_limits[1], accel_limits[1] + taper * (boost_cap - accel_limits[1]))
        boost_active = True
        swell_step = 0.14
      elif v_ego >= 8.3 and speed_gap >= 3.0 and ((not lead_one.status) or lead_one.dRel > 55.0):
        # Tier 2: Open-road speed-gap recovery (no blinker needed when slow car exits or after manual lane change)
        rec_cap = interp(v_ego, [8.3, 22.0, 35.0], [1.65, 1.45, 1.20])
        taper = interp(speed_gap, [1.8, 4.5], [0.0, 1.0])
        accel_limits[1] = max(accel_limits[1], accel_limits[1] + taper * (rec_cap - accel_limits[1]))
        boost_active = True
        swell_step = 0.11

    # Gently calm acceleration only when closely tailing a lead car that is not pulling away fast
    if (not boost_active) and v_ego > 4.0 and lead_one.status and lead_one.dRel < 40.0 and lead_one.vLead < v_ego + 3.0:
      lead_accel_cap = interp(lead_one.dRel, [8., 22., 40.], [0.85, 1.15, 1.40])
      accel_limits[1] = min(accel_limits[1], lead_accel_cap)

    # 2-stage lead approach guard:
    #   Stage 1 (far/mild closing): pure coasting (accel=-0.12 -> gas=0, brake=0)
    #   Stage 2 (stopped/slow/braking lead needing active decel): smooth continuous kinematic braking
    #           (no abrupt threshold jump; urgent_brake flag reserved only for genuinely urgent close leads)
    urgent_brake = False
    if acc_active and (not sm['carState'].gasPressed) and (not boost_active) and v_ego > 4.0 and lead_one.status:
      v_lead_now = max(lead_one.vLead, 0.0)
      a_lead_now = clip(lead_one.aLeadK, -4.0, 1.0)
      d_rel_now = lead_one.dRel
      approach_dist = max(45.0, v_ego * (t_follow + 3.2))

      v_lead_pred = max(0.0, v_lead_now + min(a_lead_now, 0.0) * 1.4)
      d_target = stop_dist + 0.85 * t_follow * v_lead_pred
      d_rem = max(d_rel_now - d_target, 3.0)
      dv_close = max(0.0, v_ego - v_lead_pred)
      a_rel = (dv_close * dv_close) / (2.0 * d_rem) if dv_close > 0.5 else 0.0
      lead_brake_ff = (
        interp(-a_lead_now, [0.5, 1.5, 3.0], [0.0, 0.55, 1.35])
        * interp(d_rel_now, [15.0, 45.0, 75.0], [1.0, 0.65, 0.0])
      ) if (a_lead_now < -0.5 and v_lead_now < v_ego + 2.0) else 0.0
      a_need = a_rel + lead_brake_ff

      confident_lead = (d_rel_now <= 60.0) or (v_lead_now > 1.5) or (lead_one.modelProb > 0.55)
      if confident_lead and a_need >= 0.35 and d_rel_now < max(approach_dist, 95.0):
        max_early_decel = 1.60 if d_rel_now > 70.0 else 2.60
        # Smoothly blend from coasting (-0.12 at a_need=0.35) into active braking (zero step discontinuity)
        early_mag = interp(a_need, [0.35, 0.70, max_early_decel], [0.12, 0.75, max_early_decel])
        early_decel = -clip(early_mag, 0.12, max_early_decel)
        accel_limits[1] = min(accel_limits[1], early_decel)
        accel_limits[0] = min(accel_limits[0], accel_limits[1])
        if d_rel_now < 65.0 and a_need >= 1.15:
          urgent_brake = True
      else:
        lead_braking_ahead = (d_rel_now < approach_dist) and (a_lead_now < -0.45) and (v_lead_now < v_ego + 1.5)
        lead_slower_ahead = (d_rel_now < approach_dist) and ((v_ego - v_lead_now) > 2.0)
        if lead_braking_ahead or lead_slower_ahead or (a_need >= 0.12 and d_rel_now < approach_dist):
          accel_limits[1] = min(accel_limits[1], -0.12)

    # Smoothly taper upper accel to 0 right at set speed so highway cruise never overshoots v_cruise_eff
    if acc_active and (not sm['carState'].gasPressed) and speed_gap < 2.0:
      cruise_taper = interp(speed_gap, [-0.5, 0.0, 0.6, 2.0], [-0.35, 0.0, 0.35, accel_limits[1]])
      accel_limits[1] = min(accel_limits[1], cruise_taper)

    accel_limits_turns = limit_accel_in_turns(v_ego, sm['carState'].steeringAngleDeg, accel_limits, self.CP)
    if force_slow_decel:
      # if required so, force a smooth deceleration
      accel_limits_turns[1] = min(accel_limits_turns[1], AWARENESS_DECEL)
      accel_limits_turns[0] = min(accel_limits_turns[0], accel_limits_turns[1])
    # Chauffeur-smooth navi/camera/bump/curve speed enforcement:
    # ramps brake gently from 0 (no 0.2s brake slap) and feathers off right at target speed (no 5 km/h undershoot)
    if acc_active and (not sm['carState'].gasPressed) and self.navi_ctrl.active_reason:
      dv = v_ego - v_cruise_eff
      if dv > -0.3 or self.navi_ctrl.required_decel > 0.03:
        a_speed_cap = interp(dv, [-0.3, 0.0, 0.8, 2.2, 4.5, 8.0], [0.25, 0.05, -0.30, -0.75, -1.25, -1.75])
        if self.navi_ctrl.required_decel > 0.03:
          a_speed_cap = min(a_speed_cap, -self.navi_ctrl.required_decel)
        if a_speed_cap < self._navi_decel_cap:
          step_dn = 0.050 if (self.navi_ctrl.active_reason == "BUMP") else 0.035
          self._navi_decel_cap = max(a_speed_cap, self._navi_decel_cap - step_dn)
        else:
          self._navi_decel_cap = min(a_speed_cap, self._navi_decel_cap + 0.060)
        accel_limits_turns[1] = min(accel_limits_turns[1], self._navi_decel_cap)
        accel_limits_turns[0] = min(accel_limits_turns[0], accel_limits_turns[1])
      else:
        self._navi_decel_cap = min(0.0, self._navi_decel_cap + 0.060)
    else:
      self._navi_decel_cap = 0.0
    if steer_sat_decel is not None:
      accel_limits_turns[1] = min(accel_limits_turns[1], steer_sat_decel)
      accel_limits_turns[0] = min(accel_limits_turns[0], accel_limits_turns[1])
    # Smooth yet responsive positive acceleration swell (removes 1.5-2s sluggish lag while staying jerk-free)
    if acc_active and v_ego > 3.5:
      start_floor = 0.75 if boost_active else 0.55
      if self.a_desired <= 0.02:
        self.a_max_smooth = min(accel_limits_turns[1], start_floor)
      elif accel_limits_turns[1] > self.a_max_smooth:
        self.a_max_smooth = min(accel_limits_turns[1], self.a_max_smooth + swell_step)
      else:
        self.a_max_smooth = accel_limits_turns[1]
      if accel_limits_turns[1] > 0.0:
        accel_limits_turns[1] = min(accel_limits_turns[1], max(self.a_max_smooth, start_floor))
    else:
      self.a_max_smooth = accel_limits_turns[1]
    # Keep normal camera/bump/cruise deceleration silky smooth; reserve fast MPC onset strictly for urgent lead braking
    accel_limits_turns[0] = min(accel_limits_turns[0], self.a_desired + 0.05, accel_limits_turns[1])
    if not urgent_brake:
      accel_limits_turns[1] = max(accel_limits_turns[1], self.a_desired - 0.045)
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    self.mpc.set_cur_state(self.v_desired, self.a_desired)
    self.mpc.update(sm['carState'], sm['radarState'], v_cruise_eff, prev_accel_constraint=prev_accel_constraint,
                    t_follow=t_follow, stop_distance=stop_dist, fast_start=self.fast_start, urgent_brake=urgent_brake)
    self.v_desired_trajectory = np.interp(T_IDXS[:CONTROL_N], T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(T_IDXS[:CONTROL_N], T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(T_IDXS[:CONTROL_N], T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 5
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(interp(DT_MDL, T_IDXS[:CONTROL_N], self.a_desired_trajectory))
    self.v_desired = self.v_desired + DT_MDL * (self.a_desired + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_alive_and_valid(service_list=['carState', 'controlsState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']

    longitudinalPlan.speeds = [float(x) for x in self.v_desired_trajectory]
    longitudinalPlan.accels = [float(x) for x in self.a_desired_trajectory]
    longitudinalPlan.jerks = [float(x) for x in self.j_desired_trajectory]

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    pm.send('longitudinalPlan', plan_send)
