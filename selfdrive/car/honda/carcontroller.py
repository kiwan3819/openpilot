import math
import os
from collections import namedtuple
from cereal import car
from common.params import Params
from common.realtime import DT_CTRL
from selfdrive.controls.lib.drive_helpers import rate_limit
from common.numpy_fast import clip, interp
from selfdrive.car import create_gas_interceptor_command
from selfdrive.car.honda import hondacan
from selfdrive.car.honda.values import CruiseButtons, VISUAL_HUD, HONDA_BOSCH, HONDA_NIDEC_ALT_PCM_ACCEL, CarControllerParams
from opendbc.can.packer import CANPacker

VisualAlert = car.CarControl.HUDControl.VisualAlert
LongCtrlState = car.CarControl.Actuators.LongControlState
AUTO_HOLD_TMP_PATH = "/tmp/auto_hold_active"

def compute_gb_honda_bosch(accel, speed):
  #TODO returns 0s, is unused
  return 0.0, 0.0


def compute_gb_honda_nidec(accel, speed, fast_start=False, stopping=False, pitch=0.0):
  # Slope-aware D-gear torque-converter creep zone:
  # - Flat: release hydraulic brake smoothly first (0..8.3 km/h) so car glides on D-gear idle creep before touching gas
  # - Downhill (pitch < 0): extend & slightly strengthen light creep brake so car never rolls too fast with 0% gas
  # - Uphill (pitch > 0): clear creep brake promptly & blend gravity hill-hold torque on launch so car never rolls back
  downhill_rad = clip(-float(pitch), 0.0, 0.15)
  uphill_rad = clip(float(pitch), 0.0, 0.15)
  creep_speed = 2.3 + interp(downhill_rad, [0.025, 0.10], [0.0, 0.7])
  creep_brake_value = 0.13 + interp(downhill_rad, [0.025, 0.10], [0.0, 0.08])
  creep_brake = 0.0
  if speed < creep_speed:
    creep_brake = (creep_speed - max(speed, 0.0)) / creep_speed * creep_brake_value
    if (not stopping) and uphill_rad > 0.018 and accel > -0.12:
      creep_brake *= interp(uphill_rad, [0.018, 0.055], [1.0, 0.0])

  eff_accel = float(accel)
  if (not stopping) and uphill_rad > 0.020 and speed < 4.0 and eff_accel > -0.12:
    hill_assist = interp(uphill_rad, [0.020, 0.12], [0.0, 1.35]) * interp(eff_accel, [-0.12, 0.10], [0.0, 1.0])
    eff_accel += hill_assist

  if eff_accel >= 0.0:
    gas_div = 4.2 if fast_start else 4.6
    gb = eff_accel / gas_div - creep_brake
  else:
    # Preserve light coasting deadband near 0, then blend hydraulic brake progressively without grabby onset
    brk_div = interp(-eff_accel, [0.25, 1.30], [4.8, 4.35])
    gb = eff_accel / brk_div - creep_brake
  return clip(gb, 0.0, 1.0), clip(-gb, 0.0, 1.0)


def compute_gas_brake(accel, speed, fingerprint, fast_start=False, stopping=False, pitch=0.0):
  if fingerprint in HONDA_BOSCH:
    return compute_gb_honda_bosch(accel, speed)
  else:
    return compute_gb_honda_nidec(accel, speed, fast_start=fast_start, stopping=stopping, pitch=pitch)


#TODO not clear this does anything useful
def actuator_hystereses(brake, braking, brake_steady, v_ego, car_fingerprint):
  # hyst params
  brake_hyst_on = 0.02     # to activate brakes exceed this value
  brake_hyst_off = 0.005   # to deactivate brakes below this value
  brake_hyst_gap = 0.01    # don't change brake command for small oscillations within this value

  #*** hysteresis logic to avoid brake blinking. go above 0.1 to trigger
  if (brake < brake_hyst_on and not braking) or brake < brake_hyst_off:
    brake = 0.
  braking = brake > 0.

  # for small brake oscillations within brake_hyst_gap, don't change the brake command
  if brake == 0.:
    brake_steady = 0.
  elif brake > brake_steady + brake_hyst_gap:
    brake_steady = brake - brake_hyst_gap
  elif brake < brake_steady - brake_hyst_gap:
    brake_steady = brake + brake_hyst_gap
  brake = brake_steady

  return brake, braking, brake_steady


def brake_pump_hysteresis(apply_brake, apply_brake_last, last_pump_ts, ts):
  pump_on = False

  # reset pump timer if:
  # - there is an increment in brake request
  # - we are applying steady state brakes and we haven't been running the pump
  #   for more than 20s (to prevent pressure bleeding)
  if apply_brake > apply_brake_last or (ts - last_pump_ts > 20. and apply_brake > 0):
    last_pump_ts = ts

  # once the pump is on, run it for at least 0.2s
  if ts - last_pump_ts < 0.2 and apply_brake > 0:
    pump_on = True

  return pump_on, last_pump_ts


def process_hud_alert(hud_alert):
  # initialize to no alert
  fcw_display = 0
  steer_required = 0
  acc_alert = 0

  # priority is: FCW, steer required, all others
  if hud_alert == VisualAlert.fcw:
    fcw_display = VISUAL_HUD[hud_alert.raw]
  elif hud_alert in [VisualAlert.steerRequired, VisualAlert.ldw]:
    steer_required = VISUAL_HUD[hud_alert.raw]
  else:
    acc_alert = VISUAL_HUD[hud_alert.raw]

  return fcw_display, steer_required, acc_alert


HUDData = namedtuple("HUDData",
                     ["pcm_accel", "v_cruise", "car",
                     "lanes", "fcw", "acc_alert", "steer_required", "dashed_lanes", "distance"])


class CarController():
  def __init__(self, dbc_name, CP, VM):
    self.braking = False
    self.brake_steady = 0.
    self.brake_last = 0.
    self.signal_last = 0.
    self.apply_brake_last = 0
    self.apply_gas_last = 0.0
    self.pitch_smooth = 0.0
    self.auto_hold_was_active = False
    self.auto_hold_published = False
    self.auto_hold_ramp = 0.34
    self.auto_hold_release_ts = -10.0
    self._publish_auto_hold(False)
    self.last_pump_ts = 0.
    self.packer = CANPacker(dbc_name)
    self.fast_start = Params().get_bool("FastStartEnabled")

    self.params = CarControllerParams(CP)

  def _publish_auto_hold(self, active):
    val = "1" if active else "0"
    try:
      tmp_path = AUTO_HOLD_TMP_PATH + ".tmp"
      with open(tmp_path, "w") as f:
        f.write(val)
      os.replace(tmp_path, AUTO_HOLD_TMP_PATH)
    except Exception:
      pass

  def update(self, enabled, active, CS, frame, actuators, pcm_cancel_cmd,
             hud_v_cruise, hud_show_lanes, hud_show_car, hud_alert, pitch=0.0):

    P = self.params
    if math.isfinite(pitch):
      self.pitch_smooth = 0.96 * self.pitch_smooth + 0.04 * clip(float(pitch), -0.20, 0.20)

    stopping = actuators.longControlState == LongCtrlState.stopping
    starting = actuators.longControlState == LongCtrlState.starting
    auto_hold = (
      bool(getattr(CS, "auto_hold_active", False))
      and enabled and active
      and (not CS.out.cruiseState.enabled)
      and (not getattr(CS, "gas_touch", CS.out.gasPressed))
    )
    if auto_hold != self.auto_hold_published:
      self._publish_auto_hold(auto_hold)
      self.auto_hold_published = auto_hold

    if enabled and CS.out.cruiseState.enabled:
      accel = actuators.accel
      gas, brake = compute_gas_brake(actuators.accel, CS.out.vEgo, CS.CP.carFingerprint,
                                     fast_start=self.fast_start, stopping=stopping, pitch=self.pitch_smooth)
      self.auto_hold_ramp = 0.34
      self.auto_hold_release_ts = -10.0
    elif auto_hold:
      accel = 0.0
      gas = 0.0
      pt_brk = bool(getattr(CS, "pt_brake_pressed", CS.out.brakePressed))
      start_hold = 0.34 + interp(abs(self.pitch_smooth), [0.02, 0.12], [0.0, 0.10])
      target_hold = 0.56 + interp(abs(self.pitch_smooth), [0.02, 0.12], [0.0, 0.14])
      if pt_brk:
        self.auto_hold_ramp = start_hold
        self.auto_hold_release_ts = -1.0
      else:
        if self.auto_hold_release_ts < 0.0:
          self.auto_hold_release_ts = frame * DT_CTRL
        self.auto_hold_ramp = min(target_hold, max(self.auto_hold_ramp, start_hold) + 0.22 * DT_CTRL)
      creep_boost = interp(CS.out.vEgo, [0.02, 0.25], [0.0, 0.16])
      brake = clip(self.auto_hold_ramp + creep_boost, 0.34, 0.74)
    else:
      accel = 0.0
      gas, brake = 0.0, 0.0
      self.auto_hold_ramp = 0.34
      self.auto_hold_release_ts = -10.0

    # *** apply brake hysteresis ***
    pre_limit_brake, self.braking, self.brake_steady = actuator_hystereses(brake, self.braking, self.brake_steady, CS.out.vEgo, CS.CP.carFingerprint)

    # *** rate limit after the enable check ***
    if auto_hold:
      # Pre-charge hold pressure so VSA locks calipers seamlessly the instant brake switch clears
      self.brake_last = pre_limit_brake
    elif self.auto_hold_was_active and (not CS.out.cruiseState.enabled):
      # Drop hydraulic hold to 0 in a single 10ms frame on gas touch so departure has zero brake drag or Panda conflict
      self.braking = False
      self.brake_steady = 0.0
      self.brake_last = 0.0
    else:
      self.brake_last = rate_limit(pre_limit_brake, self.brake_last, -2., DT_CTRL)
    self.auto_hold_was_active = auto_hold

    if enabled and CS.out.cruiseState.enabled:
      if hud_show_car:
        hud_car = 2
      else:
        hud_car = 1
    else:
      hud_car = 0

    fcw_display, steer_required, acc_alert = process_hud_alert(hud_alert)

    cur_time = frame * DT_CTRL
    if (CS.leftBlinkerOn or CS.rightBlinkerOn):
      self.signal_last = cur_time

    lkas_active = enabled and not CS.steer_not_allowed and CS.lkasEnabled and ((CS.automaticLaneChange and not CS.belowLaneChangeSpeed) or ((not ((cur_time - self.signal_last) < 1) or not CS.belowLaneChangeSpeed) and not (CS.leftBlinkerOn or CS.rightBlinkerOn)))

    # **** process the car messages ****

    # steer torque is converted back to CAN reference (positive when steering right)
    apply_steer = int(interp(-actuators.steer * P.STEER_MAX, P.STEER_LOOKUP_BP, P.STEER_LOOKUP_V))

    # Send CAN commands.
    can_sends = []

    # tester present - w/ no response (keeps radar disabled)
    if CS.CP.carFingerprint in HONDA_BOSCH and CS.CP.openpilotLongitudinalControl:
      if (frame % 10) == 0:
        can_sends.append((0x18DAB0F1, 0, b"\x02\x3E\x80\x00\x00\x00\x00\x00", 1))

    # Send steering command.
    idx = frame % 4
    can_sends.append(hondacan.create_steering_control(self.packer, apply_steer,
      lkas_active, CS.CP.carFingerprint, idx, CS.CP.openpilotLongitudinalControl))

    # wind brake from air resistance decel at high speed
    wind_brake = interp(CS.out.vEgo, [0.0, 2.3, 35.0], [0.001, 0.002, 0.15])
    # all of this is only relevant for HONDA NIDEC
    max_accel = interp(CS.out.vEgo, P.NIDEC_MAX_ACCEL_BP, P.NIDEC_MAX_ACCEL_V)
    # TODO this 1.44 is just to maintain previous behavior
    pcm_speed_BP = [-wind_brake,
                    -wind_brake*(3/4),
                      0.0,
                      0.5]
    # The Honda ODYSSEY seems to have different PCM_ACCEL
    # msgs, is it other cars too?
    if CS.CP.enableGasInterceptor:
      pcm_speed = 0.0
      pcm_accel = int(0.0)
    elif CS.CP.carFingerprint in HONDA_NIDEC_ALT_PCM_ACCEL:
      pcm_speed_V = [0.0,
                     clip(CS.out.vEgo - 3.0, 0.0, 100.0),
                     clip(CS.out.vEgo + 0.0, 0.0, 100.0),
                     clip(CS.out.vEgo + 5.0, 0.0, 100.0)]
      pcm_speed = interp(gas-brake, pcm_speed_BP, pcm_speed_V)
      pcm_accel = int((1.0) * 0xc6)
    else:
      pcm_speed_V = [0.0,
                     clip(CS.out.vEgo - 2.0, 0.0, 100.0),
                     clip(CS.out.vEgo + 2.0, 0.0, 100.0),
                     clip(CS.out.vEgo + 5.0, 0.0, 100.0)]
      pcm_speed = interp(gas-brake, pcm_speed_BP, pcm_speed_V)
      pcm_accel = int(clip((accel/1.44)/max_accel, 0.0, 1.0) * 0xc6)

    if not CS.CP.openpilotLongitudinalControl:
      if (frame % 2) == 0:
        idx = frame // 2
        can_sends.append(hondacan.create_bosch_supplemental_1(self.packer, CS.CP.carFingerprint, idx))
      # If using stock ACC, spam cancel command to kill gas when OP disengages.
      if pcm_cancel_cmd:
        can_sends.append(hondacan.spam_buttons_command(self.packer, CruiseButtons.CANCEL, idx, CS.CP.carFingerprint))
      elif CS.out.cruiseState.standstill:
        can_sends.append(hondacan.spam_buttons_command(self.packer, CruiseButtons.RES_ACCEL, idx, CS.CP.carFingerprint))

    else:
      # Send gas and brake commands.
      if (frame % 2) == 0:
        idx = frame // 2
        ts = frame * DT_CTRL

        if CS.CP.carFingerprint in HONDA_BOSCH:
          accel = clip(accel, P.BOSCH_ACCEL_MIN, P.BOSCH_ACCEL_MAX)
          bosch_gas = interp(accel, P.BOSCH_GAS_LOOKUP_BP, P.BOSCH_GAS_LOOKUP_V)
          if not CS.out.cruiseState.enabled:
            bosch_gas = 0.
          can_sends.extend(hondacan.create_acc_commands(self.packer, enabled, active, accel, bosch_gas, idx, stopping, starting, CS.CP.carFingerprint))

        else:
          # Preserve zero-brake pure coasting for light decel requests (<=0.06), then gently fade drag subtraction
          # so light/medium braking (curves, bumps, cameras) stays smooth and progressive
          hold_releasing_pedal = auto_hold and (not getattr(CS, "pt_brake_pressed", CS.out.brakePressed))
          coast_margin = 0.0 if (stopping or hold_releasing_pedal) else interp(CS.out.vEgo, [4.2, 10.0, 18.0, 24.0], [0.0, 0.025, 0.015, 0.0])
          drag_scale = 0.0 if (stopping or hold_releasing_pedal) else interp(self.brake_last, [0.06, 0.30], [1.0, 0.35])
          apply_brake = clip(self.brake_last - (wind_brake + coast_margin) * drag_scale, 0.0, 1.0)
          apply_brake = int(clip(apply_brake * P.NIDEC_BRAKE_MAX, 0, P.NIDEC_BRAKE_MAX - 1))
          if auto_hold and getattr(CS, "pt_brake_pressed", CS.out.brakePressed):
            # Keep CAN 0x1FA brake=0 while driver's own foot presses brake switch so Panda passes 100% of 0x1FA frames
            apply_brake = 0
          elif not CS.out.cruiseState.enabled and not hold_releasing_pedal and not (CS.CP.pcmCruise and CS.accEnabled and CS.CP.minEnableSpeed > 0 and not CS.out.cruiseState.enabled):
            apply_brake = 0.
            bosch_gas = 0.
          pump_on, self.last_pump_ts = brake_pump_hysteresis(apply_brake, self.apply_brake_last, self.last_pump_ts, ts)
          if hold_releasing_pedal and apply_brake > 0:
            if (self.auto_hold_release_ts >= 0.0 and (ts - self.auto_hold_release_ts) < 1.35) or (CS.out.vEgo > 0.03):
              pump_on = True
              self.last_pump_ts = ts

          pcm_override = True
          can_sends.append(hondacan.create_brake_command(self.packer, apply_brake, pump_on,
            pcm_override, pcm_cancel_cmd, fcw_display, idx, CS.CP.carFingerprint, CS.stock_brake))
          self.apply_brake_last = apply_brake

          if CS.CP.enableGasInterceptor:
            # Gentle low-speed V6 throttle scaling so stop-and-go uses D-gear creep first without revving/surging
            if self.fast_start:
              gas_mult = interp(CS.out.vEgo, [0., 1.8, 5.0, 8.5], [0.52, 0.66, 0.85, 1.0])
            else:
              gas_mult = interp(CS.out.vEgo, [0., 10.], [0.4, 1.0])
            # send exactly zero if apply_gas is zero. Interceptor will send the max between read value and apply_gas.
            # This prevents unexpected pedal range rescaling
            # Sending non-zero gas when OP is not enabled will cause the PCM not to respond to throttle as expected
            # when you do enable.
            if active and CS.out.cruiseState.enabled and apply_brake == 0 and (not stopping):
              # Zero air-drag bias at low speeds (<12.6 km/h) or downhill so downhill creep stays strictly 0% gas
              wind_gas_scale = interp(accel, [-0.05, 0.08], [0.0, 1.0]) if (CS.out.vEgo > 3.5 and self.pitch_smooth > -0.025) else 0.0
              raw_gas = clip(gas_mult * (gas - brake + wind_brake * 0.28 * wind_gas_scale), 0., 1.)
              # Uphill anti-rollback balance floor right as brake releases (0% on flat/downhill, ~13% on +6deg uphill)
              if self.pitch_smooth > 0.025 and CS.out.vEgo < 1.5 and raw_gas > 0.02:
                hill_floor = min(raw_gas, interp(self.pitch_smooth, [0.025, 0.11], [0.0, 0.14]))
                self.apply_gas_last = max(self.apply_gas_last, hill_floor)
              # Smooth positive throttle slew-rate limiter at low speed (instant cut on decel, zero "부웅부웅" pumping)
              uphill_rate = interp(self.pitch_smooth, [0.025, 0.10], [0.0, 0.16]) if CS.out.vEgo < 2.5 else 0.0
              max_gas_rate = interp(CS.out.vEgo, [0.0, 2.0, 5.0, 10.0], [0.22, 0.30, 0.55, 1.20]) + uphill_rate
              if raw_gas > self.apply_gas_last:
                apply_gas = min(raw_gas, self.apply_gas_last + max_gas_rate * (2.0 * DT_CTRL))
              else:
                apply_gas = raw_gas
            else:
              apply_gas = 0.0
            self.apply_gas_last = apply_gas
            can_sends.append(create_gas_interceptor_command(self.packer, apply_gas, idx))

    # Honda Nidec ACC_HUD HUD_DISTANCE encoding: 1=1bar(closest), 2=2bars, 3=3bars, 0=4bars(furthest)
    hud_distance = int(clip(CS.follow_gap_level, 1, 4)) % 4
    hud = HUDData(int(pcm_accel), (int(round(hud_v_cruise)) if hud_car != 0 else 255), hud_car,
                  hud_show_lanes and lkas_active, fcw_display, acc_alert, steer_required, CS.lkasEnabled and not lkas_active,
                  hud_distance)

    # Send dashboard UI commands.
    if (frame % 10) == 0:
      idx = (frame//10) % 4
      can_sends.extend(hondacan.create_ui_commands(self.packer, CS.CP, pcm_speed, hud, CS.is_metric, idx, CS.stock_hud))

    return can_sends
