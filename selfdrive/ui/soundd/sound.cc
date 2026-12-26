#include "selfdrive/ui/soundd/sound.h"

#include <algorithm>
#include <cmath>

#include <QAudio>
#include <QAudioDeviceInfo>
#include <QDebug>
#include <QFile>

#include "cereal/messaging/messaging.h"
#include "selfdrive/common/util.h"

// TODO: detect when we can't play sounds
// TODO: detect when we can't display the UI

Sound::Sound(QObject *parent) : sm({"carState", "controlsState", "deviceState", "radarState"}) {
  qInfo() << "default audio device: " << QAudioDeviceInfo::defaultOutputDevice().deviceName();

  for (auto &[alert, fn, loops] : sound_list) {
    QSoundEffect *s = new QSoundEffect(this);
    QObject::connect(s, &QSoundEffect::statusChanged, [=]() {
      assert(s->status() != QSoundEffect::Error);
    });
    s->setVolume(0.35f);
    s->setSource(QUrl::fromLocalFile("../../assets/sounds/" + fn));
    sounds[alert] = {s, loops};
  }

  lead_detect_sound = new QSoundEffect(this);
  lead_detect_sound->setSource(QUrl::fromLocalFile("../../assets/sounds/lead_detect.wav"));
  lead_detect_sound->setLoopCount(0);

  steer_lost_sound = new QSoundEffect(this);
  steer_lost_sound->setSource(QUrl::fromLocalFile("../../assets/sounds/steer_lost.wav"));
  steer_lost_sound->setLoopCount(0);

  refreshParamsAndVolumes(0.0f, false);

  QTimer *timer = new QTimer(this);
  QObject::connect(timer, &QTimer::timeout, this, &Sound::update);
  timer->start(1000 / UI_FREQ);
}

void Sound::applyVolumes(float v_ego) {
  float user_scale = std::clamp(alert_volume_pct / 100.0f, 0.10f, 1.0f);
  float speed_norm = util::map_val(v_ego, 11.f, 22.f, 0.f, 1.0f);
  float speed_lin = QAudio::convertVolume(speed_norm, QAudio::LogarithmicVolumeScale, QAudio::LinearVolumeScale);
  float speed_mult = util::map_val(speed_lin, 0.f, 1.f, 0.72f, 1.0f);

  float main_vol = std::round(100.0f * std::clamp(user_scale * speed_mult, 0.08f, 1.0f)) / 100.0f;
  float crit_vol = std::round(100.0f * std::max(main_vol, 0.35f)) / 100.0f;

  for (auto it = sounds.begin(); it != sounds.end(); ++it) {
    float v = (it.key() == AudibleAlert::WARNING_IMMEDIATE) ? crit_vol : main_vol;
    it.value().first->setVolume(v);
  }

  if (lead_detect_sound) {
    float lead_vol = std::round(100.0f * std::clamp(user_scale * 0.65f, 0.06f, 0.85f)) / 100.0f;
    lead_detect_sound->setVolume(lead_vol);
  }
  if (steer_lost_sound) {
    float steer_vol = std::round(100.0f * std::clamp(user_scale * 0.80f, 0.08f, 0.95f)) / 100.0f;
    steer_lost_sound->setVolume(steer_vol);
  }
}

void Sound::refreshParamsAndVolumes(float v_ego, bool allow_preview) {
  std::string vol_raw = params.get("AlertVolumePct");
  int pct = 40;
  if (!vol_raw.empty()) {
    try {
      pct = std::clamp(std::stoi(vol_raw), 10, 100);
    } catch (...) {
      pct = 40;
    }
  }
  alert_volume_pct = pct;

  std::string lead_raw = params.get("LeadDetectSoundEnabled");
  lead_sound_enabled = lead_raw.empty() ? true : (lead_raw == "1");

  std::string steer_raw = params.get("SteerLostSoundEnabled");
  steer_lost_sound_enabled = steer_raw.empty() ? true : (steer_raw == "1");

  applyVolumes(v_ego);

  if (last_volume_pct >= 0 && alert_volume_pct != last_volume_pct && allow_preview) {
    if (lead_detect_sound && lead_detect_sound->status() == QSoundEffect::Ready) {
      lead_detect_sound->play();
    }
  }
  last_volume_pct = alert_volume_pct;
}

void Sound::update() {
  const bool started_prev = sm["deviceState"].getDeviceState().getStarted();
  sm.update(0);

  if (sm.updated("carState")) {
    last_v_ego = sm["carState"].getCarState().getVEgo();
  }

  // Refresh user volume & sound toggles at 2Hz (works even offroad so Settings volume preview plays immediately)
  if ((sm.frame - last_param_read_frame) >= (UI_FREQ / 2)) {
    last_param_read_frame = sm.frame;
    refreshParamsAndVolumes(last_v_ego, true);
  }

  const bool started = sm["deviceState"].getDeviceState().getStarted();
  if (started && !started_prev) {
    started_frame = sm.frame;
  }

  // no sounds while offroad
  // also no sounds if nothing is alive in case thermald crashes while offroad
  const bool crashed = (sm.frame - std::max(sm.rcv_frame("deviceState"), sm.rcv_frame("controlsState"))) > 10*UI_FREQ;
  if (!started || crashed) {
    lead_absent_frames = 0;
    lead_present_frames = 0;
    lead_armed = false;
    lat_active_frames = 0;
    lat_inactive_frames = 0;
    lat_armed = false;
    prev_auto_hold_active = false;
    setAlert({});
    return;
  }

  // scale volume with speed
  if (sm.updated("carState")) {
    applyVolumes(last_v_ego);
  }

  if (sm.frame % (UI_FREQ / 10) == 0) {
    bool cur_hold = false;
    QFile hold_file("/tmp/auto_hold_active");
    if (hold_file.open(QIODevice::ReadOnly)) {
      cur_hold = (hold_file.readAll().trimmed() == "1");
      hold_file.close();
    }
    if (cur_hold && !prev_auto_hold_active) {
      if (lead_detect_sound && lead_detect_sound->status() == QSoundEffect::Ready) {
        lead_detect_sound->play();
      }
    }
    prev_auto_hold_active = cur_hold;
  }

  Alert alert = Alert::get(sm, started_frame);
  setAlert(alert);
  checkCustomSounds(alert);
}

void Sound::checkCustomSounds(const Alert &alert) {
  if (sm.rcv_frame("controlsState") <= started_frame || sm.rcv_frame("carState") <= started_frame) {
    return;
  }

  const auto cs = sm["controlsState"].getControlsState();
  const auto car_s = sm["carState"].getCarState();
  const float v_ego = car_s.getVEgo();
  const bool engaged = cs.getEnabled();

  // 1) Soft rising crystal chime when a new lead vehicle / obstacle is detected ahead
  if (lead_sound_enabled && sm.rcv_frame("radarState") > started_frame && lead_detect_sound) {
    const auto lead = sm["radarState"].getRadarState().getLeadOne();
    const bool has_lead = lead.getStatus() && lead.getDRel() > 0.5f && lead.getDRel() < 95.0f;

    if (!engaged) {
      lead_absent_frames = 0;
      lead_present_frames = 0;
      lead_armed = false;
    } else if (!has_lead) {
      lead_present_frames = 0;
      if (lead_absent_frames < 1000) lead_absent_frames++;
      if (lead_absent_frames >= (5 * UI_FREQ) / 2) {  // 2.5s clear road arms lead-detect chime
        lead_armed = true;
      }
    } else {
      lead_absent_frames = 0;
      if (lead_present_frames < 1000) lead_present_frames++;
      if (lead_armed && lead_present_frames >= (UI_FREQ / 4)) {  // 0.25s stable lead lock
        lead_armed = false;
        const bool busy = (alert.sound != AudibleAlert::NONE) || (steer_lost_sound && steer_lost_sound->isPlaying());
        if (!busy && (sm.frame - last_lead_chime_frame) >= 5 * UI_FREQ) {
          last_lead_chime_frame = sm.frame;
          if (lead_detect_sound->status() == QSoundEffect::Ready) {
            lead_detect_sound->play();
          }
        }
      }
    }
  } else {
    lead_armed = false;
  }

  // 2) Distinct soft descending double-tone when lateral steering control drops while driving
  if (steer_lost_sound_enabled && steer_lost_sound) {
    const auto lcs = cs.getLateralControlState();
    bool lat_active = false;
    switch (lcs.which()) {
      case cereal::ControlsState::LateralControlState::PID_STATE:
        lat_active = lcs.getPidState().getActive();
        break;
      case cereal::ControlsState::LateralControlState::INDI_STATE:
        lat_active = lcs.getIndiState().getActive();
        break;
      case cereal::ControlsState::LateralControlState::LQR_STATE:
        lat_active = lcs.getLqrState().getActive();
        break;
      case cereal::ControlsState::LateralControlState::ANGLE_STATE:
        lat_active = lcs.getAngleState().getActive();
        break;
      case cereal::ControlsState::LateralControlState::DEBUG_STATE:
        lat_active = lcs.getDebugState().getActive();
        break;
      default:
        break;
    }

    const bool blinker_on = car_s.getLeftBlinker() || car_s.getRightBlinker();
    if (lat_active) {
      lat_inactive_frames = 0;
      if (lat_active_frames < 1000) lat_active_frames++;
      if (lat_active_frames >= (UI_FREQ / 2)) {  // 0.5s stable active steering arms dropout chime
        lat_armed = true;
      }
    } else {
      lat_active_frames = 0;
      if (lat_inactive_frames < 1000) lat_inactive_frames++;
      if (lat_armed && lat_inactive_frames >= 3) {  // 0.15s debounce
        lat_armed = false;
        const bool already_disengage = (alert.sound == AudibleAlert::DISENGAGE || alert.sound == AudibleAlert::WARNING_IMMEDIATE);
        if (!blinker_on && v_ego > 2.5f && !already_disengage && (sm.frame - last_steer_lost_frame) >= 3 * UI_FREQ) {
          last_steer_lost_frame = sm.frame;
          if (steer_lost_sound->status() == QSoundEffect::Ready) {
            steer_lost_sound->play();
          }
        }
      }
    }
  } else {
    lat_armed = false;
  }
}

void Sound::setAlert(const Alert &alert) {
  if (!current_alert.equal(alert)) {
    current_alert = alert;
    // stop sounds
    for (auto &[s, loops] : sounds) {
      // Only stop repeating sounds
      if (s->loopsRemaining() > 1 || s->loopsRemaining() == QSoundEffect::Infinite) {
        s->stop();
      }
    }

    // play sound
    if (alert.sound != AudibleAlert::NONE) {
      auto &[s, loops] = sounds[alert.sound];
      s->setLoopCount(loops);
      s->play();
    }
  }
}
