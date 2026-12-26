#include <QMap>
#include <QSoundEffect>
#include <QString>

#include "selfdrive/common/params.h"
#include "selfdrive/hardware/hw.h"
#include "selfdrive/ui/ui.h"

const std::tuple<AudibleAlert, QString, int> sound_list[] = {
  // AudibleAlert, file name, loop count
  {AudibleAlert::ENGAGE, "engage.wav", 0},
  {AudibleAlert::DISENGAGE, "disengage.wav", 0},
  {AudibleAlert::REFUSE, "refuse.wav", 0},

  {AudibleAlert::PROMPT, "prompt.wav", 0},
  {AudibleAlert::PROMPT_REPEAT, "prompt.wav", QSoundEffect::Infinite},
  {AudibleAlert::PROMPT_DISTRACTED, "prompt_distracted.wav", QSoundEffect::Infinite},

  {AudibleAlert::WARNING_SOFT, "warning_soft.wav", QSoundEffect::Infinite},
  {AudibleAlert::WARNING_IMMEDIATE, "disengage.wav", 0},
};

class Sound : public QObject {
public:
  explicit Sound(QObject *parent = 0);

protected:
  void update();
  void setAlert(const Alert &alert);
  void refreshParamsAndVolumes(float v_ego, bool allow_preview);
  void applyVolumes(float v_ego);
  void checkCustomSounds(const Alert &alert);

  Alert current_alert = {};
  QMap<AudibleAlert, QPair<QSoundEffect *, int>> sounds;
  QSoundEffect *lead_detect_sound = nullptr;
  QSoundEffect *steer_lost_sound = nullptr;

  Params params;
  SubMaster sm;
  uint64_t started_frame = 0;
  uint64_t last_param_read_frame = 0;
  float last_v_ego = 0.0f;

  int alert_volume_pct = 40;
  int last_volume_pct = -1;
  bool lead_sound_enabled = true;
  bool steer_lost_sound_enabled = true;

  int lead_absent_frames = 0;
  int lead_present_frames = 0;
  bool lead_armed = false;
  uint64_t last_lead_chime_frame = 0;

  int lat_active_frames = 0;
  int lat_inactive_frames = 0;
  bool lat_armed = false;
  uint64_t last_steer_lost_frame = 0;

  bool prev_auto_hold_active = false;
};
