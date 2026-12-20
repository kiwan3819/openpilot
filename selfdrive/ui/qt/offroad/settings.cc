#include "selfdrive/ui/qt/offroad/settings.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <set>
#include <string>

#include <QDebug>

#ifndef QCOM
#include "selfdrive/ui/qt/offroad/networking.h"
#endif

#ifdef ENABLE_MAPS
#include "selfdrive/ui/qt/maps/map_settings.h"
#endif

#include "selfdrive/common/params.h"
#include "selfdrive/common/util.h"
#include "selfdrive/hardware/hw.h"
#include "selfdrive/ui/qt/widgets/controls.h"
#include "selfdrive/ui/qt/widgets/input.h"
#include "selfdrive/ui/qt/widgets/scrollview.h"
#include "selfdrive/ui/qt/widgets/ssh_keys.h"
#include "selfdrive/ui/qt/widgets/toggle.h"
#include "selfdrive/ui/ui.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/qt_window.h"

namespace {

class AutoShutdownControl : public AbstractControl {
public:
  explicit AutoShutdownControl(QWidget *parent = nullptr)
      : AbstractControl("시동 OFF 자동 종료",
                        "차량 시동을 끈 뒤 이온 전원을 자동으로 종료합니다. 집에서 USB로 충전할 때는 자동으로 꺼지지 않습니다. (즉시=10초 후 종료)",
                        "../assets/offroad/icon_openpilot.png", parent) {
    cycle_btn = new QPushButton(this);
    cycle_btn->setFixedSize(260, 100);
    cycle_btn->setStyleSheet(R"(
      QPushButton {
        padding: 0;
        border-radius: 50px;
        font-size: 36px;
        font-weight: 500;
        color: #E4E4E4;
        background-color: #393939;
      }
      QPushButton:pressed { background-color: #4a4a4a; }
    )");
    hlayout->addWidget(cycle_btn);
    QObject::connect(cycle_btn, &QPushButton::clicked, [this]() {
      if (shutdown_min == 0) {
        shutdown_min = 5;
      } else if (shutdown_min == 5) {
        shutdown_min = 10;
      } else if (shutdown_min == 10) {
        shutdown_min = -1;
      } else {
        shutdown_min = 0;
      }
      ctrl_params.put("AutoShutdownMinutes", std::to_string(shutdown_min));
      refreshLabel();
    });
    loadValue();
  }

protected:
  void showEvent(QShowEvent *event) override {
    AbstractControl::showEvent(event);
    loadValue();
  }

private:
  void loadValue() {
    std::string raw = ctrl_params.get("AutoShutdownMinutes");
    shutdown_min = 0;
    if (!raw.empty()) {
      try {
        shutdown_min = std::stoi(raw);
      } catch (...) {
        shutdown_min = 0;
      }
    }
    if (shutdown_min != 0 && shutdown_min != 5 && shutdown_min != 10 && shutdown_min != -1) {
      shutdown_min = 0;
    }
    refreshLabel();
  }

  void refreshLabel() {
    if (shutdown_min == 0) {
      cycle_btn->setText("즉시 (10초)");
    } else if (shutdown_min == 5) {
      cycle_btn->setText("5분 후");
    } else if (shutdown_min == 10) {
      cycle_btn->setText("10분 후");
    } else {
      cycle_btn->setText("끄기");
    }
  }

  Params ctrl_params;
  QPushButton *cycle_btn = nullptr;
  int shutdown_min = 0;
};

class CameraOffsetControl : public AbstractControl {
public:
  explicit CameraOffsetControl(QWidget *parent = nullptr)
      : AbstractControl("차선 중앙 오프셋",
                        "차가 한쪽으로 치우칠 때 조절합니다. (-) 오른쪽으로 이동 / (+) 왼쪽으로 이동 (2cm 단위, 주행 중 실시간 반영)",
                        "../assets/offroad/icon_road.png", parent) {
    const QString btn_style = R"(
      QPushButton {
        padding: 0;
        border-radius: 45px;
        font-size: 52px;
        font-weight: bold;
        color: #E4E4E4;
        background-color: #393939;
      }
      QPushButton:pressed { background-color: #4a4a4a; }
    )";

    minus_btn = new QPushButton("-", this);
    minus_btn->setFixedSize(95, 95);
    minus_btn->setStyleSheet(btn_style);

    val_lbl = new QLabel(this);
    val_lbl->setFixedWidth(180);
    val_lbl->setAlignment(Qt::AlignCenter);
    val_lbl->setStyleSheet("font-size: 42px; font-weight: bold; color: #FFFFFF;");

    plus_btn = new QPushButton("+", this);
    plus_btn->setFixedSize(95, 95);
    plus_btn->setStyleSheet(btn_style);

    hlayout->addWidget(minus_btn);
    hlayout->addWidget(val_lbl);
    hlayout->addWidget(plus_btn);

    QObject::connect(minus_btn, &QPushButton::clicked, [this]() {
      offset_cm = std::clamp(offset_cm - 2, -30, 30);
      ctrl_params.put("CameraOffsetCm", std::to_string(offset_cm));
      refreshLabel();
    });
    QObject::connect(plus_btn, &QPushButton::clicked, [this]() {
      offset_cm = std::clamp(offset_cm + 2, -30, 30);
      ctrl_params.put("CameraOffsetCm", std::to_string(offset_cm));
      refreshLabel();
    });
    loadValue();
  }

protected:
  void showEvent(QShowEvent *event) override {
    AbstractControl::showEvent(event);
    loadValue();
  }

private:
  void loadValue() {
    std::string raw = ctrl_params.get("CameraOffsetCm");
    offset_cm = 15;
    if (!raw.empty()) {
      try {
        offset_cm = std::clamp(std::stoi(raw), -30, 30);
      } catch (...) {
        offset_cm = 15;
      }
    }
    refreshLabel();
  }

  void refreshLabel() {
    QString prefix = offset_cm > 0 ? "+" : "";
    val_lbl->setText(QString("%1%2 cm").arg(prefix).arg(offset_cm));
  }

  Params ctrl_params;
  QPushButton *minus_btn = nullptr;
  QPushButton *plus_btn = nullptr;
  QLabel *val_lbl = nullptr;
  int offset_cm = 15;
};

class ScreenBrightnessControl : public AbstractControl {
public:
  explicit ScreenBrightnessControl(QWidget *parent = nullptr)
      : AbstractControl("화면 밝기",
                        "야간 눈부심 방지용 밝기 조절입니다. '자동'은 야간 최저 2%까지 어두워지며, 숫자는 고정 밝기(실시간 적용)입니다.",
                        "../assets/offroad/icon_openpilot.png", parent) {
    const QString btn_style = R"(
      QPushButton {
        padding: 0;
        border-radius: 45px;
        font-size: 52px;
        font-weight: bold;
        color: #E4E4E4;
        background-color: #393939;
      }
      QPushButton:pressed { background-color: #4a4a4a; }
    )";

    minus_btn = new QPushButton("-", this);
    minus_btn->setFixedSize(95, 95);
    minus_btn->setStyleSheet(btn_style);

    val_lbl = new QLabel(this);
    val_lbl->setFixedWidth(180);
    val_lbl->setAlignment(Qt::AlignCenter);
    val_lbl->setStyleSheet("font-size: 40px; font-weight: bold; color: #FFFFFF;");

    plus_btn = new QPushButton("+", this);
    plus_btn->setFixedSize(95, 95);
    plus_btn->setStyleSheet(btn_style);

    hlayout->addWidget(minus_btn);
    hlayout->addWidget(val_lbl);
    hlayout->addWidget(plus_btn);

    QObject::connect(minus_btn, &QPushButton::clicked, [this]() {
      step_idx = std::max(0, step_idx - 1);
      saveAndRefresh();
    });
    QObject::connect(plus_btn, &QPushButton::clicked, [this]() {
      step_idx = std::min(static_cast<int>(steps.size()) - 1, step_idx + 1);
      saveAndRefresh();
    });
    loadValue();
  }

protected:
  void showEvent(QShowEvent *event) override {
    AbstractControl::showEvent(event);
    loadValue();
  }

private:
  void loadValue() {
    std::string raw = ctrl_params.get("ScreenBrightness");
    int cur = 0;
    if (!raw.empty()) {
      try { cur = std::stoi(raw); } catch (...) { cur = 0; }
    }
    step_idx = 0;
    for (int i = 0; i < static_cast<int>(steps.size()); ++i) {
      if (steps[i] == cur) {
        step_idx = i;
        break;
      }
    }
    refreshLabel();
  }

  void saveAndRefresh() {
    ctrl_params.put("ScreenBrightness", std::to_string(steps[step_idx]));
    refreshLabel();
  }

  void refreshLabel() {
    int val = steps[step_idx];
    if (val == 0) {
      val_lbl->setText("자동");
    } else {
      val_lbl->setText(QString("%1%").arg(val));
    }
  }

  const std::vector<int> steps{0, 1, 3, 5, 10, 20, 40, 70, 100};
  Params ctrl_params;
  QPushButton *minus_btn = nullptr;
  QPushButton *plus_btn = nullptr;
  QLabel *val_lbl = nullptr;
  int step_idx = 0;
};

class ScreenOffTimeoutControl : public AbstractControl {
public:
  explicit ScreenOffTimeoutControl(QWidget *parent = nullptr)
      : AbstractControl("주행 중 화면 자동 끄기 (야간)",
                        "일정 시간 뒤 화면을 완전히 끕니다. 화면을 한 번 터치하거나 경고가 뜨면 즉시 켜지며, 주행 화면 우측 하단 '화면 끄기'로 바로 끌 수도 있습니다.",
                        "../assets/offroad/icon_openpilot.png", parent) {
    cycle_btn = new QPushButton(this);
    cycle_btn->setFixedSize(260, 100);
    cycle_btn->setStyleSheet(R"(
      QPushButton {
        padding: 0;
        border-radius: 50px;
        font-size: 36px;
        font-weight: 500;
        color: #E4E4E4;
        background-color: #393939;
      }
      QPushButton:pressed { background-color: #4a4a4a; }
    )");
    hlayout->addWidget(cycle_btn);
    QObject::connect(cycle_btn, &QPushButton::clicked, [this]() {
      if (timeout_sec == 0) {
        timeout_sec = 15;
      } else if (timeout_sec == 15) {
        timeout_sec = 30;
      } else if (timeout_sec == 30) {
        timeout_sec = 60;
      } else {
        timeout_sec = 0;
      }
      ctrl_params.put("ScreenOffTimeoutSec", std::to_string(timeout_sec));
      refreshLabel();
    });
    loadValue();
  }

protected:
  void showEvent(QShowEvent *event) override {
    AbstractControl::showEvent(event);
    loadValue();
  }

private:
  void loadValue() {
    std::string raw = ctrl_params.get("ScreenOffTimeoutSec");
    timeout_sec = 0;
    if (!raw.empty()) {
      try { timeout_sec = std::stoi(raw); } catch (...) { timeout_sec = 0; }
    }
    if (timeout_sec != 0 && timeout_sec != 15 && timeout_sec != 30 && timeout_sec != 60) {
      timeout_sec = 0;
    }
    refreshLabel();
  }

  void refreshLabel() {
    if (timeout_sec == 0) {
      cycle_btn->setText("항상 켜짐");
    } else {
      cycle_btn->setText(QString("%1초 후").arg(timeout_sec));
    }
  }

  Params ctrl_params;
  QPushButton *cycle_btn = nullptr;
  int timeout_sec = 0;
};

class AlertVolumeControl : public AbstractControl {
public:
  explicit AlertVolumeControl(QWidget *parent = nullptr)
      : AbstractControl("경고음 크기",
                        "이온 경고음 및 앞차 감지·조향 해제 알림음의 크기를 조절합니다. 조절 시 미리듣기 소리가 울리며, 비상 경고는 최소 안전 크기가 유지됩니다.",
                        "../assets/offroad/icon_warning.png", parent) {
    const QString btn_style = R"(
      QPushButton {
        padding: 0;
        border-radius: 45px;
        font-size: 52px;
        font-weight: bold;
        color: #E4E4E4;
        background-color: #393939;
      }
      QPushButton:pressed { background-color: #4a4a4a; }
    )";

    minus_btn = new QPushButton("-", this);
    minus_btn->setFixedSize(95, 95);
    minus_btn->setStyleSheet(btn_style);

    val_lbl = new QLabel(this);
    val_lbl->setFixedWidth(180);
    val_lbl->setAlignment(Qt::AlignCenter);
    val_lbl->setStyleSheet("font-size: 40px; font-weight: bold; color: #FFFFFF;");

    plus_btn = new QPushButton("+", this);
    plus_btn->setFixedSize(95, 95);
    plus_btn->setStyleSheet(btn_style);

    hlayout->addWidget(minus_btn);
    hlayout->addWidget(val_lbl);
    hlayout->addWidget(plus_btn);

    QObject::connect(minus_btn, &QPushButton::clicked, [this]() {
      step_idx = std::max(0, step_idx - 1);
      saveAndRefresh();
    });
    QObject::connect(plus_btn, &QPushButton::clicked, [this]() {
      step_idx = std::min(static_cast<int>(steps.size()) - 1, step_idx + 1);
      saveAndRefresh();
    });
    loadValue();
  }

protected:
  void showEvent(QShowEvent *event) override {
    AbstractControl::showEvent(event);
    loadValue();
  }

private:
  void loadValue() {
    std::string raw = ctrl_params.get("AlertVolumePct");
    int cur = 40;
    if (!raw.empty()) {
      try { cur = std::stoi(raw); } catch (...) { cur = 40; }
    }
    step_idx = 3;  // 40% default
    int best_diff = 999;
    for (int i = 0; i < static_cast<int>(steps.size()); ++i) {
      int d = std::abs(steps[i] - cur);
      if (d < best_diff) {
        best_diff = d;
        step_idx = i;
      }
    }
    refreshLabel();
  }

  void saveAndRefresh() {
    ctrl_params.put("AlertVolumePct", std::to_string(steps[step_idx]));
    refreshLabel();
  }

  void refreshLabel() {
    val_lbl->setText(QString("%1%").arg(steps[step_idx]));
  }

  const std::vector<int> steps{10, 20, 30, 40, 50, 70, 100};
  Params ctrl_params;
  QPushButton *minus_btn = nullptr;
  QPushButton *plus_btn = nullptr;
  QLabel *val_lbl = nullptr;
  int step_idx = 3;
};

}  // namespace

TogglesPanel::TogglesPanel(SettingsWindow *parent) : ListWidget(parent) {
  // Live-editable custom controls at the top (always active, even while ignition ON)
  addItem(new AutoShutdownControl(this));
  addItem(new CameraOffsetControl(this));
  addItem(new ScreenBrightnessControl(this));
  addItem(new ScreenOffTimeoutControl(this));
  addItem(new AlertVolumeControl(this));

  // param, title, desc, icon
  std::vector<std::tuple<QString, QString, QString, QString>> toggles{
    {
      "OpenpilotEnabledToggle",
      "오픈파일럿 사용",
      "어댑티브 크루즈 및 차선 유지 주행 보조 기능을 사용합니다. 항상 전방을 주시해야 하며, 시동이 꺼진 상태에서 변경이 적용됩니다.",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "IsLdwEnabled",
      "차선 이탈 경고 (LDW)",
      "시속 50km/h 이상 주행 중 방향지시등 없이 차선을 넘으면 경고를 표시합니다.",
      "../assets/offroad/icon_warning.png",
    },
    {
      "IsRHD",
      "우핸들 차량 모드",
      "우측 운전석 차량에 맞춰 운전자 모니터링 및 주행 기준을 전환합니다.",
      "../assets/offroad/icon_openpilot_mirrored.png",
    },
    {
      "IsMetric",
      "미터법 사용 (km/h)",
      "속도 단위를 mph 대신 km/h로 표시합니다.",
      "../assets/offroad/icon_metric.png",
    },
    {
      "CommunityFeaturesToggle",
      "커뮤니티 기능 활성화",
      "콤마 페달 등 커뮤니티 지원 하드웨어 및 확장 기능을 사용합니다. 사용 시 항상 안전에 유의하세요.",
      "../assets/offroad/icon_shell.png",
    },
    {
      "RecordFront",
      "운전자 카메라 녹화",
      "실내 운전자 모니터링 카메라 영상을 녹화 및 업로드합니다.",
      "../assets/offroad/icon_monitoring.png",
    },
    {
      "EndToEndToggle",
      "차선 무시 주행 (알파)",
      "차선 인식을 무시하고 AI 모델이 예측한 경로만으로 주행합니다.",
      "../assets/offroad/icon_road.png",
    },
    {
      "DisableRadar",
      "오픈파일럿 롱컨트롤 (레이더 비활성)",
      "차량 순정 레이더를 끄고 오픈파일럿이 가감속을 직접 제어합니다. (Bosch 차량 전용, 순정 AEB 비활성)",
      "../assets/offroad/icon_speed_limit.png",
    }, 
    {
      "ACCdoesLKAS",
      "혼다: SET으로 조향 동시 켜기",
      "SET 버튼을 누르면 ACC와 함께 조향(LKAS)도 한 번에 켜집니다. 수동으로 끄거나 시동을 끌 때까지 대기 상태를 유지합니다.",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "NudgelessALC",
      "핸들 터치 없는 자동 차선 변경",
      "시속 48km/h 이상에서 방향지시등만 켜면 핸들을 살짝 돌리지 않아도 자동으로 차선을 변경합니다.",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "HigherMaxAccel",
      "최대 가속력 상향",
      "순정 설정보다 조금 더 여유 있는 가속을 허용하도록 튜닝합니다.",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "HigherSteerTorque",
      "조향 토크 보강 (100%)",
      "기존 80%로 제한된 조향 최대 토크를 100%로 해제하고 2017 파일럿의 조향 응답(PID)을 보강합니다. (시동 OFF 후 변경 적용)",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "BrakeKeepLkas",
      "브레이크 시 핸들 유지 (MADS)",
      "브레이크를 밟아도 조향(LKAS)을 유지합니다. 가감속(ACC)은 브레이크를 밟는 즉시 해제됩니다. (변경 후 재부팅 필요)",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "AutoBrakeHoldEnabled",
      "신호대기 정차 시 오토홀드 (엑셀 해제)",
      "앞차가 없어도 핸들 MAIN + 조향유지(LKAS)가 켜진 D단 주행 중 브레이크를 밟아 완전 정차(약 0.7초)하면 발을 떼도 정차를 유지합니다. 엑셀을 살짝 밟거나 크루즈(SET/RES)를 누르면 즉시 해제됩니다. (장시간 주정차 시 반드시 P단 사용)",
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "FastStartEnabled",
      "정차 후 빠른 출발 (콤마 페달)",
      "정차 상태에서 앞차가 출발할 때 브레이크를 더 빠르게 풀고 경쾌하게 출발합니다.",
      "../assets/offroad/icon_speed_limit.png",
    },
    {
      "VisionCurveDecel",
      "비전 커브 자동 감속",
      "주행 모델이 예측한 전방 도로 곡률에 따라 커브 진입 전 자동으로 감속합니다.",
      "../assets/offroad/icon_road.png",
    },
    {
      "NaviSpeedLimitEnabled",
      "내비 과속카메라·구간단속 감속",
      "티맵/네이버 연동 앱(CarrotMan·NDA·Mappy, UDP 7707/8433)으로 카메라·구간단속·방지턱·분기점 자동 감속을 수행합니다.",
      "../assets/offroad/icon_speed_limit.png",
    },
    {
      "NaviSpeedMargin5",
      "내비 제한속도 +5% 여유 적용",
      "과속카메라·구간단속 목표 속도에 +5% 여유를 둡니다. 끄면 제한속도에 정확히 맞춥니다.",
      "../assets/offroad/icon_metric.png",
    },
    {
      "OvertakeBoostEnabled",
      "안전 추월 가속 보조",
      "50km/h 이상에서 차선변경(깜빡이) 또는 전방이 비고 설정속도와 차이가 클 때, 카메라·커브·장애물이 없는 경우에만 부드럽고 경쾌하게 가속합니다.",
      "../assets/offroad/icon_speed_limit.png",
    },
    {
      "LeadDetectSoundEnabled",
      "앞차·장애물 감지 알림음",
      "주행 중 전방에 새로운 앞차나 장애물이 감지되면 부드러운 짧은 상승음(띠링)으로 알려줍니다.",
      "../assets/offroad/icon_warning.png",
    },
    {
      "SteerLostSoundEnabled",
      "핸들 조향 해제 알림음",
      "주행 중 저속 해제·조향 오류 등으로 핸들 조향이 풀리면 앞차 감지음과 다른 낮은 하강음(뚜둔)으로 알려줍니다.",
      "../assets/offroad/icon_warning.png",
    },
    {
      "SteerSatSlowdownEnabled",
      "조향 한계 자동 감속 (커브 안전)",
      "커브 주행 중 핸들 조향 토크가 한계(84%+)에 가까워지면 속도를 부드럽게 줄여 차선을 안전하게 유지합니다.",
      "../assets/offroad/icon_road.png",
    },

#ifdef ENABLE_MAPS
    {
      "NavSettingTime24h",
      "도착 예정 시간 24시간 표시",
      "오전/오후 대신 24시간 형식으로 표시합니다.",
      "../assets/offroad/icon_metric.png",
    },
#endif

  };

  Params params;

  //if (params.getBool("DisableRadar_Allow")) {
    //toggles.push_back({
      //"DisableRadar",
      //"openpilot Longitudinal Control",
      //"openpilot will disable the car's radar and will take over control of gas and brakes. Warning: this disables AEB!",
      //"../assets/offroad/icon_speed_limit.png",
    //});
  //}

  // Toggles that are read dynamically at runtime can safely be changed even while ignition ON
  const std::set<QString> live_toggles = {
    "IsMetric",
    "NudgelessALC",
    "VisionCurveDecel",
    "NaviSpeedLimitEnabled",
    "NaviSpeedMargin5",
    "OvertakeBoostEnabled",
    "LeadDetectSoundEnabled",
    "SteerLostSoundEnabled",
    "SteerSatSlowdownEnabled",
    "AutoBrakeHoldEnabled",
  };

  for (auto &[param, title, desc, icon] : toggles) {
    auto toggle = new ParamControl(param, title, desc, icon, this);
    bool locked = params.getBool((param + "Lock").toStdString());
    toggle->setEnabled(!locked);
    if (!locked && live_toggles.find(param) == live_toggles.end()) {
      connect(parent, &SettingsWindow::offroadTransition, toggle, &ParamControl::setEnabled);
    }
    addItem(toggle);
  }
}

DevicePanel::DevicePanel(SettingsWindow *parent) : ListWidget(parent) {
  setSpacing(50);
  addItem(new LabelControl("동글 ID", getDongleId().value_or("없음")));
  addItem(new LabelControl("시리얼 번호", params.get("HardwareSerial").c_str()));

  // offroad-only buttons

  auto dcamBtn = new ButtonControl("운전자 카메라", "미리보기",
                                   "운전자 모니터링이 가장 잘 되도록 기기 장착 각도를 확인합니다. (시동 OFF 상태에서만 가능)");
  connect(dcamBtn, &ButtonControl::clicked, [=]() { emit showDriverView(); });
  addItem(dcamBtn);

  auto resetCalibBtn = new ButtonControl("캘리브레이션 초기화", "초기화", " ");
  connect(resetCalibBtn, &ButtonControl::showDescription, this, &DevicePanel::updateCalibDescription);
  connect(resetCalibBtn, &ButtonControl::clicked, [&]() {
    if (ConfirmationDialog::confirm("캘리브레이션을 초기화하시겠습니까?", this)) {
      params.remove("CalibrationParams");
    }
  });
  addItem(resetCalibBtn);

  if (!params.getBool("Passive")) {
    auto retrainingBtn = new ButtonControl("사용 안내 다시보기", "보기", "오픈파일럿의 기능과 주의사항 안내를 다시 확인합니다.");
    connect(retrainingBtn, &ButtonControl::clicked, [=]() {
      if (ConfirmationDialog::confirm("사용 안내를 다시 보시겠습니까?", this)) {
        emit reviewTrainingGuide();
      }
    });
    addItem(retrainingBtn);
  }

  if (Hardware::TICI()) {
    auto regulatoryBtn = new ButtonControl("인증 정보", "보기", "");
    connect(regulatoryBtn, &ButtonControl::clicked, [=]() {
      const std::string txt = util::read_file("../assets/offroad/fcc.html");
      RichTextDialog::alert(QString::fromStdString(txt), this);
    });
    addItem(regulatoryBtn);
  }

  QObject::connect(parent, &SettingsWindow::offroadTransition, [=](bool offroad) {
    for (auto btn : findChildren<ButtonControl *>()) {
      btn->setEnabled(offroad);
    }
  });

  // power buttons
  QHBoxLayout *power_layout = new QHBoxLayout();
  power_layout->setSpacing(30);

  QPushButton *reboot_btn = new QPushButton("재부팅");
  reboot_btn->setObjectName("reboot_btn");
  power_layout->addWidget(reboot_btn);
  QObject::connect(reboot_btn, &QPushButton::clicked, this, &DevicePanel::reboot);

  QPushButton *poweroff_btn = new QPushButton("전원 끄기");
  poweroff_btn->setObjectName("poweroff_btn");
  power_layout->addWidget(poweroff_btn);
  QObject::connect(poweroff_btn, &QPushButton::clicked, this, &DevicePanel::poweroff);

  setStyleSheet(R"(
    #reboot_btn { height: 120px; border-radius: 15px; background-color: #393939; }
    #reboot_btn:pressed { background-color: #4a4a4a; }
    #poweroff_btn { height: 120px; border-radius: 15px; background-color: #E22C2C; }
    #poweroff_btn:pressed { background-color: #FF2424; }
  )");
  addItem(power_layout);
}

void DevicePanel::updateCalibDescription() {
  QString desc =
      "기기는 좌우 4°, 상하 5° 이내로 장착되어야 합니다. 오픈파일럿은 주행 중 자동으로 보정하므로 보통 초기화가 필요하지 않습니다.";
  std::string calib_bytes = Params().get("CalibrationParams");
  if (!calib_bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(calib_bytes.data(), calib_bytes.size()));
      auto calib = cmsg.getRoot<cereal::Event>().getLiveCalibration();
      if (calib.getCalStatus() != 0) {
        double pitch = calib.getRpyCalib()[1] * (180 / M_PI);
        double yaw = calib.getRpyCalib()[2] * (180 / M_PI);
        desc += QString(" 현재 기기 각도: %2 %1°, %4 %3°")
                    .arg(QString::number(std::abs(pitch), 'g', 1), pitch > 0 ? "아래(숙임)" : "위(들림)",
                         QString::number(std::abs(yaw), 'g', 1), yaw > 0 ? "오른쪽" : "왼쪽");
      }
    } catch (kj::Exception) {
      qInfo() << "invalid CalibrationParams";
    }
  }
  qobject_cast<ButtonControl *>(sender())->setDescription(desc);
}

void DevicePanel::reboot() {
  if (QUIState::ui_state.status == UIStatus::STATUS_DISENGAGED) {
    if (ConfirmationDialog::confirm("재부팅하시겠습니까?", this)) {
      // Check engaged again in case it changed while the dialog was open
      if (QUIState::ui_state.status == UIStatus::STATUS_DISENGAGED) {
        Params().putBool("DoReboot", true);
      }
    }
  } else {
    ConfirmationDialog::alert("주행 보조를 해제한 뒤 재부팅하세요.", this);
  }
}

void DevicePanel::poweroff() {
  if (QUIState::ui_state.status == UIStatus::STATUS_DISENGAGED) {
    if (ConfirmationDialog::confirm("전원을 끄시겠습니까?", this)) {
      // Check engaged again in case it changed while the dialog was open
      if (QUIState::ui_state.status == UIStatus::STATUS_DISENGAGED) {
        Params().putBool("DoShutdown", true);
      }
    }
  } else {
    ConfirmationDialog::alert("주행 보조를 해제한 뒤 전원을 끄세요.", this);
  }
}

SoftwarePanel::SoftwarePanel(QWidget* parent) : ListWidget(parent) {
  gitBranchLbl = new LabelControl("Git 브랜치");
  gitCommitLbl = new LabelControl("Git 커밋");
  osVersionLbl = new LabelControl("OS 버전");
  versionLbl = new LabelControl("버전", "", QString::fromStdString(params.get("ReleaseNotes")).trimmed());
  lastUpdateLbl = new LabelControl("마지막 업데이트 확인", "", "마지막으로 업데이트를 확인한 시각입니다. 업데이트 확인은 시동 OFF 상태에서만 실행됩니다.");
  updateBtn = new ButtonControl("업데이트 확인", "");
  connect(updateBtn, &ButtonControl::clicked, [=]() {
    if (params.getBool("IsOffroad")) {
      fs_watch->addPath(QString::fromStdString(params.getParamPath("LastUpdateTime")));
      fs_watch->addPath(QString::fromStdString(params.getParamPath("UpdateFailedCount")));
      updateBtn->setText("확인 중");
      updateBtn->setEnabled(false);
    }
    std::system("pkill -1 -f selfdrive.updated");
  });


  auto uninstallBtn = new ButtonControl(getBrand() + " 삭제", "삭제");
  connect(uninstallBtn, &ButtonControl::clicked, [&]() {
    if (ConfirmationDialog::confirm("정말 삭제하시겠습니까?", this)) {
      params.putBool("DoUninstall", true);
    }
  });
  connect(parent, SIGNAL(offroadTransition(bool)), uninstallBtn, SLOT(setEnabled(bool)));

  QWidget *widgets[] = {versionLbl, lastUpdateLbl, updateBtn, gitBranchLbl, gitCommitLbl, osVersionLbl, uninstallBtn};
  for (QWidget* w : widgets) {
    addItem(w);
  }

  fs_watch = new QFileSystemWatcher(this);
  QObject::connect(fs_watch, &QFileSystemWatcher::fileChanged, [=](const QString path) {
    if (path.contains("UpdateFailedCount") && std::atoi(params.get("UpdateFailedCount").c_str()) > 0) {
      lastUpdateLbl->setText("업데이트 확인 실패");
      updateBtn->setText("확인");
      updateBtn->setEnabled(true);
    } else if (path.contains("LastUpdateTime")) {
      updateLabels();
    }
  });
}

void SoftwarePanel::showEvent(QShowEvent *event) {
  updateLabels();
}

void SoftwarePanel::updateLabels() {
  QString lastUpdate = "";
  auto tm = params.get("LastUpdateTime");
  if (!tm.empty()) {
    lastUpdate = timeAgo(QDateTime::fromString(QString::fromStdString(tm + "Z"), Qt::ISODate));
  }

  versionLbl->setText(getBrandVersion());
  lastUpdateLbl->setText(lastUpdate);
  updateBtn->setText("확인");
  updateBtn->setEnabled(true);
  gitBranchLbl->setText(QString::fromStdString(params.get("GitBranch")));
  gitCommitLbl->setText(QString::fromStdString(params.get("GitCommit")).left(10));
  osVersionLbl->setText(QString::fromStdString(Hardware::get_os_version()).trimmed());
}

QWidget * network_panel(QWidget * parent) {
#ifdef QCOM
  QWidget *w = new QWidget(parent);
  QVBoxLayout *layout = new QVBoxLayout(w);
  layout->setContentsMargins(50, 0, 50, 0);

  ListWidget *list = new ListWidget();
  list->setSpacing(30);
  // wifi + tethering buttons
  auto wifiBtn = new ButtonControl("Wi-Fi 설정", "열기");
  QObject::connect(wifiBtn, &ButtonControl::clicked, [=]() { HardwareEon::launch_wifi(); });
  list->addItem(wifiBtn);

  auto tetheringBtn = new ButtonControl("테더링 설정", "열기");
  QObject::connect(tetheringBtn, &ButtonControl::clicked, [=]() { HardwareEon::launch_tethering(); });
  list->addItem(tetheringBtn);

  // SSH key management
  list->addItem(new SshToggle());
  list->addItem(new SshControl());

  layout->addWidget(list);
  layout->addStretch(1);
#else
  Networking *w = new Networking(parent);
#endif
  return w;
}

void SettingsWindow::showEvent(QShowEvent *event) {
  panel_widget->setCurrentIndex(0);
  nav_btns->buttons()[0]->setChecked(true);
}

SettingsWindow::SettingsWindow(QWidget *parent) : QFrame(parent) {

  // setup two main layouts
  sidebar_widget = new QWidget;
  QVBoxLayout *sidebar_layout = new QVBoxLayout(sidebar_widget);
  sidebar_layout->setMargin(0);
  panel_widget = new QStackedWidget();
  panel_widget->setStyleSheet(R"(
    border-radius: 30px;
    background-color: #292929;
  )");

  // close button
  QPushButton *close_btn = new QPushButton("×");
  close_btn->setStyleSheet(R"(
    QPushButton {
      font-size: 140px;
      padding-bottom: 20px;
      font-weight: bold;
      border 1px grey solid;
      border-radius: 100px;
      background-color: #292929;
      font-weight: 400;
    }
    QPushButton:pressed {
      background-color: #3B3B3B;
    }
  )");
  close_btn->setFixedSize(200, 200);
  sidebar_layout->addSpacing(45);
  sidebar_layout->addWidget(close_btn, 0, Qt::AlignCenter);
  QObject::connect(close_btn, &QPushButton::clicked, this, &SettingsWindow::closeSettings);

  // setup panels
  DevicePanel *device = new DevicePanel(this);
  QObject::connect(device, &DevicePanel::reviewTrainingGuide, this, &SettingsWindow::reviewTrainingGuide);
  QObject::connect(device, &DevicePanel::showDriverView, this, &SettingsWindow::showDriverView);

  QList<QPair<QString, QWidget *>> panels = {
    {"기기", device},
    {"네트워크", network_panel(this)},
    {"기능 설정", new TogglesPanel(this)},
    {"소프트웨어", new SoftwarePanel(this)},
  };

#ifdef ENABLE_MAPS
  auto map_panel = new MapPanel(this);
  panels.push_back({"내비게이션", map_panel});
  QObject::connect(map_panel, &MapPanel::closeSettings, this, &SettingsWindow::closeSettings);
#endif

  const int padding = panels.size() > 3 ? 25 : 35;

  nav_btns = new QButtonGroup(this);
  for (auto &[name, panel] : panels) {
    QPushButton *btn = new QPushButton(name);
    btn->setCheckable(true);
    btn->setChecked(nav_btns->buttons().size() == 0);
    btn->setStyleSheet(QString(R"(
      QPushButton {
        color: grey;
        border: none;
        background: none;
        font-size: 65px;
        font-weight: 500;
        padding-top: %1px;
        padding-bottom: %1px;
      }
      QPushButton:checked {
        color: white;
      }
      QPushButton:pressed {
        color: #ADADAD;
      }
    )").arg(padding));

    nav_btns->addButton(btn);
    sidebar_layout->addWidget(btn, 0, Qt::AlignRight);

    const int lr_margin = name != "네트워크" ? 50 : 0;  // Network panel handles its own margins
    panel->setContentsMargins(lr_margin, 25, lr_margin, 25);

    ScrollView *panel_frame = new ScrollView(panel, this);
    panel_widget->addWidget(panel_frame);

    QObject::connect(btn, &QPushButton::clicked, [=, w = panel_frame]() {
      btn->setChecked(true);
      panel_widget->setCurrentWidget(w);
    });
  }
  sidebar_layout->setContentsMargins(50, 50, 100, 50);

  // main settings layout, sidebar + main panel
  QHBoxLayout *main_layout = new QHBoxLayout(this);

  sidebar_widget->setFixedWidth(500);
  main_layout->addWidget(sidebar_widget);
  main_layout->addWidget(panel_widget);

  setStyleSheet(R"(
    * {
      color: white;
      font-size: 50px;
    }
    SettingsWindow {
      background-color: black;
    }
  )");
}

void SettingsWindow::hideEvent(QHideEvent *event) {
#ifdef QCOM
  HardwareEon::close_activities();
#endif
}
