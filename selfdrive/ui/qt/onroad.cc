#include "selfdrive/ui/qt/onroad.h"

#include <cmath>

#include <QDebug>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>

#include "selfdrive/common/timing.h"
#include "selfdrive/ui/qt/util.h"
#ifdef ENABLE_MAPS
#include "selfdrive/ui/qt/maps/map.h"
#include "selfdrive/ui/qt/maps/map_helpers.h"
#endif

static QString toKoreanTag(const QString &tag) {
  if (tag == "CAM") return "단속";
  if (tag == "REAR") return "후방유지";
  if (tag == "AVG") return "구간";
  if (tag == "BUMP") return "방지턱";
  if (tag == "ZONE") return "보호구역";
  if (tag == "CURVE") return "커브";
  if (tag == "TORQ") return "조향감속";
  if (tag == "IC") return "분기점";
  if (tag == "TOLL") return "요금소";
  if (tag == "LEFT") return "좌회전";
  if (tag == "RIGHT") return "우회전";
  if (tag == "UTURN") return "유턴";
  if (tag == "TURN") return "회전";
  return tag;
}

OnroadWindow::OnroadWindow(QWidget *parent) : QWidget(parent) {
  QVBoxLayout *main_layout  = new QVBoxLayout(this);
  main_layout->setMargin(bdr_s);
  QStackedLayout *stacked_layout = new QStackedLayout;
  stacked_layout->setStackingMode(QStackedLayout::StackAll);
  main_layout->addLayout(stacked_layout);

  QStackedLayout *road_view_layout = new QStackedLayout;
  road_view_layout->setStackingMode(QStackedLayout::StackAll);
  nvg = new NvgWindow(VISION_STREAM_RGB_BACK, this);
  road_view_layout->addWidget(nvg);
  hud = new OnroadHud(this);
  road_view_layout->addWidget(hud);

  QWidget * split_wrapper = new QWidget;
  split = new QHBoxLayout(split_wrapper);
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(0);
  split->addLayout(road_view_layout);

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(this, &OnroadWindow::updateStateSignal, this, &OnroadWindow::updateState);
  QObject::connect(this, &OnroadWindow::offroadTransitionSignal, this, &OnroadWindow::offroadTransition);
}

void OnroadWindow::updateState(const UIState &s) {
  QColor bgColor = bg_colors[s.status];
  Alert alert = Alert::get(*(s.sm), s.scene.started_frame);
  if (s.sm->updated("controlsState") || !alert.equal({})) {
    if (alert.type == "controlsUnresponsive") {
      bgColor = bg_colors[STATUS_ALERT];
    }
    alerts->updateAlert(alert, bgColor);
  }

  hud->updateState(s);

  if (bg != bgColor) {
    // repaint border
    bg = bgColor;
    update();
  }
}

void OnroadWindow::mousePressEvent(QMouseEvent* e) {
  bool sidebarVisible = geometry().x() > 0;
  // Bottom-right quick Screen OFF pill hit-box (tap anywhere on dark screen to wake instantly)
  if (!sidebarVisible) {
    const QRect screen_off_rc(width() - 230 - bdr_s * 2, height() - 120 - bdr_s, 230, 105);
    if (screen_off_rc.contains(e->pos())) {
      QUIState::ui_state.request_screen_off = true;
      return;
    }
  }
  if (map != nullptr) {
    map->setVisible(!sidebarVisible && !map->isVisible());
  }
  // propagation event to parent(HomeWindow)
  QWidget::mousePressEvent(e);
}

void OnroadWindow::offroadTransition(bool offroad) {
#ifdef ENABLE_MAPS
  if (!offroad) {
    if (map == nullptr && (QUIState::ui_state.has_prime || !MAPBOX_TOKEN.isEmpty())) {
      MapWindow * m = new MapWindow(get_mapbox_settings());
      m->setFixedWidth(topWidget(this)->width() / 2);
      QObject::connect(this, &OnroadWindow::offroadTransitionSignal, m, &MapWindow::offroadTransition);
      split->addWidget(m, 0, Qt::AlignRight);
      map = m;
    }
  }
#endif

  alerts->updateAlert({}, bg);

  // update stream type
  bool wide_cam = Hardware::TICI() && Params().getBool("EnableWideCamera");
  nvg->setStreamType(wide_cam ? VISION_STREAM_RGB_WIDE : VISION_STREAM_RGB_BACK);
}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.fillRect(rect(), QColor(bg.red(), bg.green(), bg.blue(), 255));
}

// ***** onroad widgets *****

// OnroadAlerts
void OnroadAlerts::updateAlert(const Alert &a, const QColor &color) {
  if (!alert.equal(a) || color != bg) {
    alert = a;
    bg = color;
    update();
  }
}

void OnroadAlerts::paintEvent(QPaintEvent *event) {
  if (alert.size == cereal::ControlsState::AlertSize::NONE) {
    return;
  }
  static std::map<cereal::ControlsState::AlertSize, const int> alert_sizes = {
    {cereal::ControlsState::AlertSize::SMALL, 271},
    {cereal::ControlsState::AlertSize::MID, 420},
    {cereal::ControlsState::AlertSize::FULL, height()},
  };
  int h = alert_sizes[alert.size];
  QRect r = QRect(0, height() - h, width(), h);

  QPainter p(this);

  // draw background + gradient
  p.setPen(Qt::NoPen);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  p.setBrush(QBrush(bg));
  p.drawRect(r);

  QLinearGradient g(0, r.y(), 0, r.bottom());
  g.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.05));
  g.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0.35));

  p.setCompositionMode(QPainter::CompositionMode_DestinationOver);
  p.setBrush(QBrush(g));
  p.fillRect(r, g);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  // text
  const QPoint c = r.center();
  p.setPen(QColor(0xff, 0xff, 0xff));
  p.setRenderHint(QPainter::TextAntialiasing);
  if (alert.size == cereal::ControlsState::AlertSize::SMALL) {
    configFont(p, "Open Sans", 74, "SemiBold");
    p.drawText(r, Qt::AlignCenter, alert.text1);
  } else if (alert.size == cereal::ControlsState::AlertSize::MID) {
    configFont(p, "Open Sans", 88, "Bold");
    p.drawText(QRect(0, c.y() - 125, width(), 150), Qt::AlignHCenter | Qt::AlignTop, alert.text1);
    configFont(p, "Open Sans", 66, "Regular");
    p.drawText(QRect(0, c.y() + 21, width(), 90), Qt::AlignHCenter, alert.text2);
  } else if (alert.size == cereal::ControlsState::AlertSize::FULL) {
    bool l = alert.text1.length() > 15;
    configFont(p, "Open Sans", l ? 132 : 177, "Bold");
    p.drawText(QRect(0, r.y() + (l ? 240 : 270), width(), 600), Qt::AlignHCenter | Qt::TextWordWrap, alert.text1);
    configFont(p, "Open Sans", 88, "Regular");
    p.drawText(QRect(0, r.height() - (l ? 361 : 420), width(), 300), Qt::AlignHCenter | Qt::TextWordWrap, alert.text2);
  }
}

// OnroadHud
OnroadHud::OnroadHud(QWidget *parent) : QWidget(parent) {
  engage_img = QPixmap("../assets/img_chffr_wheel.png").scaled(img_size, img_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  dm_img = QPixmap("../assets/img_driver_face.png").scaled(img_size, img_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);

  connect(this, &OnroadHud::valueChanged, [=] { update(); });
}

void OnroadHud::updateState(const UIState &s) {
  const int SET_SPEED_NA = 255;
  const SubMaster &sm = *(s.sm);
  const auto cs = sm["controlsState"].getControlsState();
  const auto carState = sm["carState"].getCarState();

  float maxspeed = cs.getVCruise();
  bool cruise_set = maxspeed > 0 && (int)maxspeed != SET_SPEED_NA;
  if (cruise_set && !s.scene.is_metric) {
    maxspeed *= KM_TO_MILE;
  }
  QString maxspeed_str = cruise_set ? QString::number(std::nearbyint(maxspeed)) : "N/A";
  float cur_speed = std::max(0.0, carState.getVEgo() * (s.scene.is_metric ? MS_TO_KPH : MS_TO_MPH));
  float cur_steeringTorque = std::abs((float)carState.getSteeringTorque())-1200;

  setProperty("is_cruise_set", cruise_set);
  setProperty("speed", QString::number(std::nearbyint(cur_speed)));
  setProperty("maxSpeed", maxspeed_str);
  setProperty("speedUnit", s.scene.is_metric ? "km/h" : "mph");
  setProperty("hideDM", cs.getAlertSize() != cereal::ControlsState::AlertSize::NONE);
  setProperty("status", s.status);

  setProperty("paused", cs.getPaused());
  setProperty("enabled", cs.getEnabled());
  setProperty("lkasEnabled", cs.getLkasEnabled());
  setProperty("accEnabled", carState.getCruiseState().getEnabled());
  setProperty("steeringPressed", carState.getSteeringPressed());
  setProperty("steeringTorque", cur_steeringTorque);

  // Read compact Auto-Hold state at 10Hz for instant visual feedback when latching/releasing brake hold
  if (sm.frame % (UI_FREQ / 10) == 0) {
    QFile hold_file("/tmp/auto_hold_active");
    if (hold_file.open(QIODevice::ReadOnly)) {
      const QByteArray raw_hold = hold_file.readAll().trimmed();
      hold_file.close();
      setProperty("hudAutoHold", raw_hold == "1");
    } else {
      setProperty("hudAutoHold", false);
    }
  }

  // Read compact navi / curve / gap HUD telemetry at 5Hz
  if (sm.frame % (UI_FREQ / 5) == 0) {
    QFile hud_file("/tmp/pilot_hud.json");
    if (hud_file.open(QIODevice::ReadOnly)) {
      const QJsonDocument doc = QJsonDocument::fromJson(hud_file.readAll());
      hud_file.close();
      if (doc.isObject()) {
        const QJsonObject obj = doc.object();
        setProperty("hudGap", obj.value("gap").toInt(2));
        setProperty("hudNaviOk", obj.value("navi_ok").toBool(false));
        setProperty("hudSpeedLimit", obj.value("speed_limit").toInt(0));
        setProperty("hudCamDist", obj.value("cam_dist").toInt(0));
        setProperty("hudCamTag", obj.value("cam_tag").toString());
        setProperty("hudActiveTarget", obj.value("active_target").toInt(0));
        setProperty("hudActiveReason", obj.value("active_reason").toString());
        setProperty("hudTurnTag", obj.value("turn_tag").toString());
        setProperty("hudTurnDist", obj.value("turn_dist").toInt(0));
      }
    }
  }

  // update engageability and DM icons at 2Hz
  if (sm.frame % (UI_FREQ / 2) == 0) {
    setProperty("engageable", cs.getEngageable() || cs.getEnabled());
    setProperty("dmActive", sm["driverMonitoringState"].getDriverMonitoringState().getIsActiveMode());
  }
}

void OnroadHud::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);

  // Header gradient
  QLinearGradient bg(0, header_h - (header_h / 2.5), 0, header_h);
  bg.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.45));
  bg.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0));
  p.fillRect(0, 0, width(), header_h, bg);

  // max speed
  QRect rc(bdr_s * 2, bdr_s * 1.5, 184, 202);
  p.setPen(QPen(QColor(0xff, 0xff, 0xff, 100), 10));
  p.setBrush(QColor(0, 0, 0, 100));
  p.drawRoundedRect(rc, 20, 20);
  p.setPen(Qt::NoPen);

  configFont(p, "Open Sans", 48, "Regular");
  drawText(p, rc.center().x(), 118, "MAX", is_cruise_set ? 200 : 100);
  if (is_cruise_set) {
    configFont(p, "Open Sans", 88, is_cruise_set ? "Bold" : "SemiBold");
    drawText(p, rc.center().x(), 212, maxSpeed, 255);
  } else {
    configFont(p, "Open Sans", 80, "SemiBold");
    drawText(p, rc.center().x(), 212, maxSpeed, 100);
  }

  // current speed
  configFont(p, "Open Sans", 176, "Bold");
  drawText(p, rect().center().x(), 210, speed);
  configFont(p, "Open Sans", 66, "Regular");
  drawText(p, rect().center().x(), 290, speedUnit, 200);

  // engage-ability icon
  const int wheel_cx = rect().right() - radius / 2 - bdr_s * 2;
  const int wheel_cy = radius / 2 + int(bdr_s * 1.5);
  const bool mads_steer_only = enabled && lkasEnabled && !accEnabled && !paused;
  if (engageable) {
    QColor wheel_bg = mads_steer_only ? QColor(0x00, 0xB8, 0xD4, 0xf1) : bg_colors[status];
    drawIcon(p, wheel_cx, wheel_cy, engage_img, wheel_bg, 1.0);
  }

  p.setOpacity(1.0);

  // Follow gap compact badge below MAX box
  const int gap_clamped = std::clamp(hudGap, 1, 4);
  const QRect gap_rc(rc.left(), rc.bottom() + 18, rc.width(), 78);
  p.setPen(QPen(QColor(0xff, 0xff, 0xff, 90), 4));
  p.setBrush(QColor(0, 0, 0, 120));
  p.drawRoundedRect(gap_rc, 16, 16);
  configFont(p, "Open Sans", 28, "SemiBold");
  drawText(p, gap_rc.center().x(), gap_rc.top() + 34, QString("차간 %1").arg(gap_clamped), 230);
  const int bar_gap = 8;
  const int bar_w = (gap_rc.width() - 36 - bar_gap * 3) / 4;
  const int bar_y = gap_rc.bottom() - 22;
  p.setPen(Qt::NoPen);
  for (int i = 0; i < 4; ++i) {
    QColor bar_col = (i < gap_clamped) ? QColor(0x00, 0xE6, 0x76, 235) : QColor(0xff, 0xff, 0xff, 55);
    p.setBrush(bar_col);
    p.drawRoundedRect(gap_rc.left() + 18 + i * (bar_w + bar_gap), bar_y, bar_w, 12, 4, 4);
  }

  // Active deceleration target pill next to MAX box
  if (hudActiveTarget > 0 && !hudActiveReason.isEmpty()) {
    const QRect decel_rc(rc.right() + 18, rc.top() + 14, 260, 88);
    p.setPen(QPen(QColor(0xFF, 0x98, 0x00, 230), 5));
    p.setBrush(QColor(0x22, 0x16, 0x00, 195));
    p.drawRoundedRect(decel_rc, 18, 18);
    configFont(p, "Open Sans", 38, "Bold");
    drawText(p, decel_rc.center().x(), decel_rc.center().y() + 16,
             QString("%1 %2").arg(toKoreanTag(hudActiveReason)).arg(hudActiveTarget), 255);
  }

  // Korean-style speed limit / camera sign below GAP box
  if (hudSpeedLimit > 0) {
    const int sign_r = 82;
    const int sign_cx = rc.center().x();
    const int sign_cy = gap_rc.bottom() + 36 + sign_r;
    const bool is_warn_sign = (hudCamTag == "BUMP" || hudCamTag == "ZONE");
    const QColor ring_col = is_warn_sign ? QColor(0xFB, 0x8C, 0x00, 245) : QColor(0xE5, 0x39, 0x35, 245);

    p.setPen(QPen(ring_col, 14));
    p.setBrush(QColor(0xff, 0xff, 0xff, 240));
    p.drawEllipse(QPoint(sign_cx, sign_cy), sign_r, sign_r);

    p.setPen(QColor(0x11, 0x11, 0x11, 255));
    configFont(p, "Open Sans", hudSpeedLimit >= 100 ? 62 : 74, "Bold");
    p.drawText(QRect(sign_cx - sign_r, sign_cy - sign_r, sign_r * 2, sign_r * 2),
               Qt::AlignCenter, QString::number(hudSpeedLimit));

    if (!hudCamTag.isEmpty() && hudCamTag != "LIMIT") {
      const QRect tag_rc(sign_cx - 72, sign_cy - sign_r - 22, 144, 38);
      p.setPen(Qt::NoPen);
      p.setBrush(ring_col);
      p.drawRoundedRect(tag_rc, 10, 10);
      configFont(p, "Open Sans", 24, "Bold");
      drawText(p, tag_rc.center().x(), tag_rc.bottom() - 6, toKoreanTag(hudCamTag), 255);
    }

    if (hudCamDist > 0) {
      const QRect dist_rc(sign_cx - 86, sign_cy + sign_r + 14, 172, 48);
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(0, 0, 0, 160));
      p.drawRoundedRect(dist_rc, 12, 12);
      configFont(p, "Open Sans", 34, "Bold");
      drawText(p, dist_rc.center().x(), dist_rc.bottom() - 8, QString("%1m").arg(hudCamDist), 255);
    }
  }

  // Right-side compact status badges below wheel icon (MADS LKAS / AUTO HOLD / NAVI / TURN)
  int right_y = wheel_cy + radius / 2 + 18;
  if (mads_steer_only) {
    const QRect lkas_rc(wheel_cx - 88, right_y, 176, 48);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0x00, 0xB8, 0xD4, 210));
    p.drawRoundedRect(lkas_rc, 12, 12);
    configFont(p, "Open Sans", 30, "Bold");
    drawText(p, lkas_rc.center().x(), lkas_rc.bottom() - 8, "조향유지", 255);
    right_y += 58;
  }
  if (hudAutoHold) {
    const QRect hold_rc(wheel_cx - 88, right_y, 176, 50);
    p.setPen(QPen(QColor(0xB9, 0xF6, 0xCA, 235), 3));
    p.setBrush(QColor(0x00, 0xC8, 0x53, 235));
    p.drawRoundedRect(hold_rc, 12, 12);
    configFont(p, "Open Sans", 30, "Bold");
    drawText(p, hold_rc.center().x(), hold_rc.bottom() - 9, "오토홀드", 255);
    right_y += 60;
  }
  if (hudNaviOk) {
    const QRect navi_rc(wheel_cx - 82, right_y, 164, 48);
    p.setPen(QPen(QColor(0x00, 0xE6, 0x76, 200), 3));
    p.setBrush(QColor(0, 0, 0, 150));
    p.drawRoundedRect(navi_rc, 12, 12);
    configFont(p, "Open Sans", 30, "Bold");
    drawText(p, navi_rc.center().x(), navi_rc.bottom() - 9, "내비연동", 240);
    right_y += 58;

    if (hudTurnDist > 0 && !hudTurnTag.isEmpty()) {
      const QRect turn_rc(wheel_cx - 114, right_y, 228, 52);
      p.setPen(QPen(QColor(0x29, 0xB6, 0xF6, 220), 3));
      p.setBrush(QColor(0, 0, 0, 165));
      p.drawRoundedRect(turn_rc, 12, 12);
      configFont(p, "Open Sans", 28, "Bold");
      drawText(p, turn_rc.center().x(), turn_rc.bottom() - 10,
               QString("%1 %2m").arg(toKoreanTag(hudTurnTag)).arg(hudTurnDist), 255);
    }
  }

  // dm icon
  if (!hideDM) {
    drawIcon(p, radius / 2 + (bdr_s * 2), rect().bottom() - footer_h / 2,
             dm_img, QColor(0, 0, 0, 70), dmActive ? 1.0 : 0.2);
  }

  // Bottom-right compact 1-tap Screen OFF button for night driving
  const QRect off_btn_rc(rect().right() - 196 - bdr_s * 2, rect().bottom() - 96 - bdr_s, 196, 76);
  p.setPen(QPen(QColor(0xff, 0xff, 0xff, 90), 3));
  p.setBrush(QColor(0, 0, 0, 125));
  p.drawRoundedRect(off_btn_rc, 18, 18);
  configFont(p, "Open Sans", 30, "SemiBold");
  drawText(p, off_btn_rc.center().x(), off_btn_rc.center().y() + 12, "화면 끄기", 220);
}

void OnroadHud::drawText(QPainter &p, int x, int y, const QString &text, int alpha) {
  QFontMetrics fm(p.font());
  QRect init_rect = fm.boundingRect(text);
  QRect real_rect = fm.boundingRect(init_rect, 0, text);
  real_rect.moveCenter({x, y - real_rect.height() / 2});

  p.setPen(QColor(0xff, 0xff, 0xff, alpha));
  p.drawText(real_rect.x(), real_rect.bottom(), text);
}

void OnroadHud::drawIcon(QPainter &p, int x, int y, QPixmap &img, QBrush bg, float opacity) {
  p.setPen(Qt::NoPen);
  p.setBrush(bg);
  p.drawEllipse(x - radius / 2, y - radius / 2, radius, radius);
  p.setOpacity(opacity);
  p.drawPixmap(x - img_size / 2, y - img_size / 2, img);
}

// NvgWindow
void NvgWindow::initializeGL() {
  CameraViewWidget::initializeGL();
  qInfo() << "OpenGL version:" << QString((const char*)glGetString(GL_VERSION));
  qInfo() << "OpenGL vendor:" << QString((const char*)glGetString(GL_VENDOR));
  qInfo() << "OpenGL renderer:" << QString((const char*)glGetString(GL_RENDERER));
  qInfo() << "OpenGL language version:" << QString((const char*)glGetString(GL_SHADING_LANGUAGE_VERSION));

  prev_draw_t = millis_since_boot();
  setBackgroundColor(bg_colors[STATUS_DISENGAGED]);
}

void NvgWindow::updateFrameMat(int w, int h) {
  CameraViewWidget::updateFrameMat(w, h);

  UIState *s = &QUIState::ui_state;
  s->fb_w = w;
  s->fb_h = h;
  auto intrinsic_matrix = s->wide_camera ? ecam_intrinsic_matrix : fcam_intrinsic_matrix;
  float zoom = ZOOM / intrinsic_matrix.v[0];
  if (s->wide_camera) {
    zoom *= 0.5;
  }
  // Apply transformation such that video pixel coordinates match video
  // 1) Put (0, 0) in the middle of the video
  // 2) Apply same scaling as video
  // 3) Put (0, 0) in top left corner of video
  s->car_space_transform.reset();
  s->car_space_transform.translate(w / 2, h / 2 + y_offset)
      .scale(zoom, zoom)
      .translate(-intrinsic_matrix.v[2], -intrinsic_matrix.v[5]);
}

void NvgWindow::drawLaneLines(QPainter &painter, const UIScene &scene) {
  // lanelines
  for (int i = 0; i < std::size(scene.lane_line_vertices); ++i) {
    painter.setBrush(QColor::fromRgbF(1.0, 1.0, 1.0, scene.lane_line_probs[i]));
    painter.drawPolygon(scene.lane_line_vertices[i].v, scene.lane_line_vertices[i].cnt);
  }
  // road edges
  for (int i = 0; i < std::size(scene.road_edge_vertices); ++i) {
    painter.setBrush(QColor::fromRgbF(1.0, 0, 0, std::clamp<float>(1.0 - scene.road_edge_stds[i], 0.0, 1.0)));
    painter.drawPolygon(scene.road_edge_vertices[i].v, scene.road_edge_vertices[i].cnt);
  }
  
  QColor beginColour;
  QColor endColour;
  bool steeringPressed = scene.car_state.getSteeringPressed();
  if(steeringPressed)
  {
    float steeringTorque = std::abs((float)scene.car_state.getSteeringTorque())-1200;
    beginColour = QColor(255, (int)(255 - std::clamp<float>((steeringTorque/2000),0.0,1.0)*255), 0);
    endColour = QColor(255, (int)(255 - std::clamp<float>((steeringTorque/2000),0.0,1.0)*255), 0, 0);
  }
  else
  {
    if(scene.paused)
    {
      beginColour = QColor(255, 255, 255);
      endColour = QColor(255, 255, 255, 0);
    }
    else
    {
      if(scene.lkasEnabled && scene.enabled)
      {
        beginColour = QColor(0, 255, 0);
        endColour = QColor(0, 255, 0, 0);
      }
      else
      {
        beginColour = QColor(255, 0, 0);
        endColour = QColor(255, 0, 0, 0);
      }
    }
  }

  // paint path
  QLinearGradient bg(0, height(), 0, height() / 4);
  bg.setColorAt(0, beginColour);
  bg.setColorAt(1, endColour);
  painter.setBrush(bg);
  painter.drawPolygon(scene.track_vertices.v, scene.track_vertices.cnt);
}

void NvgWindow::drawLead(QPainter &painter, const cereal::ModelDataV2::LeadDataV3::Reader &lead_data, const QPointF &vd) {
  const float speedBuff = 10.;
  const float leadBuff = 40.;
  const float d_rel = lead_data.getX()[0];
  const float v_rel = lead_data.getV()[0];

  float fillAlpha = 0;
  if (d_rel < leadBuff) {
    fillAlpha = 255 * (1.0 - (d_rel / leadBuff));
    if (v_rel < 0) {
      fillAlpha += 255 * (-1 * (v_rel / speedBuff));
    }
    fillAlpha = (int)(fmin(fillAlpha, 255));
  }

  float sz = std::clamp((25 * 30) / (d_rel / 3 + 30), 15.0f, 30.0f) * 2.35;
  float x = std::clamp((float)vd.x(), 0.f, width() - sz / 2);
  float y = std::fmin(height() - sz * .6, (float)vd.y());

  float g_xo = sz / 5;
  float g_yo = sz / 10;

  QPointF glow[] = {{x + (sz * 1.35) + g_xo, y + sz + g_yo}, {x, y - g_xo}, {x - (sz * 1.35) - g_xo, y + sz + g_yo}};
  painter.setBrush(QColor(218, 202, 37, 255));
  painter.drawPolygon(glow, std::size(glow));

  // chevron
  QPointF chevron[] = {{x + (sz * 1.25), y + sz}, {x, y}, {x - (sz * 1.25), y + sz}};
  painter.setBrush(redColor(fillAlpha));
  painter.drawPolygon(chevron, std::size(chevron));
}

void NvgWindow::paintGL() {
  CameraViewWidget::paintGL();

  UIState *s = &QUIState::ui_state;
  if (s->scene.world_objects_visible) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::NoPen);

    drawLaneLines(painter, s->scene);

    if (s->scene.longitudinal_control) {
      auto leads = (*s->sm)["modelV2"].getModelV2().getLeadsV3();
      if (leads[0].getProb() > .5) {
        drawLead(painter, leads[0], s->scene.lead_vertices[0]);
      }
      if (leads[1].getProb() > .5 && (std::abs(leads[1].getX()[0] - leads[0].getX()[0]) > 3.0)) {
        drawLead(painter, leads[1], s->scene.lead_vertices[1]);
      }
    }
  }

  double cur_draw_t = millis_since_boot();
  double dt = cur_draw_t - prev_draw_t;
  if (dt > 66) {
    // warn on sub 15fps
    LOGW("slow frame time: %.2f", dt);
  }
  prev_draw_t = cur_draw_t;
}

void NvgWindow::showEvent(QShowEvent *event) {
  CameraViewWidget::showEvent(event);

  ui_update_params(&QUIState::ui_state);
  prev_draw_t = millis_since_boot();
}
