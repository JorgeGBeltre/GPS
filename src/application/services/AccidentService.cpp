#include "application/services/AccidentService.h"

#include <ArduinoJson.h>

#include "config.h"
#include "infrastructure/system/EspSysUtils.h"

AccidentService::AccidentService(IAccidentDetector &detector, IGpsProvider &gps,
                                 IGsmAlertSender &gsm, IMqttTransport &mqtt,
                                 IClock &clock, IConfigRepository &config,
                                 const DeviceInfo &device)
    : m_detector(detector), m_gps(gps), m_gsm(gsm), m_mqtt(mqtt),
      m_clock(clock), m_config(config), m_device(device) {}

void AccidentService::publishLocationNow() {
  GpsLocation location;
  m_gps.readData(location);
  m_gsm.enrichWithLbs(location);
  const String ts = m_clock.getISOTimestamp();

  StaticJsonDocument<576> doc;
  doc["type"] = "gps_telemetry";
  doc["id"] = m_device.chipId;
  doc["pos_src"] = location.isValid
                       ? (location.isLbsFallback ? "LBS" : "GPS")
                       : (location.lbsValid ? "LBS_CELL_ID" : "NONE");
  doc["lbs_fallback"] = location.isLbsFallback;
  doc["drift_filtered"] = location.driftFiltered;
  doc["tow"] = location.towDetected;
  doc["jamming"] = m_gsm.isJammingDetected();
  if (location.isValid) {
    doc["lat"] = location.latitude;
    doc["lon"] = location.longitude;
    doc["alt"] = location.altitude;
    doc["speed_kmh"] = location.speed;
    doc["course"] = location.course;
    doc["hdop"] = location.hdop;
    doc["sats"] = location.satellites;
  }
  if (location.lbsValid) {
    doc["mcc"] = location.mcc;
    doc["mnc"] = location.mnc;
    doc["lac"] = location.lac;
    doc["cell_id"] = location.cellId;
    if (location.lbsAccuracyM > 0) {
      doc["lbs_acc_m"] = location.lbsAccuracyM;
    }
  }
  doc["timestamp"] = ts;

  char topicBuf[48];
  snprintf(topicBuf, sizeof(topicBuf), "telemetry/%s/gps",
           m_device.chipId.c_str());
  char payloadBuf[576];
  serializeJson(doc, payloadBuf);
  m_mqtt.publish(topicBuf, payloadBuf);
}

void AccidentService::dispatchAccidentTelemetry(const AccidentEvent &event,
                                                const GpsLocation &location,
                                                const String &ts) {
  StaticJsonDocument<640> doc;
  doc["type"] = "accident";
  doc["impact"] = event.impact_detected;
  doc["rollover"] = event.rollover_detected;
  doc["peak_g"] = event.peak_g;
  doc["harsh_braking"] = event.harsh_braking;
  doc["harsh_accel"] = event.harsh_acceleration;
  doc["harsh_cornering"] = event.harsh_cornering;
  doc["tow"] = event.tow_detected;
  doc["jamming"] = m_gsm.isJammingDetected();
  doc["virtual_ignition"] = event.virtual_ignition;
  doc["pos_src"] = location.isValid
                       ? (location.isLbsFallback ? "LBS" : "GPS")
                       : (location.lbsValid ? "LBS_CELL_ID" : "NONE");
  doc["lbs_fallback"] = location.isLbsFallback;
  if (location.isValid) {
    doc["lat"] = location.latitude;
    doc["lon"] = location.longitude;
    doc["speed_kmh"] = location.speed;
    doc["hdop"] = location.hdop;
  }
  if (location.lbsValid) {
    doc["mcc"] = location.mcc;
    doc["mnc"] = location.mnc;
    doc["lac"] = location.lac;
    doc["cell_id"] = location.cellId;
    if (location.lbsAccuracyM > 0) {
      doc["lbs_acc_m"] = location.lbsAccuracyM;
    }
  }
  doc["boot_count"] = EspSysUtils::bootCount();
  doc["unexpected_reboots"] = EspSysUtils::unexpectedReboots();
  doc["wdt_offences"] = EspSysUtils::wdtOffences();
  doc["modem_recoveries"] = m_gsm.modemRecoveries();
  doc["id"] = m_device.chipId;
  doc["timestamp"] = ts;

  char topicBuf[56];
  snprintf(topicBuf, sizeof(topicBuf), "telemetry/%s/accidents",
           m_device.chipId.c_str());
  char buffer[640];
  serializeJson(doc, buffer);
  m_mqtt.publish(topicBuf, buffer);
}

void AccidentService::scheduleOrSendSmsAlert(const AccidentEvent &event,
                                             const GpsLocation &location,
                                             const String &ts) {
  const unsigned long delayMs = m_config.config().alert_delay;
  if (delayMs == 0) {
    m_gsm.sendAlert(event, location, ts, m_device.chipId);
    return;
  }
  pendingSmsAlert_ = true;
  pendingAlertStartMs_ = millis();
  lastBuzzerToggleMs_ = pendingAlertStartMs_;
  buzzerState_ = true;
  digitalWrite(BUZZER_PIN, HIGH);
  pendingEvent_ = event;
  pendingLocation_ = location;
  pendingTimestamp_ = ts;
  LOG_WARN("Cuenta regresiva pre-SMS iniciada (pulsacion corta cancela)");
}

void AccidentService::cancelPendingAlert() {
  if (!pendingSmsAlert_)
    return;
  pendingSmsAlert_ = false;
  buzzerState_ = false;
  digitalWrite(BUZZER_PIN, LOW);
  LOG_INFO("Alerta SMS cancelada localmente por el conductor");
}

void AccidentService::tickPendingSmsAlert() {
  if (!pendingSmsAlert_)
    return;
  const unsigned long now = millis();
  if (now - lastBuzzerToggleMs_ >= 250UL) {
    lastBuzzerToggleMs_ = now;
    buzzerState_ = !buzzerState_;
    digitalWrite(BUZZER_PIN, buzzerState_ ? HIGH : LOW);
  }
  if (now - pendingAlertStartMs_ >= m_config.config().alert_delay) {
    pendingSmsAlert_ = false;
    buzzerState_ = false;
    digitalWrite(BUZZER_PIN, LOW);
    m_gsm.sendAlert(pendingEvent_, pendingLocation_, pendingTimestamp_,
                    m_device.chipId);
  }
}

void AccidentService::process() {
  tickPendingSmsAlert();

  const unsigned long now = millis();
  GpsLocation currentLoc;
  m_gps.readData(currentLoc);

  // Detect fresh GTTOW transition even when vehicle is not crashing
  const bool freshTow = currentLoc.towDetected && !prevTowLatched_;
  prevTowLatched_ = currentLoc.towDetected;

  if (lastGpsPublishMs_ == 0 || (now - lastGpsPublishMs_ >= GPS_PUBLISH_INTERVAL)) {
    lastGpsPublishMs_ = now;
    publishLocationNow();
  }

  AccidentEvent event;
  const bool imuTriggered = m_detector.check(event, m_gps.currentSpeedKmph());
  if (!imuTriggered && !freshTow) {
    return;
  }

  const String ts = m_clock.getISOTimestamp();
  m_gsm.enrichWithLbs(currentLoc);
  event.tow_detected = currentLoc.towDetected || freshTow;

  dispatchAccidentTelemetry(event, currentLoc, ts);

  if (event.impact_detected || event.rollover_detected || freshTow) {
    scheduleOrSendSmsAlert(event, currentLoc, ts);
  }
}
