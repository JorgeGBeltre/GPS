// Presentation / Composition Root — GPS Accident Detection System (ESP8266)
//
// Construye las implementaciones de Infraestructura, las inyecta en los
// servicios de Aplicación a través de las interfaces de Dominio y ejecuta
// setup()/loop().

#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESP8266WiFi.h>
#include <user_interface.h>

#include "config.h"
#include "domain/entities/DeviceInfo.h"

#include "application/services/AccidentService.h"
#include "infrastructure/button/GpioButton.h"
#include "infrastructure/gps/TinyGpsPlusProvider.h"
#include "infrastructure/gsm/Sim800lAlertSender.h"
#include "infrastructure/indicator/GpioIndicator.h"
#include "infrastructure/mqtt/PubSubClientTransport.h"
#include "infrastructure/persistence/LittleFsConfigRepository.h"
#include "infrastructure/provisioning/QuickPairingPortal.h"
#include "infrastructure/sensors/Mpu6050Detector.h"
#include "infrastructure/system/EspClock.h"
#include "infrastructure/system/EspSysUtils.h"

// ── Infrastructure (concrete implementations) ────────────────────
LittleFsConfigRepository configRepo;
TinyGpsPlusProvider gpsProvider(GPS_RX_PIN, GPS_TX_PIN);
Sim800lAlertSender gsmSender(GSM_RX_PIN, GSM_TX_PIN, configRepo);
PubSubClientTransport mqttTransport(configRepo);
Mpu6050Detector accidentDetector(configRepo);
EspClock espClock;
gps::infra::GpioIndicator statusLed(wifiLed, true);
gps::infra::GpioButton pairingButton(BUTTON_PIN, BUTTON_DEBOUNCE_MS,
                                     BUTTON_LONG_PRESS_MS);

// ── Shared state ─────────────────────────────────────────────────
DeviceInfo device;

// ── Application services (depend only on Domain interfaces) ───────
AccidentService accidentService(accidentDetector, gpsProvider, gsmSender,
                                mqttTransport, espClock, configRepo, device);

// ── Presentation callbacks ───────────────────────────────────────
void onSmsReceived(const String &numero, const String &comando) {
  Serial.println(">>> Procesando SMS desde: " + numero);
  if (comando == "STATUS") {
    GpsLocation loc;
    gpsProvider.readData(loc);
    gsmSender.enrichWithLbs(loc);
    String reply = "GPS STATUS OK.";
    if (loc.isValid) {
      reply += String(loc.isLbsFallback ? " LBS:" : " GPS:") +
               String(loc.latitude, 6) + "," + String(loc.longitude, 6);
    }
    if (loc.lbsValid && loc.cellId > 0) {
      reply += " CELL:" + String(loc.mcc) + "-" + String(loc.mnc) + "-" +
               String(loc.lac) + "-" + String(loc.cellId);
    }
    gsmSender.sendResponse(numero, reply);
  }
}

void onMqttEvent(const String &message) {
  String cmd = message;
  cmd.trim();
  if (cmd.equalsIgnoreCase("reset")) {
    EspSysUtils::markGracefulReboot();
    ESP.restart();
  } else if (cmd.equalsIgnoreCase("location")) {
    accidentService.publishLocationNow();
  } else if (cmd.equalsIgnoreCase("get_config")) {
    const auto &cfg = configRepo.config();
    StaticJsonDocument<256> out;
    out["sensitivity"] = cfg.sensitivity;
    out["rollover_angle"] = cfg.rollover_angle;
    out["alert_delay"] = cfg.alert_delay;
    out["sms_enabled"] = cfg.sms_enabled;
    out["sled_online"] = cfg.sled_online;
    char topicBuf[48];
    snprintf(topicBuf, sizeof(topicBuf), "config/%s/state",
             device.chipId.c_str());
    char payloadBuf[256];
    serializeJson(out, payloadBuf);
    mqttTransport.publish(topicBuf, payloadBuf);
  }
}

void onMqttConfig(const String &message) {
  StaticJsonDocument<512> doc;
  if (deserializeJson(doc, message)) {
    return;
  }
  auto &cfg = configRepo.config();
  if (doc.containsKey("sensitivity"))
    cfg.sensitivity = doc["sensitivity"].as<int>();
  if (doc.containsKey("rollover_angle"))
    cfg.rollover_angle = doc["rollover_angle"].as<int>();
  if (doc.containsKey("alert_delay"))
    cfg.alert_delay = doc["alert_delay"].as<unsigned long>();
  if (doc.containsKey("sms_enabled"))
    cfg.sms_enabled = doc["sms_enabled"].as<bool>();
  if (doc.containsKey("sled_online")) {
    cfg.sled_online = doc["sled_online"].as<bool>();
    statusLed.setSledOnline(cfg.sled_online);
  }
  if (doc.containsKey("emergency_phone")) {
    strncpy(cfg.emergency_phone, doc["emergency_phone"] | "",
            MAX_PHONE_LENGTH - 1);
    cfg.emergency_phone[MAX_PHONE_LENGTH - 1] = '\0';
  }
  if (doc.containsKey("apn")) {
    strncpy(cfg.apn, doc["apn"] | "", sizeof(cfg.apn) - 1);
    cfg.apn[sizeof(cfg.apn) - 1] = '\0';
  }
  sanitizeAccidentConfigBounds(cfg);
  configRepo.save();
}

static void updateConnectivityIndicator() {
  if (WiFi.status() != WL_CONNECTED) {
    statusLed.show(gps::infra::IndicatorStatus::Disconnected);
  } else if (!mqttTransport.isConnected()) {
    statusLed.show(gps::infra::IndicatorStatus::Connecting);
  } else {
    statusLed.show(gps::infra::IndicatorStatus::Operational);
  }
}

static void executeFactoryUnlinkToQuickPairing() {
  Serial.println("[UNLINK] Dispositivo desvinculado de la cuenta -> Borrando credenciales y entrando en Quick Pairing...");
  configRepo.factoryReset();
  WiFi.disconnect(true);
  ESP.eraseConfig();
  delay(200);
  EspSysUtils::markGracefulReboot();
  ESP.restart();
}

void setup() {
  Serial.begin(115200);
  EspSysUtils::initBootAndWatchdog();
  Serial.println("\n\n*** INICIO SISTEMA VESIS (CLEAN ARCHITECTURE) ***");
  Serial.printf("[BOOT] boot=%lu, unexpected=%u, wdt_offences=%u, reason=%s\n",
                static_cast<unsigned long>(EspSysUtils::bootCount()),
                static_cast<unsigned>(EspSysUtils::unexpectedReboots()),
                static_cast<unsigned>(EspSysUtils::wdtOffences()),
                EspSysUtils::resetReason());

  char chipHex[16];
  snprintf(chipHex, sizeof(chipHex), "%08X", ESP.getChipId());
  device.chipId = String(chipHex);

  // Activar radio STA antes de configRepo.begin() para garantizar entropía RF hardware en os_get_random()
  WiFi.mode(WIFI_STA);
  delay(20);

  configRepo.begin();
  pairingButton.init();
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  const auto &cfg = configRepo.config();
  statusLed.setSledOnline(cfg.sled_online);

  if (strlen(cfg.wifi_ssid) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
  } else {
    Serial.println("[BOOT] Sin credenciales WiFi en LittleFS -> Sondeando APN automatico y lanzando Quick Pairing...");
    gsmSender.probeAutoApn();
    gps::infra::QuickPairingPortal::setCellularState(
        gsmSender.isSimPresent(), gsmSender.isApnAutoDetected(),
        gsmSender.resolvedApn());
    gps::infra::QuickPairingPortal::runPairingWorkflow(
        device.chipId, configRepo, statusLed, pairingButton, true);
  }

  accidentDetector.begin();
  gpsProvider.begin();

  uint32_t smsPinRaw = 0;
  os_get_random(reinterpret_cast<uint8_t *>(&smsPinRaw), sizeof(smsPinRaw));
  char authPinBuf[8];
  snprintf(authPinBuf, sizeof(authPinBuf), "%06lu",
           static_cast<unsigned long>(smsPinRaw % 1000000UL));
  String authCode = String(authPinBuf);
  gsmSender.begin(authCode);
  gsmSender.setCommandCallback(onSmsReceived);

  mqttTransport.begin(device.chipId);
  mqttTransport.setEventCallback(onMqttEvent);
  mqttTransport.setConfigCallback(onMqttConfig);
  mqttTransport.setUnlinkCallback(executeFactoryUnlinkToQuickPairing);

  espClock.configureNtp();
  updateConnectivityIndicator();

  Serial.println("*** SETUP COMPLETADO ***\n");
}

void loop() {
  auto btnEv = pairingButton.update();
  if (btnEv == gps::infra::ButtonEvent::ShortPress &&
      accidentService.hasPendingAlert()) {
    accidentService.cancelPendingAlert();
  } else if (btnEv == gps::infra::ButtonEvent::LongPress) {
    Serial.println(
        "[BTN] Pulsacion larga (5.0s) detectada -> Iniciando Quick Pairing...");
    gps::infra::QuickPairingPortal::setCellularState(
        gsmSender.isSimPresent(), gsmSender.isApnAutoDetected(),
        gsmSender.resolvedApn());
    gps::infra::QuickPairingPortal::runPairingWorkflow(
        device.chipId, configRepo, statusLed, pairingButton, false);
  }

  updateConnectivityIndicator();
  statusLed.update();

  gpsProvider.update();
  gsmSender.update();
  mqttTransport.update();

  accidentService.process();

  EspSysUtils::heartbeat();
}
