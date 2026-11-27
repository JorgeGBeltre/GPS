#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <EEPROM.h>
#include <cstddef>
#include <cstdint>

#define ENABLE_DEBUG

#ifdef ENABLE_DEBUG
#define DEBUG_ESP_PORT Serial
#define NODEBUG_WEBSOCKETS
#define NDEBUG
#define LOG_DEBUG(msg)                                                         \
  do {                                                                         \
    Serial.print("[DBG] ");                                                    \
    Serial.println(msg);                                                       \
  } while (0)
#define LOG_INFO(msg)                                                          \
  do {                                                                         \
    Serial.print("[INFO] ");                                                   \
    Serial.println(msg);                                                       \
  } while (0)
#define LOG_WARN(msg)                                                          \
  do {                                                                         \
    Serial.print("[WARN] ");                                                   \
    Serial.println(msg);                                                       \
  } while (0)
#define LOG_ERROR(msg)                                                         \
  do {                                                                         \
    Serial.print("[ERR] ");                                                    \
    Serial.println(msg);                                                       \
  } while (0)
#else
#define LOG_DEBUG(msg)
#define LOG_INFO(msg)
#define LOG_WARN(msg)
#define LOG_ERROR(msg)
#endif

constexpr unsigned long WIFI_CONNECT_TIMEOUT = 3000;

constexpr const char *ntpServer1 = "pool.ntp.org";
constexpr const char *ntpServer2 = "time.nist.gov";
constexpr long gmtOffset_sec = -4L * 3600L;
constexpr int daylightOffset_sec = 0;

constexpr const char *MQTT_SERVER = "example.com";
constexpr int MQTT_PORT = 8084;

constexpr const char *API_KEY = "";
constexpr unsigned long MQTT_RECONNECT_INTERVAL = 10000UL;
constexpr size_t MQTT_BUFFER_SIZE = 2048;
constexpr unsigned long MQTT_KEEP_ALIVE = 120UL;

static const char MQTT_TOPIC_CONFIG[] PROGMEM = "config";

// ISRG Root X1 (Let's Encrypt) trust anchor for BearSSL MQTTS validation
static const char root_ca_pem[] PROGMEM =
    "-----BEGIN CERTIFICATE-----\n"
    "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\n"
    "-----END CERTIFICATE-----\n";

constexpr uint8_t BUTTON_PIN = 0;  // GPIO0 (D3)
constexpr uint8_t wifiLed = 2;     // GPIO2 (D4) - Built-in LED
constexpr uint8_t BUZZER_PIN = 15; // GPIO15 (D8)
constexpr uint8_t GSM_RX_PIN = 13; // GPIO13 (D7)
constexpr uint8_t GSM_TX_PIN = 12; // GPIO12 (D6)
constexpr uint8_t GPS_RX_PIN = 14; // GPIO14 (D5)
constexpr uint8_t GPS_TX_PIN = 16; // GPIO16 (D0)
constexpr uint8_t SDA_PIN = 4;     // GPIO4  (D2)
constexpr uint8_t SCL_PIN = 5;     // GPIO5  (D1)

constexpr int SMS_MAX_AUTH_ATTEMPTS = 3;
constexpr unsigned long SMS_LOCKOUT_TIME = 300000UL;

constexpr int MAX_PHONE_LENGTH = 21;

struct AccidentConfig {
  int sensitivity = 2000;
  int rollover_angle = 60;
  unsigned long alert_delay = 30000UL;
  char emergency_phone[MAX_PHONE_LENGTH] = "";
  bool sms_enabled = false;
  char wifi_ssid[33] = "";
  char wifi_pass[65] = "";
  char apn[48] = "";
  char apn_user[33] = "";
  char apn_pass[33] = "";
  char mqtt_server[65] = "example.com";
  int mqtt_port = 8084;
  char mqtt_user[65] = "";
  char mqtt_pass[65] = "";
  char device_key[37] = "";
  char bind_token[65] = "";
  bool sled_online = true;
  bool account_bound = false;
};

inline void sanitizeAccidentConfigBounds(AccidentConfig &cfg) {
  if (cfg.sensitivity < 500) {
    cfg.sensitivity = 500;
  } else if (cfg.sensitivity > 16000) {
    cfg.sensitivity = 16000;
  }
  if (cfg.rollover_angle < 25) {
    cfg.rollover_angle = 25;
  } else if (cfg.rollover_angle > 85) {
    cfg.rollover_angle = 85;
  }
  if (cfg.alert_delay > 300000UL) {
    cfg.alert_delay = 300000UL;
  }
  if (cfg.mqtt_port < 1 || cfg.mqtt_port > 65535) {
    cfg.mqtt_port = MQTT_PORT;
  }
}

constexpr unsigned long ACCIDENT_COOLDOWN = 60000UL;

constexpr unsigned long STATUS_PUBLISH_INTERVAL = 3600000UL;
constexpr unsigned long GPS_PUBLISH_INTERVAL = 30000UL;
constexpr unsigned long TIME_SYNC_INTERVAL = 3600000UL;
constexpr unsigned long ACCIDENT_CHECK_INTERVAL = 2000UL;
constexpr int FAST_BLINK_INTERVAL = 100;
constexpr int SLOW_BLINK_INTERVAL = 400;
constexpr uint16_t BUTTON_DEBOUNCE_MS = 50;
constexpr uint16_t BUTTON_LONG_PRESS_MS = 5000;
constexpr uint8_t BUTTON_LONG_PRESS_TIME = 5;

constexpr const char *FIRMWARE_VERSION = "v0.0.6";

constexpr unsigned long OTA_TIMEOUT = 420000UL;

constexpr int EEPROM_SIZE = 512;
constexpr int CONFIG_EEPROM_ADDR = 0;

constexpr size_t SMS_BUFFER_MAX = 512;
constexpr unsigned long SMS_TIMEOUT_MS = 10000UL;
constexpr size_t SERIAL_CMD_MAX_LEN = 128;

constexpr int ACC_FILTER_SIZE = 5;

#endif // CONFIG_H
