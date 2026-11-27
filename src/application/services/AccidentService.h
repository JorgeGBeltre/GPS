#ifndef APPLICATION_ACCIDENTSERVICE_H
#define APPLICATION_ACCIDENTSERVICE_H

#include "domain/entities/DeviceInfo.h"
#include "domain/interfaces/IAccidentDetector.h"
#include "domain/interfaces/IClock.h"
#include "domain/interfaces/IConfigRepository.h"
#include "domain/interfaces/IGpsProvider.h"
#include "domain/interfaces/IGsmAlertSender.h"
#include "domain/interfaces/IMqttTransport.h"

// Orchestrates accident/tow/harsh-driving telemetry, periodic GPS/LBS reporting,
// and cancelable pre-SMS alert_delay buzzer countdown.
class AccidentService {
public:
  AccidentService(IAccidentDetector &detector, IGpsProvider &gps,
                  IGsmAlertSender &gsm, IMqttTransport &mqtt, IClock &clock,
                  IConfigRepository &config, const DeviceInfo &device);

  // Call once per main-loop iteration.
  void process();
  void publishLocationNow();
  bool hasPendingAlert() const { return pendingSmsAlert_; }
  void cancelPendingAlert();

private:
  void dispatchAccidentTelemetry(const AccidentEvent &event,
                                 const GpsLocation &location, const String &ts);
  void scheduleOrSendSmsAlert(const AccidentEvent &event,
                              const GpsLocation &location, const String &ts);
  void tickPendingSmsAlert();

  IAccidentDetector &m_detector;
  IGpsProvider &m_gps;
  IGsmAlertSender &m_gsm;
  IMqttTransport &m_mqtt;
  IClock &m_clock;
  IConfigRepository &m_config;
  const DeviceInfo &m_device;

  unsigned long lastGpsPublishMs_ = 0;
  bool prevTowLatched_ = false;
  bool pendingSmsAlert_ = false;
  unsigned long pendingAlertStartMs_ = 0;
  unsigned long lastBuzzerToggleMs_ = 0;
  bool buzzerState_ = false;
  AccidentEvent pendingEvent_;
  GpsLocation pendingLocation_;
  String pendingTimestamp_;
};

#endif // APPLICATION_ACCIDENTSERVICE_H
