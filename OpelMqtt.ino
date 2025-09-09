// #define DUMP_AT_COMMANDS
//#define ENABLE_SERIAL_MON

#include <esp_task_wdt.h>
#define WDT_TIMEOUT_SECONDS 600

#include <secrets.h>

#include <SoftwareSerial.h>
#include <TinyGPS.h>
#include <HardwareSerial.h>
#include <SPI.h>
#include <mcp2515.h>

#define DEVICE_NAME     "OpelMQTT"
#define DEVICE_VERSION  "1.0b"
#define DEVICE_PLATFORM "esp32dev"
#define DEVICE_MF       "UR5WKM"

const char apn[]      = GPRS_APN;
const char gprsUser[] = GPRS_USERNAME;
const char gprsPass[] = GPRS_PASSWORDS;

const char* broker         = MQTT_BROKER_HOSTNAME;
const int   brokerPort     = MQTT_BROKER_PORT;
const char* brokerUser     = MQTT_BROKER_USERNAME;
const char* brokerPassword = MQTT_BROKER_PASSWORD;

#ifdef ENABLE_SERIAL_MON
#define SerialMon Serial
#endif

EspSoftwareSerial::UART SerialGPS;

TinyGPS gps;

struct can_frame canMsg;
MCP2515 mcp2515(5);

#define ARDUINOJSON_STRING_LENGTH_SIZE 4
#include <ArduinoJson.h>

#define TINY_GSM_MODEM_SIM800

#include <TinyGsmClient.h>
#include <PubSubClient.h>

#ifdef ENABLE_SERIAL_MON
#define TINY_GSM_DEBUG SerialMon
#endif
#define TINY_GSM_YIELD() { delay(2); }
HardwareSerial SerialAT(2);

#if defined(DUMP_AT_COMMANDS) && defined(ENABLE_SERIAL_MON) 
#include <StreamDebugger.h>
StreamDebugger debugger(SerialAT, SerialMon);
TinyGsm        modem(debugger);
#else
TinyGsm        modem(SerialAT);
#endif
TinyGsmClient client(modem);
PubSubClient  mqtt(client);

uint32_t t = 0;
uint32_t lastMsgDiscovery = 0;
uint32_t lastMsgNetworkState = 0;
uint32_t lastMsgData = 0;
uint32_t lastCanMsg = 0;
uint32_t lastEngineMsg = 0;

bool engineCoolantTemperatureUpdated = false;
float engineCoolantTemperature = 0.0;
bool engineCoolantTemperatureMaxUpdated = false;
float engineCoolantTemperatureMax = 0.0;

bool engineRpmUpdated = false;
float engineRpm = 0.0;
bool engineRpmMaxUpdated = false;
float engineRpmMax = 0.0;

bool vehicleSpeedUpdated = false;
float vehicleSpeed = 0.0;
bool vehicleSpeedMaxUpdated = false;
float vehicleSpeedMax = 0.0;

bool ambientAirTemperatureUpdated = false;
float ambientAirTemperature = 0.0;

bool fuelTankLevelInputUpdated = false;
float fuelTankLevelInput = 0.0;

bool voltageUpdated = false;
float voltage = 0.0;

bool engineOn = false;
bool canBusOn = false;

String modemInfo = "";
String operatorName = "";
String localIp = "";
String imei = "";

bool gpsUpdated = false;
float gpsLat = 0.0;
float gpsLon = 0.0;
float gpsAccuracy = 0.0;
int gpsSats = 0;

TaskHandle_t canTaskHandle = NULL;
TaskHandle_t gpsTaskHandle = NULL;
TaskHandle_t mqttTaskHandle = NULL;

void serialDebug(String msg, bool pushToMqtt = false) {
  #ifdef ENABLE_SERIAL_MON
  SerialMon.println(msg);
  #endif

  if (pushToMqtt && mqtt.connected()) {
    String stateTopic = String(DEVICE_NAME) + "/debug";
    mqtt.publish(stateTopic.c_str(), msg.c_str());
    delay(100);
  }
}

void sendSensorDiscoveryMsg(String sensorName, int expireAfterSeconds = 10, String dev_cla = "", String unit_of_meas = "", String stat_cla = "") {
  String discoveryTopic = "homeassistant/sensor/" + String(DEVICE_NAME) + "/" + sensorName + "/config";
  String stateTopic = String(DEVICE_NAME) + "/sensor/" + sensorName + "/state";
  String statusTopic = String(DEVICE_NAME) + "/status";

  DynamicJsonDocument doc(1024);
  char buffer[1024];

  doc["name"] = sensorName;
  doc["stat_t"] = stateTopic;
  doc["avty_t"] = statusTopic;
  doc["expire_after"] = expireAfterSeconds;
  doc["uniq_id"] = String(DEVICE_NAME) + "_" + sensorName;
  if (!unit_of_meas.isEmpty()) {
    doc["unit_of_meas"] = unit_of_meas;
  }
  if (!dev_cla.isEmpty()) {
    doc["dev_cla"] = dev_cla;
  }
  if (!stat_cla.isEmpty()) {
    doc["stat_cla"] = stat_cla;
  }

  doc["dev"]["ids"] = String(DEVICE_NAME) + imei.substring(0, 6);
  doc["dev"]["name"] = String(DEVICE_NAME);
  doc["dev"]["sw"] = DEVICE_VERSION;
  doc["dev"]["mdl"] = DEVICE_PLATFORM;
  doc["dev"]["mf"] = DEVICE_MF;

  size_t n = serializeJson(doc, buffer);

  mqtt.publish(discoveryTopic.c_str(), buffer, n);
  delay(10);
}

void sendDeviceTrackerDiscoveryMsg(String deviceTrackerName, int expireAfterSeconds = 10) {
  String discoveryTopic = "homeassistant/device_tracker/" + String(DEVICE_NAME) + "/" + deviceTrackerName + "/config";
  String attributesTopic = String(DEVICE_NAME) + "/device_tracker/" + deviceTrackerName + "/attributes";
  String statusTopic = String(DEVICE_NAME) + "/status";

  DynamicJsonDocument doc(1024);
  char buffer[1024];

  doc["name"] = deviceTrackerName;
  doc["json_attributes_topic"] = attributesTopic;
  doc["avty_t"] = statusTopic;
  doc["expire_after"] = expireAfterSeconds;
  doc["uniq_id"] = String(DEVICE_NAME) + "_" + deviceTrackerName;

  doc["dev"]["ids"] = String(DEVICE_NAME) + imei.substring(0, 6);
  doc["dev"]["name"] = String(DEVICE_NAME);
  doc["dev"]["sw"] = DEVICE_VERSION;
  doc["dev"]["mdl"] = DEVICE_PLATFORM;
  doc["dev"]["mf"] = DEVICE_MF;

  size_t n = serializeJson(doc, buffer);

  mqtt.publish(discoveryTopic.c_str(), buffer, n);
  delay(10);
}

void sendSensorMsg(String sensorName, String value) {
  String stateTopic = String(DEVICE_NAME) + "/sensor/" + sensorName + "/state";
  
  mqtt.publish(stateTopic.c_str(), value.c_str());
  delay(10);
}

void sendDeviceTrackerMsg(String deviceTrackerName, float lat, float lon, float accuracy) {
  String stateTopic = String(DEVICE_NAME) + "/device_tracker/" + deviceTrackerName + "/attributes";
  
  DynamicJsonDocument doc(1024);
  char buffer[1024];

  doc["latitude"] = lat;
  doc["longitude"] = lon;
  doc["gps_accuracy"] = accuracy;

  size_t n = serializeJson(doc, buffer);

  mqtt.publish(stateTopic.c_str(), buffer, n);
  delay(10);
}

void printFrame(struct can_frame &canMsg)
{
  #ifdef ENABLE_SERIAL_MON
  SerialMon.print(canMsg.can_id, HEX);
  SerialMon.print("     ");
  
  for (int i = 0; i<canMsg.can_dlc; i++)  {
    SerialMon.print(canMsg.data[i],HEX);
    SerialMon.print(":");
  }

  SerialMon.println();
  #endif
}

void canTask(void *parameter) {
  serialDebug("CAN bus monitoring task started.");

  for (;;) {
    if (mcp2515.readMessage(&canMsg) == MCP2515::ERROR_OK) {
      lastCanMsg = millis();

      // https://github.com/JJToB/Car-CAN-Message-DB/blob/master/Opel/Astra/H/LS-CAN/ALL_TYPES.md
      if (canMsg.can_id == 0x108) {  // Speed/RPM
        lastEngineMsg = millis();
        int engineRpmRaw = (canMsg.data[1] << 8) | canMsg.data[2];
        float engineRpmVal = float(engineRpmRaw) / 4.0;

        engineRpm = averageIfUpdated(engineRpmVal, engineRpm, engineRpmUpdated);
        engineRpmUpdated = true;

        if (engineRpm > engineRpmMax) {
          engineRpmMax = engineRpm;
          engineRpmMaxUpdated = true;
        }

        int vehicleSpeedRaw = (canMsg.data[4] << 8) | canMsg.data[5];
        float vehicleSpeedVal = float(vehicleSpeedRaw) / 128.0;

        vehicleSpeed = averageIfUpdated(vehicleSpeedVal, vehicleSpeed, vehicleSpeedUpdated);
        vehicleSpeedUpdated = true;
        
        if (vehicleSpeed > vehicleSpeedMax) {
          vehicleSpeedMax = vehicleSpeed;
          vehicleSpeedMaxUpdated = true;
        }
      }
      if (canMsg.can_id == 0x130) {  // Fuel Injection
        printFrame(canMsg);
      }
      if (canMsg.can_id == 0x145) {  // Engine
        int engineCoolantTemperatureRaw = canMsg.data[3];
        float engineCoolantTemperatureVal = engineCoolantTemperatureRaw - 40.0;

        engineCoolantTemperature = averageIfUpdated(engineCoolantTemperatureVal, engineCoolantTemperature, engineCoolantTemperatureUpdated);
        engineCoolantTemperatureUpdated = true;

        if (engineCoolantTemperature > engineCoolantTemperatureMax) {
          engineCoolantTemperatureMax = engineCoolantTemperature;
          engineCoolantTemperatureMaxUpdated = true;
        }
      }
      if (canMsg.can_id == 0x190) {  // Mileage
        printFrame(canMsg);
      }
      if (canMsg.can_id == 0x375) {   // Fuel level
        int fuelTankLevelInputRaw = canMsg.data[1];
        float fuelTankLevelInputVal = 94 - (fuelTankLevelInputRaw/2);

        fuelTankLevelInput = averageIfUpdated(fuelTankLevelInputVal, fuelTankLevelInput, fuelTankLevelInputUpdated);
        fuelTankLevelInputUpdated = true;
      }
      if (canMsg.can_id == 0x445) {  // Outdoor Temp
        int ambientAirTemperatureRaw = canMsg.data[1];
        float ambientAirTemperatureVal = (ambientAirTemperatureRaw/2) - 40;

        ambientAirTemperature = averageIfUpdated(ambientAirTemperatureVal, ambientAirTemperature, ambientAirTemperatureUpdated);
        ambientAirTemperatureUpdated = true;
      }
      if (canMsg.can_id == 0x500) {  // Voltage
        int voltageRaw = canMsg.data[1];
        float voltageVal = voltageRaw / 8.0;

        voltage = averageIfUpdated(voltageVal, voltage, voltageUpdated);
        voltageUpdated = true;
      }
    }
    
    // Assume CAN bus and engine state
    t = millis();
    canBusOn = (t - lastCanMsg < 1000L);
    engineOn = (t - lastEngineMsg < 10000L);

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void gpsTask(void *parameter) {
  serialDebug("GPS task started.");

  for (;;) {
    bool newData = false;

    while (SerialGPS.available())
    {
      char c = SerialGPS.read();
      if (gps.encode(c)) {
        newData = true;
      }
    }

    if (newData)
    {
      serialDebug("GPS data received");

      float flat, flon;
      unsigned long age;
      gps.f_get_position(&flat, &flon, &age);
      
      if (flat != TinyGPS::GPS_INVALID_F_ANGLE && flon != TinyGPS::GPS_INVALID_F_ANGLE && gps.hdop() != TinyGPS::GPS_INVALID_HDOP && gps.satellites() != TinyGPS::GPS_INVALID_SATELLITES) {
        gpsLat = flat;
        gpsLon = flon;
        gpsAccuracy = gps.hdop() / 100;
        gpsSats = gps.satellites();
        gpsUpdated = true;
      }
    }

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void mqttTask(void *parameter) {
  serialDebug("MQTT task started.");

  for (;;) {
    if (!modem.isNetworkConnected()) {
      if (!modem.waitForNetwork(180000L, true)) {
        serialDebug("GSM network connection fail");
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        continue;
      }
    }

    if (modem.isNetworkConnected()) {
      operatorName = modem.getOperator();
      // serialDebug("Operator: " + operatorName);
    }

    if (!modem.isGprsConnected()) {
      if (!modem.gprsConnect(apn, gprsUser, gprsPass)) {
        serialDebug("Connecting to " + String(apn) + " fail");
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        continue;
      }
    }

    if (modem.isGprsConnected()) {
      localIp = modem.getLocalIP();
      // serialDebug("IP Address: " + localIp);
    }

    if (!mqtt.connected()) {
      boolean status = mqtt.connect(DEVICE_NAME, brokerUser, brokerPassword);

      if (status == false) {
        serialDebug("Connecting to MQTT server " + String(broker) + " fail");
        continue;
      }
      
      String statusTopic = String(DEVICE_NAME) + "/status";
      mqtt.publish(statusTopic.c_str(), "online");
      vTaskDelay(100 / portTICK_PERIOD_MS);
    }

    t = millis();
    if (t - lastMsgDiscovery > 30000L) { // https://www.home-assistant.io/integrations/sensor#device-class
      serialDebug("Sending discovery packets");

      sendSensorDiscoveryMsg("operator", 120);
      sendSensorDiscoveryMsg("ip_address", 120);
      sendSensorDiscoveryMsg("uptime", 120, "duration", "s", "measurement");

      sendSensorDiscoveryMsg("engineState", 120);
      sendSensorDiscoveryMsg("canBusState", 120);

      sendSensorDiscoveryMsg("engine_coolant_temperature", 120, "temperature", "°C", "measurement");
      sendSensorDiscoveryMsg("engine_coolant_temperature_max", 120, "temperature", "°C", "measurement");

      sendSensorDiscoveryMsg("engine_rpm", 120, "", "rpm", "measurement");
      sendSensorDiscoveryMsg("engine_rpm_max", 120, "", "rpm", "measurement");

      sendSensorDiscoveryMsg("vehicle_speed", 120, "speed", "km/h", "measurement");
      sendSensorDiscoveryMsg("vehicle_speed_max", 120, "speed", "km/h", "measurement");
      
      sendSensorDiscoveryMsg("ambient_air_temperature", 120, "temperature", "°C", "measurement");

      sendSensorDiscoveryMsg("fuel_tank_level_input", 120, "volume_storage", "L", "measurement");

      sendSensorDiscoveryMsg("voltage", 120, "voltage", "V", "measurement");

      sendSensorDiscoveryMsg("satellites", 120);
      sendDeviceTrackerDiscoveryMsg("location", 120);

      serialDebug("Discovery packets sent");
      
      lastMsgDiscovery = millis();
    }

    t = millis();
    if (t - lastMsgNetworkState > 15000L) {
      serialDebug("Sending network, engine and CAN bus state packets");

      sendSensorMsg("operator", operatorName);
      sendSensorMsg("ip_address", localIp);
      sendSensorMsg("uptime", String(millis()/1000));

      if (engineOn) {
        sendSensorMsg("engineState", "on");
      } else {
        sendSensorMsg("engineState", "off");
      }

      if (canBusOn) {
        sendSensorMsg("canBusState", "on");
      } else {
        sendSensorMsg("canBusState", "off");
      }

      serialDebug("Network, engine and CAN bus state packets sent");
      
      lastMsgNetworkState = millis();
    }

    t = millis();
    if (t - lastMsgData > 5000L) {
      if (engineCoolantTemperatureUpdated) {
        sendSensorMsg("engine_coolant_temperature", String(engineCoolantTemperature));
        engineCoolantTemperatureUpdated = false;
      }
      if (engineCoolantTemperatureMaxUpdated) {
        sendSensorMsg("engine_coolant_temperature_max", String(engineCoolantTemperatureMax));
        engineCoolantTemperatureMax = 0.0;
        engineCoolantTemperatureMaxUpdated = false;
      }

      if (engineRpmUpdated) {
        sendSensorMsg("engine_rpm", String(engineRpm));
        engineRpmUpdated = false;
      }
      if (engineRpmMaxUpdated) {
        sendSensorMsg("engine_rpm_max", String(engineRpmMax));
        engineRpmMax = 0.0;
        engineRpmMaxUpdated = false;
      }

      if (vehicleSpeedUpdated) {
        sendSensorMsg("vehicle_speed", String(vehicleSpeed));
        vehicleSpeedUpdated = false;
      }
      if (vehicleSpeedMaxUpdated) {
        sendSensorMsg("vehicle_speed_max", String(vehicleSpeedMax));
        vehicleSpeedMax = 0.0;
        vehicleSpeedMaxUpdated = false;
      }

      if (fuelTankLevelInputUpdated) {
        sendSensorMsg("fuel_tank_level_input", String(fuelTankLevelInput));
        fuelTankLevelInputUpdated = false;
      }
      if (ambientAirTemperatureUpdated) {
        sendSensorMsg("ambient_air_temperature", String(ambientAirTemperature));
        ambientAirTemperatureUpdated = false;
      }

      if (voltageUpdated) {
        sendSensorMsg("voltage", String(voltage));
        voltageUpdated = false;
      }

      if (gpsUpdated) {
        sendSensorMsg("satellites", String(gpsSats));
        sendDeviceTrackerMsg("location", gpsLat, gpsLon, gpsAccuracy);
        gpsUpdated = false;
      }

      lastMsgData = millis();
    }

    // mqtt.loop(); // Checking for messages, not needed here

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

float averageIfUpdated(float newValue, float oldValue, bool updated) {
  if (updated) {
    return (newValue + oldValue) / 2;
  } else {
    return newValue;
  }
}

void setup() {
  #ifdef ENABLE_SERIAL_MON
  SerialMon.begin(115200);
  SerialMon.println("\r\n________\r\nOpelMQTT\r\nBooting...");
  delay(10);
  #endif

  esp_task_wdt_deinit();

  esp_task_wdt_config_t twdt_config = {
      .timeout_ms = WDT_TIMEOUT_SECONDS * 1000,
      .idle_core_mask = (1 << 0),
      .trigger_panic = true
  };

  esp_task_wdt_init(&twdt_config);
  esp_task_wdt_add(NULL);

  pinMode(22, OUTPUT);
  digitalWrite(22, HIGH);
  mcp2515.reset();
  mcp2515.setBitrate(CAN_33KBPS, MCP_8MHZ);
  mcp2515.setListenOnlyMode();

  xTaskCreatePinnedToCore(
    canTask,
    "can",
    10000,
    NULL,
    2,
    &canTaskHandle,
    1
  );

  SerialGPS.begin(9600, SWSERIAL_8N1, 26, 27, false);
  if(SerialGPS) {
    xTaskCreatePinnedToCore(
      gpsTask,
      "gps",
      10000,
      NULL,
      1,
      &gpsTaskHandle,
      1
    );
  }

  SerialAT.begin(9600, SERIAL_8N1, 16, 17);
  delay(10);
  modem.restart();
  delay(10);

  modemInfo = modem.getModemInfo();
  serialDebug("Modem Info: " + modemInfo);

  imei = modem.getIMEI();
  serialDebug("IMEI: " + imei);

  mqtt.setServer(broker, brokerPort);
  mqtt.setBufferSize(1024);

  xTaskCreatePinnedToCore(
    mqttTask,
    "mqtt",
    10000,
    NULL,
    1,
    &mqttTaskHandle,
    0
  );
}

void loop() {
  esp_task_wdt_reset();
  delay(10);
}
