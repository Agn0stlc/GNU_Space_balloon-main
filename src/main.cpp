#include <Wire.h>  
#include <SPI.h>
#include <SD.h>
#include <LoRa.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// =================================================================
// ===== 시뮬레이션 모드 설정 =====
// 아래 줄의 주석을 해제하면, 실제 센서 대신 가짜 데이터를 생성하여 테스트합니다.
//#define SIMULATION_MODE
// =================================================================

// 센서 라이브러리
#include "SparkFun_I2C_GPS_Arduino_Library.h"
#include "SparkFun_BMI270_Arduino_Library.h"
#include <Adafruit_MLX90393.h>
#include <Adafruit_MCP9600.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>
#include <DFRobot_OzoneSensor.h> 
#include <PMS.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- LoRa 핀 설정 (TTGO LoRa32 v2.1.6 기준, VSPI) ----------
#define LORA_SCK  5
#define LORA_MISO 19
#define LORA_MOSI 27
#define LORA_CS   18
#define LORA_RST  23
#define LORA_DIO0 26
#define LORA_BAND 915E6

// ---------- OLED 핀 설정 (TTGO LoRa32 v2.1.6 기준) ----------
#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels
#define SCREEN_ADDRESS 0x3C ///< See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32

// ---------- SD카드 핀 설정 (TTGO LoRa32 v2.1.6 기준, HSPI) ----------
#define SD_CS   13
#define SD_MOSI 15
#define SD_MISO 2
#define SD_SCK  14

// ---------- 센서 설정 ----------
#define ONE_WIRE_BUS 4
#define COLLECT_NUMBER 20
#define OZONE_IICAddress 0x73
#define MCP9600_I2C_ADDR 0x67
#define BME688_I2C_ADDR 0x77
#define LOGGING_INTERVAL_MS 100      // SD카드 기록 주기 (0.1초)
#define LORA_TX_INTERVAL_MS 1000     // LoRa 송신 주기 (1초)
#define SEALEVELPRESSURE_HPA (1013.25) // 해수면 표준 기압

// ---------- 보온 기기 포트 ----------
#define Kapton_film 0 // 캡톤필름(꼬마전구) 제어 핀

// ---------- PMS3003 핀 설정 (Serial1 포트 사용) ----------
#define PMS3003_RX 25 // PMS3003 RX 핀
#define PMS3003_TX 12 // PMS3003 TX 핀

// ---------- RTOS 핸들 ----------
QueueHandle_t dataQueue;
SemaphoreHandle_t gpsMutex;
SemaphoreHandle_t spiMutex;
SemaphoreHandle_t dataMutex; // 데이터 동기화를 위한 뮤텍스
SemaphoreHandle_t i2cMutex;  // I2C 버스 보호를 위한 뮤텍스

// ---------- 듀얼 SPI 객체 생성 ----------
SPIClass spi_lora(VSPI); // LoRa용 SPI (VSPI)
SPIClass spi_sd(HSPI);   // SD 카드용 SPI (HSPI)

// ---------- 센서 객체 ----------
// I2C 통신을 사용하는 SSD1306 디스플레이 선언
// OLED_RST는 보드 variant에 정의된 값을 사용합니다.
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature ds18b20(&oneWire);
DFRobot_OzoneSensor ozone;
PMS pms(Serial1);   // PMS3003 센서, Serial1 포트 사용
I2CGPS myI2CGPS;
BMI270 bmi270;
Adafruit_MLX90393 mlx90393;
Adafruit_MCP9600 mcp;
Adafruit_BME680 bme;
int gamma_addr = 0x19;
byte gamma_buffer[2] = {0, 0};

// ---------- GPS 데이터용 전역 변수 ----------
volatile double latitude = 0.0, longitude = 0.0;
volatile float gps_altitude = 0.0;
volatile bool hasFix = false;
volatile int totalSatellites = 0;
// 위성 종류별 개수 저장을 위한 전역 변수
volatile int sats_gps = 0;
volatile int sats_glonass = 0;
volatile int sats_beidou = 0;
volatile int sats_galileo = 0;
volatile int sats_sbas = 0;
volatile int sats_qzss = 0;

// GPS 시간/날짜 저장을 위한 전역 변수
volatile uint16_t gps_year = 0;
volatile uint8_t gps_month = 0, gps_day = 0, gps_hour = 0, gps_minute = 0, gps_second = 0;

// ----------------- 추가: 전역(상단에) -----------------
QueueHandle_t sdQueue; // SD 기록용 큐 (샘플러 -> writer)

// ----------------- 프로토타입 추가 -----------------
void sdWriterTask(void *pvParameters);

// 데이터 구조체
struct SensorData {
  double gps_latitude, gps_longitude;
  int gps_total_satellites;
  bool gps_fix;
  // 위성 종류별 개수
  int sats_gps, sats_glonass, sats_beidou, sats_galileo, sats_sbas, sats_qzss;
  // GPS 시간
  uint16_t gps_year;
  uint8_t gps_month, gps_day, gps_hour, gps_minute, gps_second;

  float tempC, bme_temp, bme_humidity, bme_pressure, bme_gas_resistance, altitude, gps_altitude;
  float mcp_thermocouple, mcp_ambient;
  float magX, magY, magZ;
  float bmi_accelX, bmi_accelY, bmi_accelZ, bmi_gyroX, bmi_gyroY, bmi_gyroZ;
  uint16_t pms_1_0, pms_2_5, pms_10;
  float ozoneConcentration, gammaRadiation;
};

// OLED에 표시할 최신 데이터를 저장하기 위한 전역 변수
SensorData latestData;

// ===== RTOS 태스크 함수 프로토타입 =====
void gpsTask(void *pvParameters);
void fastSensorTask(void *pvParameters);    // 빠른 센서 (IMU, 자기장 등)
void slowSensorTask(void *pvParameters);    // 느린 센서 (온도, 가스 등)
void sdLoggingTask(void *pvParameters);     // SD 로깅 (100ms)
void dataProcessingTask(void *pvParameters);
void oledDisplayTask(void *pvParameters);

// ===== GPS 파싱 함수 프로토타입 =====
void processSentence(String sentence);
void parseRMC(String sentence);
double convertToDecimalDegrees(String nmeaCoord);
void parseGSV(String sentence);
void parseGLONASS(String sentence);
void parseBeiDou(String sentence);
int nthIndexOf(String str, char ch, int n);

// ===== 함수 프로토타입 =====
void initializeHardware();
void logDataToSD(const SensorData& data);
void sendDataViaLoRa(const SensorData& data);
void printDataToSerial(const SensorData& data);
void Gamma_Mod_Read_Safe(int cmd); // I2C 뮤텍스로 보호된 감마 읽기 함수

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1, PMS3003_RX, PMS3003_TX);
  Serial.println("\n[RTOS 기반 통합 센서 시스템 초기화]");

  dataQueue = xQueueCreate(5, sizeof(SensorData));
  sdQueue   = xQueueCreate(64, sizeof(SensorData)); // 충분한 버퍼 길이 권장 (예: 64)
  gpsMutex = xSemaphoreCreateMutex();
  spiMutex = xSemaphoreCreateMutex();
  dataMutex = xSemaphoreCreateMutex();
  i2cMutex = xSemaphoreCreateMutex();

  if (dataQueue == NULL || sdQueue == NULL || gpsMutex == NULL || spiMutex == NULL || dataMutex == NULL || i2cMutex == NULL) {
    Serial.println("RTOS 객체 생성 실패!");
    while(1);
  }

  initializeHardware();

  // 기존 태스크들
  xTaskCreatePinnedToCore(gpsTask, "GPSTask", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(fastSensorTask, "FastSensorTask", 4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(slowSensorTask, "SlowSensorTask", 4096, NULL, 2, NULL, 0);

  // SD 샘플러: 100ms 정확도를 최우선으로 하려면 높은 우선순위 권장
  xTaskCreatePinnedToCore(sdLoggingTask, "SDSampler", 3072, NULL, 5, NULL, 1); // 우선순위 5 (높음), core 1

  // SD writer: 실제 SD I/O (SPI 뮤텍스로 보호)
  xTaskCreatePinnedToCore(sdWriterTask, "SDWriter", 4096, NULL, 3, NULL, 1); // 우선순위 3

  // 기존 처리/표시 태스크
  xTaskCreatePinnedToCore(dataProcessingTask, "ProcessingTask", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(oledDisplayTask, "OLEDTask", 2048, NULL, 1, NULL, 1);

  Serial.println("\n[모든 시스템 초기화 및 태스크 생성 완료]");
  Serial.println("========================================");
}

void loop() {
  // FreeRTOS가 실행 중이므로 loop()는 비워둡니다.
  vTaskDelay(pdMS_TO_TICKS(1000)); 
}

// ===== RTOS 태스크 구현 =====
void gpsTask(void *pvParameters) {
  String currentNMEASentence = "";
  char nmeaBuffer[120]; // GSV 문장은 길 수 있으므로 버퍼 증가

  for (;;) {
    #ifdef SIMULATION_MODE
      // 시뮬레이션 모드: 가짜 GPS 데이터 생성
      xSemaphoreTake(gpsMutex, portMAX_DELAY);
      latitude = 35.1796 + (random(-100, 100) / 10000.0); // 부산 근처
      longitude = 129.0756 + (random(-100, 100) / 10000.0);
      gps_altitude = 150.0 + (random(-20, 20) / 2.0); // 가짜 고도 추가
      hasFix = true;
      totalSatellites = 12;
      sats_gps = 8;
      sats_glonass = 4;
      sats_beidou = 2;
      sats_galileo = 3;
      sats_sbas = 1;
      sats_qzss = 1;
      // 가짜 시간 데이터 추가
      gps_year = 2024;
      gps_month = 7;
      gps_day = 26;
      gps_hour = 10;
      gps_second = (millis() / 1000) % 60; // 초가 흐르도록
      xSemaphoreGive(gpsMutex);
      vTaskDelay(pdMS_TO_TICKS(1000)); // 1초에 한번씩 업데이트
    #else
      // 실제 하드웨어 모드 - I2C GPS 읽기 시 뮤텍스 보호
      xSemaphoreTake(i2cMutex, portMAX_DELAY);
      while (myI2CGPS.available()) {
        char incoming = myI2CGPS.read();
        if (incoming == '$') {
          currentNMEASentence = "$";
        } else if (incoming == '\n' || incoming == '\r') {
          if (currentNMEASentence.length() > 0) {
            processSentence(currentNMEASentence);
          }
          currentNMEASentence = "";
        } else {
          currentNMEASentence += incoming;
        }
      }
      xSemaphoreGive(i2cMutex);
      vTaskDelay(pdMS_TO_TICKS(20));
    #endif
  }
}

// ===== GPS 파싱 함수 구현 =====
void processSentence(String sentence) {
  if (sentence.startsWith("$GPRMC") || sentence.startsWith("$GNRMC")) {
    parseRMC(sentence);
  } else if (sentence.startsWith("$GPGSV") || sentence.startsWith("$GNGSV")) {
    parseGSV(sentence);
  } else if (sentence.startsWith("$GLGSV")) {
    parseGLONASS(sentence);
  } else if (sentence.startsWith("$BDGSV")) {
    parseBeiDou(sentence);
  }
}

void parseRMC(String sentence) {
  int commaIndex[12];
  int idx = -1;
  for (int i = 0; i < 12; i++) {
    idx = sentence.indexOf(',', idx + 1);
    if (idx == -1) break;
    commaIndex[i] = idx;
  }

  if (commaIndex[1] == -1 || commaIndex[2] == -1) return;
  String validity = sentence.substring(commaIndex[1] + 1, commaIndex[2]);
  
  xSemaphoreTake(gpsMutex, portMAX_DELAY);
  if (validity != "A") {
    hasFix = false;
    xSemaphoreGive(gpsMutex);
    return;
  }

  if (commaIndex[2] == -1 || commaIndex[3] == -1 || commaIndex[4] == -1 || commaIndex[5] == -1) {
      xSemaphoreGive(gpsMutex);
      return;
  }

  String rawLat = sentence.substring(commaIndex[2] + 1, commaIndex[3]);
  String latDir = sentence.substring(commaIndex[3] + 1, commaIndex[4]);
  String rawLon = sentence.substring(commaIndex[4] + 1, commaIndex[5]);
  String lonDir = sentence.substring(commaIndex[5] + 1, commaIndex[6]);

  latitude = convertToDecimalDegrees(rawLat);
  longitude = convertToDecimalDegrees(rawLon);
  if (latDir == "S") latitude = -latitude;
  if (lonDir == "W") longitude = -longitude;
  hasFix = true;

  // 시간 및 날짜 파싱
  if (commaIndex[0] != -1 && commaIndex[1] != -1) {
      String timeStr = sentence.substring(commaIndex[0] + 1, commaIndex[1]);
      if (timeStr.length() >= 6) {
          gps_hour = timeStr.substring(0, 2).toInt();
          gps_minute = timeStr.substring(2, 4).toInt();
          gps_second = timeStr.substring(4, 6).toInt();
      }
  }
  if (commaIndex[8] != -1 && commaIndex[9] != -1) {
      String dateStr = sentence.substring(commaIndex[8] + 1, commaIndex[9]);
      if (dateStr.length() == 6) {
          gps_day = dateStr.substring(0, 2).toInt();
          gps_month = dateStr.substring(2, 4).toInt();
          gps_year = 2000 + dateStr.substring(4, 6).toInt();
      }
  }
  xSemaphoreGive(gpsMutex);
}

double convertToDecimalDegrees(String nmeaCoord) {
  if (nmeaCoord.length() < 6) return 0.0;
  double val = nmeaCoord.toFloat();
  int degrees = int(val / 100);
  double minutes = val - (degrees * 100);
  return degrees + (minutes / 60.0);
}

void parseGSV(String sentence) {
  int temp_gps = 0;
  int temp_sbas = 0;
  int temp_qzss = 0;

  int totalMessages = sentence.substring(nthIndexOf(sentence, ',', 1) + 1, nthIndexOf(sentence, ',', 2)).toInt();
  int messageNumber = sentence.substring(nthIndexOf(sentence, ',', 2) + 1, nthIndexOf(sentence, ',', 3)).toInt();

  if (messageNumber == 1) { // 새 위성 데이터 세트의 시작
      sats_gps = 0;
      sats_sbas = 0;
      sats_qzss = 0;
  }

  for (int i = 4; i < 20; i += 4) {
    int idxStart = nthIndexOf(sentence, ',', i);
    if (idxStart == -1) break;
    int idxEnd = sentence.indexOf(',', idxStart + 1);
    if (idxEnd == -1) idxEnd = sentence.length();
    
    String svIDStr = sentence.substring(idxStart + 1, idxEnd);
    if (svIDStr.length() == 0) continue;
    int svID = svIDStr.toInt();

    if (svID >= 1 && svID <= 32) temp_gps++;
    else if (svID >= 33 && svID <= 64) temp_sbas++;
    else if (svID >= 193 && svID <= 199) temp_qzss++;
  }
  
  xSemaphoreTake(gpsMutex, portMAX_DELAY);
  sats_gps += temp_gps;
  sats_sbas += temp_sbas;
  sats_qzss += temp_qzss;
  totalSatellites = sats_gps + sats_glonass + sats_beidou + sats_galileo + sats_sbas + sats_qzss;
  xSemaphoreGive(gpsMutex);
}

void parseGLONASS(String sentence) {
  int idx1 = nthIndexOf(sentence, ',', 3);
  int idx2 = sentence.indexOf(',', idx1 + 1);
  if (idx1 == -1 || idx2 == -1) return;
  
  xSemaphoreTake(gpsMutex, portMAX_DELAY);
  sats_glonass = sentence.substring(idx1 + 1, idx2).toInt();
  totalSatellites = sats_gps + sats_glonass + sats_beidou + sats_galileo + sats_sbas + sats_qzss;
  xSemaphoreGive(gpsMutex);
}

void parseBeiDou(String sentence) {
  int idx1 = nthIndexOf(sentence, ',', 3);
  int idx2 = sentence.indexOf(',', idx1 + 1);
  if (idx1 == -1 || idx2 == -1) return;

  xSemaphoreTake(gpsMutex, portMAX_DELAY);
  sats_beidou = sentence.substring(idx1 + 1, idx2).toInt();
  totalSatellites = sats_gps + sats_glonass + sats_beidou + sats_galileo + sats_sbas + sats_qzss;
  xSemaphoreGive(gpsMutex);
}

int nthIndexOf(String str, char ch, int n) {
  int pos = -1;
  for (int i = 0; i < n; i++) {
    pos = str.indexOf(ch, pos + 1);
    if (pos == -1) return -1;
  }
  return pos;
}

// ===== 빠른 센서 태스크 (100ms 주기) =====
void fastSensorTask(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  PMS::DATA pmsData;
  
  for (;;) {
    // 정확히 100ms마다 실행
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    
    #ifdef SIMULATION_MODE
      // 시뮬레이션 데이터
      xSemaphoreTake(dataMutex, portMAX_DELAY);
      latestData.bmi_accelX = sin(millis() / 500.0);
      latestData.bmi_accelY = cos(millis() / 500.0);
      latestData.bmi_accelZ = -1.0;
      latestData.bmi_gyroX = 0;
      latestData.bmi_gyroY = 0;
      latestData.bmi_gyroZ = 0;
      latestData.magX = 50.0;
      latestData.magY = -20.0;
      latestData.magZ = -35.0;
      latestData.pms_1_0 = 15;
      latestData.pms_2_5 = 25;
      latestData.pms_10 = 30;
      xSemaphoreGive(dataMutex);
    #else
      // I2C 빠른 센서들 (IMU, 자기장)
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        // BMI270 읽기
        bmi270.getSensorData();
        
        // MLX90393 읽기
        float magX, magY, magZ;
        mlx90393.readData(&magX, &magY, &magZ);
        
        xSemaphoreGive(i2cMutex);
        
        // 데이터 업데이트
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        latestData.bmi_accelX = bmi270.data.accelX;
        latestData.bmi_accelY = bmi270.data.accelY;
        latestData.bmi_accelZ = bmi270.data.accelZ;
        latestData.bmi_gyroX = bmi270.data.gyroX;
        latestData.bmi_gyroY = bmi270.data.gyroY;
        latestData.bmi_gyroZ = bmi270.data.gyroZ;
        latestData.magX = magX;
        latestData.magY = magY;
        latestData.magZ = magZ;
        xSemaphoreGive(dataMutex);
      }
      
      // PMS3003 (Serial1) - 항상 읽기 시도
      if (pms.read(pmsData)) {
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        latestData.pms_1_0 = pmsData.PM_AE_UG_1_0;
        latestData.pms_2_5 = pmsData.PM_AE_UG_2_5;
        latestData.pms_10 = pmsData.PM_AE_UG_10_0;
        xSemaphoreGive(dataMutex);
      }
    #endif
  }
}

// ===== 느린 센서 태스크 (500ms 주기) =====
void slowSensorTask(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  
  for (;;) {
    // 500ms마다 실행 (온도, 가스 센서는 빠른 업데이트 불필요)
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(500));
    
    #ifdef SIMULATION_MODE
      xSemaphoreTake(dataMutex, portMAX_DELAY);
      latestData.tempC = 22.5 + sin(millis() / 5000.0) * 2.0;
      latestData.bme_temp = 25.0 + sin(millis() / 3000.0);
      latestData.bme_humidity = 55.0 + cos(millis() / 4000.0) * 10.0;
      latestData.bme_pressure = 1013.25 + sin(millis() / 2000.0) * 5.0;
      latestData.bme_gas_resistance = 30.0 + cos(millis() / 1500.0) * 5.0;
      latestData.altitude = 44330.0 * (1.0 - pow(latestData.bme_pressure / 1013.25, 0.1903));
      latestData.mcp_thermocouple = 120.0;
      latestData.mcp_ambient = 26.0;
      latestData.ozoneConcentration = 45.0;
      latestData.gammaRadiation = 0.15;
      xSemaphoreGive(dataMutex);
    #else
      // DS18B20 (OneWire) - 뮤텍스 불필요
      ds18b20.requestTemperatures();
      float tempC = ds18b20.getTempCByIndex(0);
      
      // I2C 느린 센서들
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        float bme_temp = 0, bme_humidity = 0, bme_pressure = 0, bme_gas = 0, altitude = 0;
        float mcp_thermo = 0, mcp_ambient = 0;
        float ozone_val = 0; // <-- 이름 변경: 지역 변수명이 전역 객체(ozone)와 겹치지 않게 함
        
        // BME688 읽기
        if (bme.performReading()) {
          bme_temp = bme.temperature;
          bme_humidity = bme.humidity;
          bme_pressure = bme.pressure / 100.0;
          bme_gas = bme.gas_resistance / 1000.0;
          altitude = bme.readAltitude(SEALEVELPRESSURE_HPA);
        }
        
        // MCP9600 읽기
        mcp_thermo = mcp.readThermocouple();
        mcp_ambient = mcp.readAmbient();
        
        // 오존 센서 읽기 (전역 객체 ozone 사용)
        ozone_val = ozone.readOzoneData(COLLECT_NUMBER);
        
        xSemaphoreGive(i2cMutex);
        
        // 감마 센서 읽기
        Gamma_Mod_Read_Safe(0xB3);
        float gamma = gamma_buffer[0] + gamma_buffer[1] / 100.0;
        
        // 모든 데이터 한번에 업데이트
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        latestData.tempC = tempC;
        latestData.bme_temp = bme_temp;
        latestData.bme_humidity = bme_humidity;
        latestData.bme_pressure = bme_pressure;
        latestData.bme_gas_resistance = bme_gas;
        latestData.altitude = altitude;
        latestData.mcp_thermocouple = mcp_thermo;
        latestData.mcp_ambient = mcp_ambient;
        latestData.ozoneConcentration = ozone_val; // <-- 수정 반영
        latestData.gammaRadiation = gamma;
        xSemaphoreGive(dataMutex);

        // GPS 데이터도 latestData로 복사
        if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            xSemaphoreTake(dataMutex, portMAX_DELAY);
            latestData.gps_latitude = latitude;
            latestData.gps_longitude = longitude;
            latestData.gps_altitude = gps_altitude;
            latestData.gps_fix = hasFix;
            latestData.gps_total_satellites = totalSatellites;
            latestData.sats_gps = sats_gps;
            latestData.sats_glonass = sats_glonass;
            latestData.sats_beidou = sats_beidou;
            latestData.sats_galileo = sats_galileo;
            latestData.sats_sbas = sats_sbas;
            latestData.sats_qzss = sats_qzss;
            latestData.gps_year = gps_year;
            latestData.gps_month = gps_month;
            latestData.gps_day = gps_day;
            latestData.gps_hour = gps_hour;
            latestData.gps_minute = gps_minute;
            latestData.gps_second = gps_second;
            xSemaphoreGive(dataMutex);
            xSemaphoreGive(gpsMutex);
        }
      }
    #endif
    
    // 큐로 전송 (시리얼 출력용)
    SensorData dataForQueue;
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    dataForQueue = latestData;
    xSemaphoreGive(dataMutex);
    
    xQueueSend(dataQueue, &dataForQueue, pdMS_TO_TICKS(10));
  }
}

// ===== SD 로깅 태스크 (정확히 100ms 주기) =====
// ===== SD 샘플러 태스크 (정확히 100ms 주기, SD I/O는 하지 않음) =====
void sdLoggingTask(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(100);

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency); // 틱 드리프트 없이 정확히 100ms

    SensorData snapshot;
    bool ok = true;

    // GPS와 센서 최신값을 가능한 빠르게 복사(뮤텍스는 짧게 유지)
    if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      snapshot.gps_latitude = latitude;
      snapshot.gps_longitude = longitude;
      snapshot.gps_altitude = gps_altitude;
      snapshot.gps_total_satellites = totalSatellites;
      snapshot.gps_fix = hasFix;
      snapshot.sats_gps = sats_gps;
      snapshot.sats_glonass = sats_glonass;
      snapshot.sats_beidou = sats_beidou;
      snapshot.sats_galileo = sats_galileo;
      snapshot.gps_year = gps_year;
      snapshot.gps_month = gps_month;
      snapshot.gps_day = gps_day;
      snapshot.gps_hour = gps_hour;
      snapshot.gps_minute = gps_minute;
      snapshot.gps_second = gps_second;
      xSemaphoreGive(gpsMutex);
    } else {
      // 잠깐이라도 mutex를 못얻으면 이번 샘플은 건너뛰어 주기성은 유지
      ok = false;
    }

    if (ok) {
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        // latestData 전체를 빠르게 복사
        snapshot = latestData; // struct 전체 대입 (gps 필드는 이미 덮어씀)
        // 위에서 넣은 GPS 필드들이 data 복사로 덮어쓰여질 수 있으니 GPS 복사 후에 덮어쓸 경우 재설정 필요.
        // 안전하게 하려면 GPS 필드는 복사 후 다시 덮어씀:
        snapshot.gps_latitude = latitude;
        snapshot.gps_longitude = longitude;
        snapshot.gps_altitude = gps_altitude;
        snapshot.gps_total_satellites = totalSatellites;
        snapshot.gps_fix = hasFix;
        snapshot.sats_gps = sats_gps;
        snapshot.sats_glonass = sats_glonass;
        snapshot.sats_beidou = sats_beidou;
        snapshot.sats_galileo = sats_galileo;
        snapshot.gps_year = gps_year;
        snapshot.gps_month = gps_month;
        snapshot.gps_day = gps_day;
        snapshot.gps_hour = gps_hour;
        snapshot.gps_minute = gps_minute;
        snapshot.gps_second = gps_second;
        xSemaphoreGive(dataMutex);
      } else {
        ok = false;
      }
    }

    if (!ok) {
      // 데이터를 안전히 얻지 못했으면 이번 주기엔 큐에 넣지 않고 다음 주기로 넘어갑니다.
      // (주기성을 우선하므로 일부 샘플을 드롭합니다)
      continue;
    }

    // 큐에 빠르게 넣기 (블로킹 없음)
    if (xQueueSend(sdQueue, &snapshot, 0) != pdPASS) {
      // 큐가 가득 찬 경우: 오래된 항목을 하나 버리고 최신 샘플을 넣음
      SensorData drop;
      xQueueReceive(sdQueue, &drop, 0); // oldest pop
      xQueueSend(sdQueue, &snapshot, 0); // now should succeed
      // (로깅이 느리면 데이터 손실이 발생하므로 큐 크기를 늘리는 것도 고려)
    }
  }
}

// ===== SD Writer 태스크: 큐에서 꺼내 실제로 SD에 기록 (spiMutex로 보호) =====
void sdWriterTask(void *pvParameters) {
  SensorData toWrite;
  for (;;) {
    // 큐에 데이터가 들어올 때까지 대기
    if (xQueueReceive(sdQueue, &toWrite, portMAX_DELAY) == pdPASS) {
      // SPI 접근 보호
      xSemaphoreTake(spiMutex, portMAX_DELAY);
      logDataToSD(toWrite);
      xSemaphoreGive(spiMutex);
    }
  }
}

// ===== OLED 표시 태스크 =====
void oledDisplayTask(void *pvParameters) {
  static int displayMode = 0;
  const int maxDisplayMode = 8;

  for (;;) {
    SensorData dataToShow;

    // 뮤텍스를 사용하여 안전하게 최신 데이터 복사
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    dataToShow = latestData;
    xSemaphoreGive(dataMutex);

    // GPS 데이터도 별도로 최신 정보로 가져오기
    if (xSemaphoreTake(gpsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        dataToShow.gps_latitude = latitude;
        dataToShow.gps_longitude = longitude;
        dataToShow.gps_altitude = gps_altitude;
        dataToShow.gps_fix = hasFix;
        dataToShow.gps_total_satellites = totalSatellites;
        dataToShow.sats_gps = sats_gps;
        dataToShow.sats_glonass = sats_glonass;
        dataToShow.sats_beidou = sats_beidou;
        dataToShow.sats_galileo = sats_galileo;
        dataToShow.sats_sbas = sats_sbas;
        dataToShow.sats_qzss = sats_qzss;
        dataToShow.gps_year = gps_year;
        dataToShow.gps_month = gps_month;
        dataToShow.gps_day = gps_day;
        dataToShow.gps_hour = gps_hour;
        dataToShow.gps_minute = gps_minute;
        dataToShow.gps_second = gps_second;
        xSemaphoreGive(gpsMutex);
    }

    // OLED 업데이트는 I2C 뮤텍스로 보호
    xSemaphoreTake(i2cMutex, portMAX_DELAY);
    
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);

    switch (displayMode) {
      case 0: // GPS 정보
        display.println("GPS Status");
        display.printf("Fix: %s, Sats: %d\n", dataToShow.gps_fix ? "Yes" : "No", dataToShow.gps_total_satellites);
        display.printf("Lat: %.4f\n", dataToShow.gps_latitude);
        display.printf("Lon: %.4f\n", dataToShow.gps_longitude);
        display.printf("GPS Alt: %.1f m\n", dataToShow.gps_altitude);
        display.printf("Time: %04d-%02d-%02d %02d:%02d:%02d\n",
                       dataToShow.gps_year, dataToShow.gps_month, dataToShow.gps_day,
                       dataToShow.gps_hour, dataToShow.gps_minute, dataToShow.gps_second);
        display.printf("Sats: GPS=%d, GLO=%d\n", dataToShow.sats_gps, dataToShow.sats_glonass);
        break;
      case 1: // 온도 / 습도
        display.println("Temp / Humidity");
        display.printf("Water: %.1f C\n", dataToShow.tempC);
        display.printf("Air:   %.1f C\n", dataToShow.bme_temp);
        display.printf("Humid: %.1f %%\n", dataToShow.bme_humidity);
        break;
      case 2: // 기압 / 고도
        display.println("Pressure / Baro Alt");
        display.printf("Pres: %.1f hPa\n", dataToShow.bme_pressure);
        display.printf("Alt:  %.1f m\n", dataToShow.altitude);
        break;
      case 3: // 미세먼지
        display.println("Particulate Matter");
        display.printf("PM1.0: %d\n", dataToShow.pms_1_0);
        display.printf("PM2.5: %d\n", dataToShow.pms_2_5);
        display.printf("PM10:  %d\n", dataToShow.pms_10);
        break;
      case 4: // 기타 가스
        display.println("Gases");
        display.printf("Ozone: %.1f ppb\n", dataToShow.ozoneConcentration);
        display.printf("Gamma: %.2f uSv/h\n", dataToShow.gammaRadiation);
        break;
      case 5: // IMU (가속도)
        display.println("IMU (Accel)");
        display.printf("X: %.2f\n", dataToShow.bmi_accelX);
        display.printf("Y: %.2f\n", dataToShow.bmi_accelY);
        display.printf("Z: %.2f\n", dataToShow.bmi_accelZ);
        break;
      case 6: // IMU (자이로)
        display.println("IMU (Gyro)");
        display.printf("X: %.2f\n", dataToShow.bmi_gyroX);
        display.printf("Y: %.2f\n", dataToShow.bmi_gyroY);
        display.printf("Z: %.2f\n", dataToShow.bmi_gyroZ);
        break;
      case 7: // 자기장 센서
        display.println("Magnetometer");
        display.printf("X: %.2f uT\n", dataToShow.magX);
        display.printf("Y: %.2f uT\n", dataToShow.magY);
        display.printf("Z: %.2f uT\n", dataToShow.magZ);
        break;
      case 8: // MCP9600 온도
        display.println("MCP9600 Temp");
        display.printf("Thermocouple: %.2f C\n", dataToShow.mcp_thermocouple);
        display.printf("Ambient: %.2f C\n", dataToShow.mcp_ambient);
        break;
    }

    display.display();
    
    xSemaphoreGive(i2cMutex);

    displayMode = (displayMode + 1) % maxDisplayMode; // 다음 표시 모드로 전환

    vTaskDelay(pdMS_TO_TICKS(2000)); // 2초마다 업데이트
  }
}

// dataProcessingTask 구현 (파일의 다른 태스크 구현들과 같은 위치에 추가)
void dataProcessingTask(void *pvParameters) {
  uint32_t lastTxTime = 0;

  for (;;) {
    SensorData recv;
    // 큐에서 새 데이터가 들어올 때까지 대기
    if (xQueueReceive(dataQueue, &recv, portMAX_DELAY) == pdPASS) {
      // 최신 데이터로 갱신 (다른 태스크가 읽을 수 있도록 뮤텍스로 보호)
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        latestData = recv;
        xSemaphoreGive(dataMutex);
      }

      // 시리얼로 출력 (디버그/로깅)
      printDataToSerial(recv);

      // 실제 하드웨어 모드에서는 LoRa로 주기적으로 전송
      #ifndef SIMULATION_MODE
        uint32_t now = millis();
        if (now - lastTxTime >= LORA_TX_INTERVAL_MS) {
          // SPI 접근은 spiMutex로 보호
          if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            sendDataViaLoRa(recv);
            xSemaphoreGive(spiMutex);
            lastTxTime = now;
          }
        }
      #endif
    }
  }
}


// ===== 하드웨어 및 유틸리티 함수 =====

void initializeHardware() {
  Wire.begin(21, 22, 400000); // OLED 핀 설정 (SDA, SCL, 속도)
  Serial.println("Wire 초기화 완료");

  #ifndef SIMULATION_MODE
    // --- OLED 초기화 (I2C 뮤텍스 사용) ---
    Serial.print("OLED 초기화 중... ");
    // SSD1306_SWITCHCAPVCC = generate display voltage from 3.3V internally
    if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) { 
        Serial.println(F("[실패]"));
        // 실패해도 계속 진행할 수 있도록 주석 처리
        // while(1); 
    } else {
        Serial.println(F("[성공]"));
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0,0);
        display.println("OLED Init OK");
        display.display();
        delay(1000);
    }

    // --- SPI 초기화 순서 변경: SD 카드 먼저 ---
    Serial.print("SD 카드 초기화 중 (HSPI)... ");
    spi_sd.begin(SD_SCK, SD_MISO, SD_MOSI, -1); // CS핀은 SD.begin에서 관리
    if (!SD.begin(SD_CS, spi_sd)) {
      Serial.println("[실패]");
      while (1);
    }
    Serial.println("[성공]");

    delay(100);

    Serial.print("LoRa 모듈 초기화 중 (VSPI)... ");
    spi_lora.begin(LORA_SCK, LORA_MISO, LORA_MOSI, -1); // CS핀은 LoRa.setPins에서 관리
    LoRa.setSPI(spi_lora);
    LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
    if (!LoRa.begin(LORA_BAND)) {
      Serial.println("[실패]");
      while (1);
    }
    LoRa.setTxPower(20);
    LoRa.setCodingRate4(8);
    Serial.println("[성공]");

    // 센서 초기화 (I2C 센서들)
    Serial.println("각 센서 초기화 시작...");
    if (!myI2CGPS.begin()) { Serial.println("GPS 초기화 실패"); while (1); }
    if (bmi270.beginI2C(0x68) != BMI2_OK) { Serial.println("BMI270 연결 실패"); while (1); }
    if (!mlx90393.begin_I2C(0x18, &Wire)) { Serial.println("MLX90393 연결 실패"); while (1); }
    if (!mcp.begin(MCP9600_I2C_ADDR, &Wire)) { Serial.println("MCP9600 연결 실패"); while (1); }
    if (!bme.begin(BME688_I2C_ADDR)) { Serial.println("BME688 연결 실패"); while (1); }
    ds18b20.begin();
    while (!ozone.begin(OZONE_IICAddress)) { Serial.println("오존 센서 재시도"); delay(1000); }
    
    // 감마 센서 초기화 (뮤텍스 보호된 함수 사용)
    Gamma_Mod_Read_Safe(0xA0);
    Serial.println("모든 센서 초기화 완료.");
  #else
    Serial.println("!!! 시뮬레이션 모드로 실행 중 !!!");
    Serial.println("실제 하드웨어 초기화를 건너뜁니다.");
  #endif
}

void printDataToSerial(const SensorData& data) {
  Serial.println("\n--- 센서 데이터 ---");
  if (data.gps_year > 2000) {
    Serial.printf("GPS Time: %04d-%02d-%02d %02d:%02d:%02d UTC\n", data.gps_year, data.gps_month, data.gps_day, data.gps_hour, data.gps_minute, data.gps_second);
  } else {
    Serial.println("GPS Time: Not available");
  }
  Serial.printf("GPS Info: Fix=%s, Lat=%.6f, Lon=%.6f, Sats=%d (G:%d,L:%d,B:%d,A:%d)\n", 
                data.gps_fix ? "Yes" : "No", data.gps_latitude, data.gps_longitude, data.gps_total_satellites, data.sats_gps, data.sats_glonass, data.sats_beidou, data.sats_galileo);
  Serial.printf("고도: 기압=%.1f m, GPS=%.1f m\n", data.altitude, data.gps_altitude);
  Serial.printf("온도: 수온=%.2f C, 대기=%.2f C | 습도: %.2f %% | 기압: %.2f hPa\n", data.tempC, data.bme_temp, data.bme_humidity, data.bme_pressure);
  Serial.printf("미세먼지: PM1.0=%d, PM2.5=%d, PM10=%d ug/m3\n", data.pms_1_0, data.pms_2_5, data.pms_10);
  Serial.printf("기타: MCP9600 온도=%.2f C, Ambient=%.2f C | MLX90393: MagX=%.2f uT, MagY=%.2f uT, MagZ=%.2f uT\n", data.mcp_thermocouple, data.mcp_ambient, data.magX, data.magY, data.magZ);
  Serial.printf("BMI270: AccelX=%.2f G, AccelY=%.2f G, AccelZ=%.2f G | GyroX=%.2f dps, GyroY=%.2f dps, GyroZ=%.2f dps\n", 
                data.bmi_accelX, data.bmi_accelY, data.bmi_accelZ, data.bmi_gyroX, data.bmi_gyroY, data.bmi_gyroZ);
  Serial.printf("기타: 오존=%.2f PPB, 감마선=%.2f uSv/h\n", data.ozoneConcentration, data.gammaRadiation);
}

// SD 카드에 센서 데이터를 기록하는 함수
void logDataToSD(const SensorData& data) {
  // Step 1: Check if the log file exists. If not, create it and write the header.
  if (!SD.exists("/sensor_log.csv")) {
    File logFile = SD.open("/sensor_log.csv", FILE_WRITE);
    if (logFile) {
      Serial.println("Log file not found, creating and writing header...");
      logFile.println("GPSTimestamp,BoardMillis,Fix,Latitude,Longitude,TotalSats,GpsSats,GlonassSats,BeidouSats,GalileoSats,WaterTemp(C),AirTemp(C),Humidity(%),Pressure(hPa),Gas(KOhms),Altitude(m),GpsAltitude(m),Thermo(C),Ambient(C),MagX(uT),MagY(uT),MagZ(uT),AccelX(G),AccelY(G),AccelZ(G),GyroX(dps),GyroY(dps),GyroZ(dps),PM1.0,PM2.5,PM10,Ozone(ppb),Gamma(uSv/h)");
      logFile.close(); // Close the file to save the header
    } else {
      Serial.println("[오류] SD 로그 파일 생성 실패!");
      return; // Stop if we can't create the file
    }
  }

  // Step 2: Open the file in append mode and write the data.
  File logFile = SD.open("/sensor_log.csv", FILE_APPEND);
  if (logFile) {
    // GPS 타임스탬프를 ISO 8601 형식(YYYY-MM-DDTHH:MM:SSZ)으로 기록
    if (data.gps_year > 2000) {
      logFile.printf("%04d-%02d-%02dT%02d:%02d:%02dZ,", data.gps_year, data.gps_month, data.gps_day, data.gps_hour, data.gps_minute, data.gps_second);
    } else {
      logFile.print("N/A,"); // 시간이 유효하지 않을 경우
    }
    logFile.printf("%lu,%d,%.6f,%.6f,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%.2f,%.2f\n",
      millis(), data.gps_fix, data.gps_latitude, data.gps_longitude, data.gps_total_satellites,
      data.sats_gps, data.sats_glonass, data.sats_beidou, data.sats_galileo,
      data.tempC, data.bme_temp, data.bme_humidity, data.bme_pressure,
      data.bme_gas_resistance, data.altitude, data.gps_altitude, data.mcp_thermocouple, data.mcp_ambient, data.magX, data.magY, data.magZ,
      data.bmi_accelX, data.bmi_accelY, data.bmi_accelZ, data.bmi_gyroX, data.bmi_gyroY, data.bmi_gyroZ,
      data.pms_1_0, data.pms_2_5, data.pms_10, data.ozoneConcentration, data.gammaRadiation);
    logFile.close();
    // Serial.println("SD 카드에 데이터 저장 완료."); // This message is too frequent, commented out.
  } else {
    Serial.println("[오류] SD 로그 파일 열기 실패 (append)!");
  }
}

void sendDataViaLoRa(const SensorData& data) {
  Serial.print("LoRa로 데이터 송신 중... ");
  if (!LoRa.beginPacket()) {
    Serial.println("실패. (beginPacket)");
    return;
  }
  LoRa.write((uint8_t*)&data, sizeof(data));
  if (LoRa.endPacket()) {
    Serial.println("완료.");
  } else {
    Serial.println("실패. (endPacket)");
  }
}

// I2C 뮤텍스로 보호된 감마 센서 읽기 함수
void Gamma_Mod_Read_Safe(int cmd) {
  xSemaphoreTake(i2cMutex, portMAX_DELAY);
  
  Wire.beginTransmission(gamma_addr);
  Wire.write(cmd);
  Wire.endTransmission();
  delay(10);
  Wire.requestFrom(gamma_addr, 2);
  for (byte i = 0; i < 2 && Wire.available(); i++) {
    gamma_buffer[i] = Wire.read();
  }
  
  xSemaphoreGive(i2cMutex);
}