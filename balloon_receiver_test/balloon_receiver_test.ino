#include <SPI.h>
#include <LoRa.h>

// =================================================================
// ===== 데이터 구조체 (송신 코드와 반드시 동일해야 합니다) =====
// =================================================================
struct SensorData {
  double gps_latitude, gps_longitude;
  int gps_total_satellites;
  bool gps_fix;
  // 위성 종류별 개수
  int sats_gps, sats_glonass, sats_beidou, sats_galileo;
  // GPS 시간
  uint16_t gps_year;
  uint8_t gps_month, gps_day, gps_hour, gps_minute, gps_second;

  float tempC, bme_temp, bme_humidity, bme_pressure, bme_gas_resistance, altitude;
  float mcp_thermocouple, mcp_ambient;
  float magX, magY, magZ;
  float bmi_accelX, bmi_accelY, bmi_accelZ, bmi_gyroX, bmi_gyroY, bmi_gyroZ;
  uint16_t pms_1_0, pms_2_5, pms_10;
  float ozoneConcentration, gammaRadiation;
};


// =================================================================
// ===== LoRa 핀 설정 (TTGO LoRa32 v2.1.6 기준) =====
// 사용하는 보드에 맞게 핀 번호를 확인하고 수정하세요.
// =================================================================
#define LORA_SCK  5
#define LORA_MISO 19
#define LORA_MOSI 27
#define LORA_CS   18
#define LORA_RST  23 // 송신 코드의 23번 핀을 기준으로 설정 (기존 14에서 변경)
#define LORA_DIO0 26
#define LORA_BAND 915E6 // 송신기와 동일한 주파수 사용

// 함수 프로토타입
void printReceivedData(const SensorData& data);

void setup() {
  Serial.begin(115200);
  while (!Serial); // 시리얼 포트가 준비될 때까지 대기
  
  Serial.println("LoRa 수신기 초기화");

  // SPI 통신 설정
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  
  // LoRa 핀 설정
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);

  // LoRa 모듈 시작
  if (!LoRa.begin(LORA_BAND)) {
    Serial.println("LoRa 초기화 실패!");
    while (1);
  }
  
  // 수신 모드 활성화
  LoRa.receive();
  
  Serial.println("LoRa 수신 대기 중...");
  Serial.println("========================================");
}

void loop() {
  // 수신된 패킷이 있는지 확인
  int packetSize = LoRa.parsePacket();

  if (packetSize > 0) {
    // 패킷 크기가 SensorData 구조체의 크기와 일치하는지 확인
    if (packetSize == sizeof(SensorData)) {
      SensorData receivedData;
      
      // 수신된 바이트를 SensorData 구조체로 직접 읽어들임
      LoRa.readBytes((uint8_t*)&receivedData, packetSize);

      // 수신된 데이터 출력
      printReceivedData(receivedData);

      // 신호 강도(RSSI) 출력
      int rssi = LoRa.packetRssi();
      Serial.print("RSSI: ");
      Serial.println(rssi);
      Serial.println("----------------------------------------");

    } else {
      Serial.print("오류: 예상치 못한 크기의 패킷 수신. 크기: ");
      Serial.println(packetSize);
      
      // 버퍼 비우기
      while(LoRa.available()) {
        LoRa.read();
      }
    }
  }
}

/**
 * @brief 수신된 센서 데이터를 시리얼 모니터에 보기 좋게 출력하는 함수
 * @param data 수신된 SensorData 구조체
 */
void printReceivedData(const SensorData& data) {
  Serial.println("\n--- 데이터 수신 완료 ---");
  
  // GPS 시간 출력
  if (data.gps_year > 2000) {
    Serial.printf("GPS 시간: %04d-%02d-%02d %02d:%02d:%02d UTC\n", 
                  data.gps_year, data.gps_month, data.gps_day, 
                  data.gps_hour, data.gps_minute, data.gps_second);
  } else {
    Serial.println("GPS 시간: 수신 안됨");
  }

  // GPS 정보 출력
  Serial.printf("GPS 정보: Fix=%s, Lat=%.6f, Lon=%.6f, Sats=%d (G:%d,L:%d,B:%d,A:%d)\n", 
                data.gps_fix ? "Yes" : "No", data.gps_latitude, data.gps_longitude, 
                data.gps_total_satellites, data.sats_gps, data.sats_glonass, 
                data.sats_beidou, data.sats_galileo);

  // 온도, 습도, 기압 정보 출력
  Serial.printf("온도/습도: 수온=%.2f C, 대기=%.2f C, 습도=%.2f %%, 기압=%.2f hPa\n", 
                data.tempC, data.bme_temp, data.bme_humidity, data.bme_pressure);

  // 미세먼지 정보 출력
  Serial.printf("미세먼지: PM1.0=%u, PM2.5=%u, PM10=%u ug/m3\n", 
                data.pms_1_0, data.pms_2_5, data.pms_10);

  // 기타 센서 정보 출력
  Serial.printf("기타: 오존=%.2f PPB, 감마선=%.2f uSv/h\n", 
                data.ozoneConcentration, data.gammaRadiation);

  // 가속도/자이로 정보 출력
  Serial.printf("IMU: Acc(%.2f, %.2f, %.2f) G, Gyro(%.2f, %.2f, %.2f) dps\n",
                data.bmi_accelX, data.bmi_accelY, data.bmi_accelZ,
                data.bmi_gyroX, data.bmi_gyroY, data.bmi_gyroZ);
}