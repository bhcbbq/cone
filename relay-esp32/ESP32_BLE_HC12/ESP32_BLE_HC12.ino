#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

HardwareSerial HC12(2);

#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLECharacteristic *txCharacteristic;

bool deviceConnected = false;
String hc12Buffer = "";


// ============================================================
// HEARTBEAT 설정
// ============================================================

// 마지막 HEARTBEAT 전송 시간
unsigned long lastHeartbeatTime = 0;

// 0.5초마다 HEARTBEAT 전송
const unsigned long HEARTBEAT_INTERVAL = 500;


// ============================================================
// PHONE -> ESP32 -> HC12
// ============================================================

class RXCallback : public BLECharacteristicCallbacks {

  void onWrite(BLECharacteristic *pCharacteristic) override {

    String value = pCharacteristic->getValue().c_str();
    value.trim();

    if (value.length() > 0) {

      Serial.print("Phone -> ESP32 : ");
      Serial.println(value);

      // 폰에서 받은 명령을 HC-12로 전달
      HC12.println(value);

      Serial.print("ESP32 -> HC12 : ");
      Serial.println(value);
    }
  }
};


// ============================================================
// BLE CONNECT / DISCONNECT
// ============================================================

class ServerCallbacks : public BLEServerCallbacks {

  void onConnect(BLEServer *pServer) override {

    deviceConnected = true;

    // 연결 직후 heartbeat 시간 초기화
    lastHeartbeatTime = millis();

    Serial.println("BLE CONNECTED");
  }


  void onDisconnect(BLEServer *pServer) override {

    // ========================================================
    // BLE 연결 끊김 → 즉시 비상정지 명령 전송
    // ========================================================

    HC12.println("EMERGENCY_STOP");

    Serial.println("ESP32 -> HC12 : EMERGENCY_STOP");

    deviceConnected = false;

    Serial.println("BLE DISCONNECTED");


    // BLE 광고 다시 시작
    delay(200);

    BLEDevice::startAdvertising();

    Serial.println("BLE ADVERTISING RESTARTED");
  }
};


// ============================================================
// ESP32 -> PHONE
// ============================================================

void sendToPhone(String message) {

  if (!deviceConnected) return;

  txCharacteristic->setValue(message.c_str());
  txCharacteristic->notify();

  Serial.print("ESP32 -> Phone : ");
  Serial.println(message);
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);


  // ==========================================================
  // HC-12
  // ==========================================================

  HC12.begin(
    115200,
    SERIAL_8N1,
    16,
    17
  );


  // ==========================================================
  // BLE
  // ==========================================================

  BLEDevice::init("ESP32_CONE");

  BLEServer *server =
    BLEDevice::createServer();

  server->setCallbacks(
    new ServerCallbacks()
  );


  BLEService *service =
    server->createService(
      SERVICE_UUID
    );


  // ==========================================================
  // Phone -> ESP32
  // ==========================================================

  BLECharacteristic *rxCharacteristic =
    service->createCharacteristic(
      RX_UUID,
      BLECharacteristic::PROPERTY_WRITE |
      BLECharacteristic::PROPERTY_WRITE_NR
    );

  rxCharacteristic->setCallbacks(
    new RXCallback()
  );


  // ==========================================================
  // ESP32 -> Phone
  // ==========================================================

  txCharacteristic =
    service->createCharacteristic(
      TX_UUID,
      BLECharacteristic::PROPERTY_NOTIFY
    );

  txCharacteristic->addDescriptor(
    new BLE2902()
  );


  // ==========================================================
  // BLE 시작
  // ==========================================================

  service->start();


  BLEAdvertising *advertising =
    BLEDevice::getAdvertising();

  advertising->addServiceUUID(
    SERVICE_UUID
  );

  advertising->setScanResponse(true);

  advertising->start();


  Serial.println("BLE + HC12 READY");
}


// ============================================================
// LOOP
// ============================================================

void loop() {


  // ==========================================================
  // HEARTBEAT
  // BLE 연결 중일 때 0.5초마다 HC-12로 전송
  // ==========================================================

  if (deviceConnected) {

    unsigned long now = millis();

    if (
      now - lastHeartbeatTime
      >= HEARTBEAT_INTERVAL
    ) {

      lastHeartbeatTime = now;

      HC12.println("HEARTBEAT");

      // 필요하면 확인용
      Serial.println(
        "ESP32 -> HC12 : HEARTBEAT"
      );
    }
  }


  // ==========================================================
  // HC12 -> ESP32 -> PHONE
  // ==========================================================

  while (HC12.available()) {

    char c = HC12.read();


    if (c == '\n') {

      hc12Buffer.trim();


      if (hc12Buffer.length() > 0) {

        Serial.print(
          "HC12 -> ESP32 : "
        );

        Serial.println(
          hc12Buffer
        );


        // HC-12 응답이 실제로 들어왔으므로
        // 연결됨으로 판단
        sendToPhone(
          "HC12_CONNECTED"
        );


        // 원래 HC-12 메시지도
        // 그대로 앱으로 전달
        sendToPhone(
          hc12Buffer
        );
      }


      hc12Buffer = "";

    }

    else if (c != '\r') {

      hc12Buffer += c;
    }
  }


  delay(1);
}