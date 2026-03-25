#include "Arduino.h"
#include <ArduinoJson.h>

// === Optionele modules ===
#define USE_BLE
#define USE_DISPLAY
#define USE_LORA  // <-- deze regel uitzetten als je geen LoRa wilt

#include "LoRaWan_APP.h"

#ifdef USE_BLE
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#endif

#ifdef USE_DISPLAY
#include "HT_SSD1306Wire.h"
SSD1306Wire factory_display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
const unsigned char checkmark_bitmap[] PROGMEM = {
  0b00000000,
  0b00000001,
  0b00000011,
  0b00000110,
  0b10001100,
  0b11011000,
  0b01110000,
  0b00100000
};
const unsigned char red_cross_bitmap[] PROGMEM = {
  0b10000001,
  0b01000010,
  0b00100100,
  0b00011000,
  0b00011000,
  0b00100100,
  0b01000010,
  0b10000001
};
#endif

void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}
int lastRSSI = -100;  // begin met een lage waarde
// === LoRa config ===
#ifdef USE_LORA
#define RF_FREQUENCY                868000000
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_SYMBOL_TIMEOUT         0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON        false
#define BUFFER_SIZE 512

static RadioEvents_t RadioEvents;
char rxpacket[BUFFER_SIZE];
bool lora_idle = true;
bool lora_data_ready = false;
#endif

// === BLE config ===
#ifdef USE_BLE
#define SERVICE_UUID        "0000BEEF-0000-1000-8000-00805F9B34FB"
#define CHARACTERISTIC_UUID "0000C0DE-0000-1000-8000-00805F9B34FB"

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool deviceConnected = false;

class MyServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    deviceConnected = true;
    Serial.println("BLE Client connected");
     
     factory_display.drawXbm(115, 0, 8, 8, checkmark_bitmap);
     factory_display.display();
  };
  void onDisconnect(BLEServer* pServer) override {
    deviceConnected = false;
   
    factory_display.drawXbm(115, 0, 8, 8, red_cross_bitmap);
    factory_display.display();
    Serial.println("BLE Client disconnected");
    // Small delay to let the stack settle before re-advertising
    delay(50);
    // Restart advertising so the iPhone can rediscover us
    pServer->getAdvertising()->start();
    Serial.println("Advertising restarted after disconnect");
  }
};
#endif

// === Sensor / weergave data ===
//bool isCalibrated = false;
float x, y, z, pitch, roll;
int offsetX, offsetY;
String from = "init";

#ifdef USE_DISPLAY
void updateOledDisplay() {
  int centerX = 64;
  int centerY = 32;

  factory_display.clear();

//  if (isCalibrated && abs(pitch) < 0.5 && abs(roll) < 0.5) {
 //   factory_display.drawXbm(100, 0, 8, 8, checkmark_bitmap);
 // }

  factory_display.drawRect(32, 12, 64, 40);
  factory_display.fillCircle(centerX + offsetX, centerY + offsetY, 3);

  factory_display.setFont(ArialMT_Plain_10);
  factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
  factory_display.drawString(0, 20, String("P:") + String(pitch, 1));
  factory_display.drawString(100, 20, String("R:") + String(roll, 1));

  if (abs(pitch) < 1.0 && abs(roll) < 1.0) {
    factory_display.drawXbm(0, 0, 8, 8, checkmark_bitmap);
    factory_display.drawString(10, 0, "WATERPAS");
  }
  if ( deviceConnected){
     factory_display.drawString(90, 0, "BLE");
      factory_display.drawXbm(115, 0, 8, 8, checkmark_bitmap);


  }else{
     factory_display.drawString(90, 0, "BLE");
    factory_display.drawXbm(115, 0, 8, 8, red_cross_bitmap);
    
  }
  // Signaalsterktebalk onder de rechthoek
  int barX = 32;
  int barY = 54;
  int barWidth = 64;
  int barHeight = 6;

  // Map RSSI (-100 tot -30 dBm) naar breedte van 0 tot 64 pixels
  int signalStrength = constrain(map(lastRSSI, -100, -30, 0, barWidth), 0, barWidth);
  factory_display.drawString(10, barY - barHeight, String("") + String(lastRSSI));
  factory_display.drawRect(barX, barY, barWidth, barHeight);
  factory_display.fillRect(barX, barY, signalStrength, barHeight);

  factory_display.display();
}
#else
void updateOledDisplay() {
  Serial.println("Geen display beschikbaar");
}
#endif

#ifdef USE_LORA
void handleReceivedPacket() {
  StaticJsonDocument<512> doc;
  DeserializationError error = deserializeJson(doc, rxpacket);

  if (error) {
    Serial.print("JSON parse error: ");
    Serial.println(error.c_str());
    return;
  }

  x = doc["x"];
  y = doc["y"];
  z = doc["z"];
  pitch = doc["pitch"];
  roll = doc["roll"];
  offsetX = doc["offsetX"];
  offsetY = doc["offsetY"];
  from = doc["from"].as<String>();

  Serial.printf("From: %s | pitch: %.2f | roll: %.2f | offsetX: %d | offsetY: %d\n",
                from.c_str(), pitch, roll, offsetX, offsetY);
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  lastRSSI = rssi;
  if (size >= BUFFER_SIZE) {
    Serial.printf("⚠️  Pakket te groot (%d bytes), max = %d. Afgekapt.\n", size, BUFFER_SIZE - 1);
    size = BUFFER_SIZE - 1;
  }
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  Radio.Sleep();

  Serial.printf("Received packet: %s, RSSI: %d, length: %d\n", rxpacket, rssi, size);
  lora_idle = true;
  lora_data_ready = true;
}
#endif

void setup() {
  Serial.begin(115200);
  VextON();
  delay(1000);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

#ifdef USE_DISPLAY
  factory_display.init();
  factory_display.setFont(ArialMT_Plain_10);
  factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
  factory_display.clear();
  factory_display.drawString(20, 25, "display");
  factory_display.display();
#ifndef USE_LORA
  factory_display.drawString(20, 25, "Geen LoRa actief");
  factory_display.display();
#endif
#endif

#ifdef USE_LORA
  RadioEvents.RxDone = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetRxConfig(
    MODEM_LORA,
    LORA_BANDWIDTH,
    LORA_SPREADING_FACTOR,
    LORA_CODINGRATE,
    0,
    LORA_PREAMBLE_LENGTH,
    LORA_SYMBOL_TIMEOUT,
    LORA_FIX_LENGTH_PAYLOAD_ON,
    0,
    true,
    0,
    0,
    LORA_IQ_INVERSION_ON,
    true
  );
#endif

#ifdef USE_BLE
  BLEDevice::init("LoRa Gyro Receiver");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_READ |
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
  pCharacteristic->addDescriptor(new BLE2902());
  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("BLE Peripheral started, waiting for client to connect.");
#endif
}

void loop() {
#ifdef USE_LORA
  if (lora_idle) {
    lora_idle = false;
    Serial.println("Entering RX mode");
    Radio.Rx(0);
  }

  Radio.IrqProcess();

  if (lora_data_ready) {
    lora_data_ready = false;

    handleReceivedPacket();
    updateOledDisplay();

    #ifdef USE_BLE
    if (deviceConnected && pCharacteristic != nullptr) {
      pCharacteristic->setValue(rxpacket);
      pCharacteristic->notify();
      Serial.println("Notified BLE client with new data.");
    }
    #endif
  }
#endif
}
