#include <Wire.h>
#include "LoRaWan_APP.h"
#include <esp_random.h>
#include <MPU6050_light.h>

#define USE_DISPLAY
#define USE_MPU
#define USE_GYRO_DATA

#ifdef USE_DISPLAY
#include "HT_SSD1306Wire.h"
SSD1306Wire factory_display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
#endif

extern TwoWire Wire1;
MPU6050 mpu(Wire1);

float pitch = 0, roll = 0;
float pitchOffset = 0, rollOffset = 0;

 int offsetX = 0;
  int offsetY = 0;

bool isCalibrated = false;

const int sdaPin = 41;
const int sclPin = 42;

static RadioEvents_t RadioEvents;

#define RF_FREQUENCY                868000000
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_CRC_ENABLED            true
#define LORA_IQ_INVERSION_ON        false

void buildCompactPayload(
  char *buffer,
  size_t bufferSize,
  float x,
  float y,
  float z,
  float pitchValue,
  float rollValue,
  int offsetXValue,
  int offsetYValue
) {
  snprintf(
    buffer,
    bufferSize,
    "G1,%d,%d,%d,%d,%d,%d,%d,e",
    (int)roundf(x * 10.0f),
    (int)roundf(y * 10.0f),
    (int)roundf(z * 10.0f),
    (int)roundf(pitchValue * 10.0f),
    (int)roundf(rollValue * 10.0f),
    offsetXValue,
    offsetYValue
  );
}

void setupLoRa() {
  RadioEvents.TxDone = NULL;
  RadioEvents.TxTimeout = NULL;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);

  Radio.SetTxConfig(
    MODEM_LORA,
    14,
    0,
    LORA_BANDWIDTH,
    LORA_SPREADING_FACTOR,
    LORA_CODINGRATE,
    LORA_PREAMBLE_LENGTH,
    LORA_FIX_LENGTH_PAYLOAD_ON,
    LORA_CRC_ENABLED,
    0,
    0,
    LORA_IQ_INVERSION_ON,
    3000
  );
}

void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

void calibrateOffsets() {
  float pitchSum = 0, rollSum = 0;
  const int samples = 100;

  for (int i = 0; i < samples; i++) {
    float ax = mpu.getAccX();
    float ay = mpu.getAccY();
    float az = mpu.getAccZ();

    float p = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
    float r = atan2(ay, az) * 180.0 / PI;

    pitchSum += p;
    rollSum += r;
    delay(10);
  }

  pitchOffset = pitchSum / samples;
  rollOffset = rollSum / samples;
  Serial.printf("Calibrated pitchOffset = %.2f, rollOffset = %.2f\n", pitchOffset, rollOffset);
  isCalibrated = true;
}

void setupMPU() {
  Wire1.begin(sdaPin, sclPin, 400000);
  byte status = mpu.begin();
  if (status != 0) {
    Serial.print("MPU6050 init mislukt met code: ");
    Serial.println(status);
    while (1);
  }
  Serial.println("MPU6050 verbonden");
  delay(1000);
  mpu.calcGyroOffsets();
  calibrateOffsets();
}

void setup() {
#ifdef USE_DISPLAY
  VextON();
  delay(100);
  factory_display.init();
  factory_display.clear();
  factory_display.setFont(ArialMT_Plain_24);
  factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
  factory_display.display();
#endif

  Serial.begin(115200);

#ifdef USE_MPU
  setupMPU();
#endif
  pinMode(33, INPUT_PULLUP);  // knop op GPIO21
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  setupLoRa();
}
unsigned long lastSendTime = 0;
const unsigned long sendInterval = 1000; // minimaal 200 ms

void loop() {
#ifdef USE_MPU

if (digitalRead(33) == LOW) {
  Serial.println("Knop ingedrukt!");
  calibrateOffsets();  // of wat je maar wil
}


  mpu.update();

  int16_t ax = (int16_t)(mpu.getAccX() * 16384.0);
  int16_t ay = (int16_t)(mpu.getAccY() * 16384.0);
  int16_t az = (int16_t)(mpu.getAccZ() * 16384.0);
  int16_t gx = (int16_t)(mpu.getGyroX() * 131.0);
  int16_t gy = (int16_t)(mpu.getGyroY() * 131.0);
  int16_t gz = (int16_t)(mpu.getGyroZ() * 131.0);

  float ax_f = ax / 16384.0;
  float ay_f = ay / 16384.0;
  float az_f = az / 16384.0;
  float gx_f = gx / 131.0;
  float gy_f = gy / 131.0;
  float gz_f = gz / 131.0;

  pitch = atan2(-ax_f, sqrt(ay_f * ay_f + az_f * az_f)) * 180.0 / PI - pitchOffset;
  roll = atan2(ay_f, az_f) * 180.0 / PI - rollOffset;
 offsetX = constrain((int)(roll * 2), -30, 30);
  offsetY = constrain((int)(pitch * 2), -20, 20);

  char msg[96];
  buildCompactPayload(msg, sizeof(msg), gx_f, gy_f, gz_f, pitch, roll, offsetX, offsetY);

#ifdef USE_DISPLAY
  updateOledDisplay();
#endif
  unsigned long now = millis();
  if (now - lastSendTime > sendInterval) {
    Radio.Send((uint8_t *)msg, strlen(msg));
    Serial.println(msg);
    lastSendTime = now;
  }else{

    //  Serial.println(" wait too fast");
  }

#else
  float gx_f = (esp_random() % 4000 - 2000) / 1000.0;
  float gy_f = (esp_random() % 4000 - 2000) / 1000.0;
  float gz_f = (esp_random() % 4000 - 2000) / 1000.0;

  char msg[96];
  buildCompactPayload(msg, sizeof(msg), gx_f, gy_f, gz_f, pitch, roll, offsetX, offsetY);
  Radio.Send((uint8_t *)msg, strlen(msg));
  Serial.println(msg);
#endif

  delay(200);
}

const uint8_t checkmark_bitmap[] PROGMEM = {
  0b00000000,
  0b00000001,
  0b00000011,
  0b00000110,
  0b10001100,
  0b11011000,
  0b01110000,
  0b00100000
};

void updateOledDisplay() {
  int centerX = 64;
  int centerY = 32;
 
  factory_display.clear();

  

 // Teken de rechthoek en de bal
factory_display.drawRect(32, 12, 64, 40);
factory_display.fillCircle(centerX + offsetX, centerY + offsetY, 3);
factory_display.drawLine(centerX - 10, centerY, centerX + 10, centerY); // horizontaal
factory_display.drawLine(centerX, centerY -10, centerX, centerY + 10); // verticaal
// Tekstinstellingen
factory_display.setFont(ArialMT_Plain_10);

// Pitch links van de rechthoek
factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
factory_display.drawString(0, 20, String("P:") + String(pitch, 1));

// Roll rechts van de rechthoek
factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
factory_display.drawString(100, 20, String("R:") + String(roll, 1));


  bool isLevel = abs(pitch) < 1.0 && abs(roll) < 1.0;
  if (isLevel) {
    factory_display.drawXbm(0, 0, 8, 8, checkmark_bitmap);
    factory_display.drawString(10, 0, "Waterpas");
  }
if (isCalibrated && abs(pitch) < 0.5 && abs(roll) < 0.5) {
    factory_display.drawXbm(120, 0, 8, 8, checkmark_bitmap);
    factory_display.drawString(100, 0, "cali");
  }
  factory_display.display();
}
