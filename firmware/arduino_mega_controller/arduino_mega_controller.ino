#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "DFRobot_EOxygenSensor.h"

// --- MOTOR VE ENCODER PINLERI ---
const int enc1A = 2;  const int enc1B = 3;
const int enc2A = 18; const int enc2B = 19;
const int PWMA = 5;   const int AIN1 = 7; const int AIN2 = 8;
const int PWMB = 6;   const int BIN1 = 9; const int BIN2 = 10;
const int STBY = 11;

volatile long encoder1Count = 0;
volatile long encoder2Count = 0;

// --- SENSÖRLER ---
Adafruit_MPU6050 mpu;
DFRobot_EOxygenSensor_I2C oxygen(&Wire, E_OXYGEN_ADDRESS_0);
float gyroZ_offset = 0;

// --- KONTROL VE ZAMANLAMA ---
const int maxSpeed = 450;
float targetSpeedA = 0;
float targetSpeedB = 0;
const float Kp = 0.8;
int currentPWMA = 0, currentPWMB = 0;
long lastE1 = 0, lastE2 = 0;

unsigned long lastControlTime = 0;
const int controlInterval = 100; // 10Hz (Jetson Bridge ile uyumlu)
unsigned long lastCommandTime = 0;
const int watchDogTimeout = 1000; // 1 saniye komut gelmezse dur (Güvenlik)

// --- FONKSİYON PROTOTİPLERİ ---
void setTargetSpeeds(char command);
void encoder1ISR();
void encoder2ISR();

void setup() {
  Serial.begin(115200); // Jetson ile haberleşme hızı
  Wire.begin();

  pinMode(enc1A, INPUT_PULLUP); pinMode(enc1B, INPUT_PULLUP);
  pinMode(enc2A, INPUT_PULLUP); pinMode(enc2B, INPUT_PULLUP);
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  attachInterrupt(digitalPinToInterrupt(enc1A), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(enc2A), encoder2ISR, CHANGE);

  if (!mpu.begin() || !oxygen.begin()) {
    Serial.println("Hata:SensorlerBaslatilamadi");
    while (1);
  }

  // IMU Basit Kalibrasyon
  float gz_sum = 0;
  for (int i = 0; i < 100; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    gz_sum += g.gyro.z;
    delay(5);
  }
  gyroZ_offset = gz_sum / 100;

  Serial.println("O2:0,GX:0,GY:0,GZ:0,E1:0,E2:0"); // İlk boş veriyi bas
}

void loop() {
  // 1. JETSON'DAN HAREKET KOMUTU ALMA
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    setTargetSpeeds(cmd);
    lastCommandTime = millis(); // Komut geldi, zamanı güncelle
  }

  // 2. GÜVENLİK (WATCHDOG): Jetson kapandıysa veya kablo çıktıysa dur
  if (millis() - lastCommandTime > watchDogTimeout) {
    targetSpeedA = 0;
    targetSpeedB = 0;
  }

  // 3. KONTROL VE VERİ YAYIN DÖNGÜSÜ (10Hz)
  if (millis() - lastControlTime >= controlInterval) {
    lastControlTime = millis();

    noInterrupts();
    long e1 = encoder1Count;
    long e2 = encoder2Count;
    interrupts();

    // Hız Hesaplama (Basit P Kontrol)
    long currentSpeedA = abs(e1 - lastE1);
    long currentSpeedB = abs(e2 - lastE2);
    lastE1 = e1; lastE2 = e2;

    if (targetSpeedA > 0 || targetSpeedB > 0) {
      currentPWMA += (int)((targetSpeedA - currentSpeedA) * Kp);
      currentPWMB += (int)((targetSpeedB - currentSpeedB) * Kp);
    } else {
      currentPWMA = 0; currentPWMB = 0;
    }

    currentPWMA = constrain(currentPWMA, 0, 255);
    currentPWMB = constrain(currentPWMB, 0, 255);

    analogWrite(PWMA, currentPWMA);
    analogWrite(PWMB, currentPWMB);

    // Sensör Okuma
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float o2Val = oxygen.readOxygenConcentration();

    // TEMİZ VERİ YAYINI (Python parse_line fonksiyonu için)
    Serial.print("O2:"); Serial.print(o2Val);
    Serial.print(",GX:"); Serial.print(a.acceleration.x);
    Serial.print(",GY:"); Serial.print(a.acceleration.y);
    Serial.print(",GZ:"); Serial.print(g.gyro.z - gyroZ_offset);
    Serial.print(",E1:"); Serial.print(e1);
    Serial.print(",E2:"); Serial.println(e2); // Satırı bitiren tek println bu
  }
}

// ENCODER KESMELERİ
void encoder1ISR() {
  if (digitalRead(enc1A) == digitalRead(enc1B)) encoder1Count++; else encoder1Count--;
}

void encoder2ISR() {
  if (digitalRead(enc2A) != digitalRead(enc2B)) encoder2Count++; else encoder2Count--;
}

// MOTOR YÖN VE HEDEF HIZ ATAMA
void setTargetSpeeds(char command) {
  switch (command) {
    case 'W':
      digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
      digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH);
      targetSpeedA = maxSpeed;  targetSpeedB = maxSpeed;
      break;
    case 'X':
      digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH);
      digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
      targetSpeedA = maxSpeed;  targetSpeedB = maxSpeed;
      break;
    case 'A':
      digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH);
      digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH);
      targetSpeedA = maxSpeed * 0.7; targetSpeedB = maxSpeed * 0.7;
      break;
    case 'D':
      digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
      digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
      targetSpeedA = maxSpeed * 0.7; targetSpeedB = maxSpeed * 0.7;
      break;
    case 'S':
    default:
      targetSpeedA = 0; targetSpeedB = 0;
      digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
      digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
      break;
  }
}
