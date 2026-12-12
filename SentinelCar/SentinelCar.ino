#include "BluetoothSerial.h"
#include <Adafruit_BME280.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <NimBLEDevice.h>

BluetoothSerial serialBLE;
Servo myservo;
int distance = 0;

#define SERVICE_UUID "67676767-6767-6767-6767-676767676767"
#define SENSOR_CHARACTERISTIC_UUID "67676767-6767-6767-6767-676767676768"
#define CAR_CHARACTERISTIC_UUID "67676767-6767-6767-6767-676767676769"

#define RF 12
#define RB 13

#define LF 18
#define LB 19

// #define REMOTE_PIN 35

#define LDRPin 34

#define trigPin 27
#define echoPin 33

#define SDAPin 21
#define SCLPin 22

#define servoPin 26

#define buzzerPin 32
#define LEDPin 4

#define SEALEVELPRESSURE_HPA (1013.25)

#define MPU_ADDRESS 0x68  // Use 0x69 if the AD0 pin is wired to 3.3V
#define SEND_INTERVAL_MS 50
#define COMMAND_TIMEOUT_MS 500  // stop if the dashboard goes quiet

Adafruit_BME280 bme;
Adafruit_MPU6050 mpu;

float temp = 22;
float humidity = 10;
float pressure = 0;

// MPU-6050 readings
float accelX = 0, accelY = 0, accelZ = 0;  // m/s^2
float gyroX = 0, gyroY = 0, gyroZ = 0;     // rad/s
bool mpuFound = false;                     // sensor initialised successfully
bool mpuOK = false;                        // latest reading is valid

uint8_t previousAngle = 16;
uint8_t scanAngle = 15;

bool direction = 1;
bool buzz = false;
bool LED = false;

unsigned long lastSendTime = 0;
unsigned long lastCommandTime = 0;

NimBLECharacteristic* sensorCharacteristic;  // Doesnt require its own callback class
NimBLECharacteristic* carCharacteristic;

void toggleMotor(uint8_t forward, uint8_t backward, bool v) {
  if (v) {
    digitalWrite(forward, HIGH);
    digitalWrite(backward, LOW);
  } else {
    digitalWrite(forward, LOW);
    digitalWrite(backward, HIGH);
  }
}

void moveCar(bool l, bool r) {
  toggleMotor(LF, LB, l);
  toggleMotor(RF, RB, r);
}

void stopCar() {
  digitalWrite(LF, LOW);
  digitalWrite(LB, LOW);
  digitalWrite(RF, LOW);
  digitalWrite(RB, LOW);
}

class CarCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* pCharacteristic,
               NimBLEConnInfo& connInfo) override {

    std::string command = pCharacteristic->getValue();

    // Serial.println(value.c_str());

    switch (command[0]) {
      case 'F':
        moveCar(1, 1);
        Serial.println("Making some movement");
        break;
      case 'B':
        moveCar(0, 0);
        Serial.println("Making some movement");
        break;
      case 'L':
        moveCar(0, 1);
        Serial.println("Making some movement");
        break;
      case 'R':
        moveCar(1, 0);
        Serial.println("Making some movement");
        break;
      case 'H':
        buzz = HIGH;
        break;
      case 'h':
        buzz = LOW;
        break;
      case 'O':
        LED = HIGH;
        break;
      case 'o':
        LED = LOW;
        break;
      case 'S':
        stopCar();
        break;
      default:
        break;  // ignore anything else
    }
  }
};

int calculateDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 25000);

  return duration * 0.034 / 2;
}

void setupMPU() {
  mpuFound = mpu.begin(MPU_ADDRESS, &Wire);

  if (!mpuFound) {
    Serial.println("MPU6050 not found!");
    return;  // The rest of the car keeps working
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
}

void readMPU() {
  mpuOK = false;

  if (!mpuFound) {
    return;
  }

  // Check that the sensor still answers on the I2C bus
  Wire.beginTransmission(MPU_ADDRESS);
  if (Wire.endTransmission() != 0) {
    return;
  }

  sensors_event_t accelEvent, gyroEvent, mpuTempEvent;
  if (!mpu.getEvent(&accelEvent, &gyroEvent, &mpuTempEvent)) {
    return;
  }

  accelX = accelEvent.acceleration.x;
  accelY = accelEvent.acceleration.y;
  accelZ = accelEvent.acceleration.z;

  gyroX = gyroEvent.gyro.x;
  gyroY = gyroEvent.gyro.y;
  gyroZ = gyroEvent.gyro.z;

  mpuOK = true;
}

// JSON has no "nan" or "inf", so send null instead
String jsonNumber(float value) {
  return isfinite(value) ? String(value) : String("null");
}

void sendInfo() {
  // if (!serialBLE.hasClient()) {
  //   return;
  // }

  String json = "{";
  json += "\"t\":" + String(millis()) + ",";
  json += "\"angle\":" + String(scanAngle) + ",";
  json += "\"distance\":" + String(distance) + ",";
  json += "\"temperature\":" + jsonNumber(temp) + ",";
  json += "\"humidity\":" + jsonNumber(humidity) + ",";
  json += "\"pressure\":" + jsonNumber(pressure / 100.0) + ",";
  json += "\"mpu_ok\":" + String(mpuOK ? "true" : "false") + ",";
  json += "\"ax\":" + (mpuOK ? jsonNumber(accelX) : String("null")) + ",";
  json += "\"ay\":" + (mpuOK ? jsonNumber(accelY) : String("null")) + ",";
  json += "\"az\":" + (mpuOK ? jsonNumber(accelZ) : String("null")) + ",";
  json += "\"gx\":" + (mpuOK ? jsonNumber(gyroX) : String("null")) + ",";
  json += "\"gy\":" + (mpuOK ? jsonNumber(gyroY) : String("null")) + ",";
  json += "\"gz\":" + (mpuOK ? jsonNumber(gyroZ) : String("null"));
  json += "}";

  sensorCharacteristic->setValue(json);
  sensorCharacteristic->notify();

  // Serial.println(json);
}

void controlMicellenaous() {
  digitalWrite(buzzerPin, buzz ? HIGH : LOW);
  digitalWrite(LEDPin, LED ? HIGH : LOW);
}

void setupBLE() {

  NimBLEDevice::init("ESP32-Car");

  NimBLEServer* server = NimBLEDevice::createServer();

  NimBLEService* service =
    server->createService(SERVICE_UUID);

  carCharacteristic =
    service->createCharacteristic(
      CAR_CHARACTERISTIC_UUID,
      NIMBLE_PROPERTY::WRITE);

  carCharacteristic->setCallbacks(new CarCallbacks());

  sensorCharacteristic =
    service->createCharacteristic(
      SENSOR_CHARACTERISTIC_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

  service->start();

  NimBLEAdvertising* advertising =
    NimBLEDevice::getAdvertising();

  advertising->addServiceUUID(SERVICE_UUID);
  advertising->start();
}

void setup() {
  Serial.begin(115200);
  // serialBLE.begin("Sentinal Car");
  setupBLE();

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(RB, OUTPUT);
  pinMode(RF, OUTPUT);
  pinMode(LB, OUTPUT);
  pinMode(LF, OUTPUT);
  stopCar();

  pinMode(buzzerPin, OUTPUT);
  pinMode(LEDPin, OUTPUT);

  myservo.setPeriodHertz(50);
  myservo.attach(servoPin);

  Wire.begin(SDAPin, SCLPin);  // SDA, SCL

  setupMPU();

  // Initialize sensor
  if (!bme.begin(0x76, &Wire)) {
    if (!bme.begin(0x77, &Wire)) {
      Serial.println("BME280 not found!");
      // while (1)
      //   delay(10);
    }
  }
}

void loop() {
  // readCommands();

  myservo.write(scanAngle);
  delay(15);
  distance = calculateDistance();

  digitalWrite(RF, HIGH);

  temp = bme.readTemperature();
  humidity = bme.readHumidity();
  pressure = bme.readPressure();

  readMPU();

  // Send before changing scanAngle, so angle and distance match
  if (millis() - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = millis();
    sendInfo();
  }

  scanAngle += direction ? 1 : -1;

  if (scanAngle >= 165 || scanAngle <= 15) {
    direction = !direction;
  }
  // moveCar(0, 1);

  controlMicellenaous();
}
