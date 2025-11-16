#include <ACS712.h>
#include <SimpleKalmanFilter.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4); 
ACS712 sensor(ACS712_05B, A1);
SimpleKalmanFilter currentFilter(5, 5, 0.01); // Bộ lọc Kalman cho dòng điện
SimpleKalmanFilter voltageFilter(5, 5, 0.01); // Bộ lọc Kalman cho điện áp
SimpleKalmanFilter tempFilter(5, 5, 0.01);    // Bộ lọc Kalman cho nhiệt độ

const int outputPin = 12;
const int sensorPin = A0;
const int tempPin = A2;
unsigned long previousMillis = 0;
const unsigned long interval = 5000;

float readCurrent();
float readVoltage();
float readTemperature();

void setup() {
  Serial.begin(9600);
  lcd.init();
  lcd.backlight();

  pinMode(outputPin, OUTPUT);
  pinMode(sensorPin, INPUT);
  pinMode(tempPin, INPUT);

  sensor.calibrate(); // Hiệu chỉnh cảm biến ACS712
}

void loop() {
  float I_TB = readCurrent();      // Đọc dòng điện trung bình
  float actualVoltage_TB = readVoltage(); // Đọc điện áp trung bình
  float temp = readTemperature(); // Đọc nhiệt độ trung bình

  // Điều khiển tín hiệu cảnh báo
  digitalWrite(outputPin, (actualVoltage_TB < 13) ? HIGH : LOW);

  // Hiển thị giá trị lên LCD
  lcd.setCursor(0, 0);
  lcd.print("Dien ap: ");
  lcd.print(actualVoltage_TB, 2);
  lcd.print("V");

  lcd.setCursor(0, 1);
  lcd.print("Tien do sac: ");
  float tylesac = (actualVoltage_TB - 10.5) / 2.1;
  lcd.print(constrain(tylesac * 100, 0, 100), 0);
  lcd.print("%");

  lcd.setCursor(0, 2);
  lcd.print("Dong sac: ");
  lcd.print(abs(I_TB), 2);
  lcd.print("A");

  lcd.setCursor(0, 3);
  lcd.print("Nhiet do: ");
  lcd.print(temp, 1);
  lcd.print("C");

  // In giá trị ra Serial mỗi 5 giây
  if (millis() - previousMillis >= interval) {
    previousMillis = millis();
    Serial.print("Current: ");
    Serial.print(abs(I_TB), 2);
    Serial.print(" A, Voltage: ");
    Serial.print(actualVoltage_TB, 2);
    Serial.print(" V, Temp: ");
    Serial.print(temp, 1);
    Serial.println(" C");
  }
}

// Hàm đọc dòng điện trung bình
float readCurrent() {
  float tong = 0;
  for (int i = 0; i < 10; i++) {
    float current = sensor.getCurrentDC();
    tong += currentFilter.updateEstimate(current);
  }
  return tong / 10;
}

// Hàm đọc điện áp trung bình
float readVoltage() {
  float tong = 0;
  for (int i = 0; i < 10; i++) {
    float sensorValue = analogRead(sensorPin);
    float filteredValue = voltageFilter.updateEstimate(sensorValue);
    float voltage = filteredValue * (5.0 / 1024.0); 
    tong += voltage * (25.0 / 5.0); 
  }
  return tong / 10 -1.6 ; // Trừ giá trị bù
}

// Hàm đọc nhiệt độ trung bình
float readTemperature() {
  float tong = 0;
  for (int i = 0; i < 10; i++) {
    int reading = analogRead(tempPin);
    float filteredReading = tempFilter.updateEstimate(reading);
    float voltage = filteredReading * 5.0 / 1024.0;
    tong += voltage * 100; // Chuyển đổi thành độ C
  }
  return tong / 10;
}
