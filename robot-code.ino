#include <Wire.h>

const int MPU = 0x68;  // MPU6050 I2C address

int16_t AcX, AcY, AcZ;
int16_t GyX, GyY, GyZ;

void setup() {
  Serial.begin(9600);
  Wire.begin();

  // Wake up MPU6050
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);  // Power management register
  Wire.write(0);     // Wake up sensor
  Wire.endTransmission(true);

  Serial.println("MPU6050 Ready");
}

void loop() {

  Wire.beginTransmission(MPU);
  Wire.write(0x3B);  // Start reading at ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);

  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();
  AcZ = Wire.read() << 8 | Wire.read();


  float ax = AcX / 16384.0;
  float ay = AcY / 16384.0;
  float az = AcZ / 16384.0;

  float gx = GyX / 131.0;
  float gy = GyY / 131.0;
  float gz = GyZ / 131.0;

  Wire.read(); // temperature high byte
  Wire.read(); // temperature low byte

  GyX = Wire.read() << 8 | Wire.read();
  GyY = Wire.read() << 8 | Wire.read();
  GyZ = Wire.read() << 8 | Wire.read();

  Serial.print("Accel (g): ");
Serial.print(ax);
Serial.print(", ");
Serial.print(ay);
Serial.print(", ");
Serial.println(az);

Serial.print("Gyro (deg/s): ");
Serial.print(gx);
Serial.print(", ");
Serial.print(gy);
Serial.print(", ");
Serial.println(gz);
Serial.println();
  delay(1000);
}