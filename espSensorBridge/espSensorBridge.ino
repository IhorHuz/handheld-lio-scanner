#define LIDAR_RX 18
#define LIDAR_TX 17

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <math.h>

Adafruit_BNO08x bno08x(10);
sh2_SensorValue_t sensorValue;

void setup() {
  Serial.begin(115200);
  delay(2000); 

  Wire.begin(8, 9);
  // Serial1.begin(460800, SERIAL_8N1, LIDAR_RX, LIDAR_TX);

  // Serial1.write(0xA5);
  // Serial1.write(0x20);

  if (!bno08x.begin_I2C(0x4A, &Wire)) {
    Serial.println("Failed to initialize BNO085");
    while (1) { delay(10); } 
  }
  
  Serial.println("BNO085 Initialized successfully");
  
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 50000);
}

void loop() {
  while (Serial1.available()) {
    Serial1.read();
  }

  if (bno08x.wasReset()){
    Serial.println("IMU Reset. Restarting stream...");
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 50000);
  }
  
  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      Serial.print("X: "); Serial.print(sensorValue.un.gameRotationVector.i, 2);
      Serial.print(" \tY: "); Serial.print(sensorValue.un.gameRotationVector.j, 2);
      Serial.print(" \tZ: "); Serial.print(sensorValue.un.gameRotationVector.k, 2);
      Serial.print(" \tW: "); Serial.println(sensorValue.un.gameRotationVector.real, 2);
    }
  }
}