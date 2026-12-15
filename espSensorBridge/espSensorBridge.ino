#define LIDAR_RX 18
#define LIDAR_TX 17

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <math.h>

Adafruit_BNO08x bno08x(10);
sh2_SensorValue_t sensorValue;

struct LidarState
{
  uint8_t point[5];
  uint8_t sample[5];
  unsigned long sampleTimeUs;
  bool haveSample;
  size_t pointBytes;
  size_t matched;
  unsigned long received;
};

void setup()
{
  Serial.begin(115200);
  Serial1.begin(460800, SERIAL_8N1, LIDAR_RX, LIDAR_TX);

  Serial1.write(0xA5);
  Serial1.write(0x25);
  delay(100);

  pinMode(5, INPUT_PULLUP);

  Wire.begin(8, 9);

  if (!bno08x.begin_I2C(0x4A, &Wire))
  {
    Serial.println("Failed to initialize BNO085");
    while (1)
    {
      delay(10);
    }
  }

  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 50000);
}

void loop()
{
  serviceLidar();
  serviceImu();
}

void serviceImu()
{
  if (bno08x.wasReset())
  {
    Serial.println("IMU Reset. Restarting stream...");
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 50000);
  }

  if (bno08x.getSensorEvent(&sensorValue))
  {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR)
    {
      const unsigned long timeUs = micros();
      Serial.print("IMU,");
      Serial.print(timeUs);
      Serial.print(",");
      Serial.print(sensorValue.un.gameRotationVector.i, 6);
      Serial.print(",");
      Serial.print(sensorValue.un.gameRotationVector.j, 6);
      Serial.print(",");
      Serial.print(sensorValue.un.gameRotationVector.k, 6);
      Serial.print(",");
      Serial.println(sensorValue.un.gameRotationVector.real, 6);
    }
  }
}

void serviceLidar()
{
  static bool scanning = false;
  static LidarState state{};
  static unsigned long lastSummary = 0;

  const unsigned long now = millis();
  if (scanButtonPressed(now))
  {
    scanning = !scanning;
    if (scanning)
    {
      state.pointBytes = 0;
      state.matched = 0;
      state.haveSample = false;
    }
    Serial1.write(0xA5);
    Serial1.write(scanning ? 0x20 : 0x25);
    Serial.println(scanning ? "scan requested" : "stop requested");
  }

  readLidarBatch(scanning, state);

  if (now - lastSummary >= 1000)
  {
    printLidarSummary(state.received, state.haveSample, state.sample, state.sampleTimeUs);
    state.received = 0;
    lastSummary = now;
    state.haveSample = false;
  }
}

void readLidarBatch(bool scanning, LidarState &state)
{
  constexpr uint8_t scanDescriptor[] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};

  for (int i = 0; i < 64 && Serial1.available() > 0; ++i)
  {
    uint8_t b = Serial1.read();
    ++state.received;

    if (scanning && state.matched < sizeof(scanDescriptor))
    {
      if (b == scanDescriptor[state.matched])
      {
        ++state.matched;
        if (state.matched == sizeof(scanDescriptor))
        {
          Serial.println("descriptor found");
        }
      }
      else
      {
        state.matched = (b == scanDescriptor[0]) ? 1 : 0;
      }
    }
    else if (scanning)
    {
      state.point[state.pointBytes] = b;
      ++state.pointBytes;

      if (state.pointBytes == sizeof(state.point))
      {
        const uint8_t rotationFlags = state.point[0] & 0x03;
        const bool rotationOk = (rotationFlags == 1 || rotationFlags == 2);
        const bool angleCheckOk = (state.point[1] & 0x01) == 1;
        const uint16_t packedAngle = (uint16_t(state.point[2]) << 8) | state.point[1];
        const uint16_t angleCounts = packedAngle >> 1;
        const bool angleInRange = angleCounts < 360u * 64u;

        if (rotationOk && angleCheckOk && angleInRange)
        {
          memcpy(state.sample, state.point, sizeof(state.sample));
          state.sampleTimeUs = micros();
          state.haveSample = true;
          state.pointBytes = 0;
        }
        else
        {
          memmove(state.point, state.point + 1, sizeof(state.point) - 1);
          state.pointBytes = sizeof(state.point) - 1;
        }
      }
    }
  }
}

bool scanButtonPressed(unsigned long now)
{
  static int lastReading = HIGH;
  static int stableState = HIGH;
  static unsigned long changedAt = 0;
  const int reading = digitalRead(5);

  if (reading != lastReading)
  {
    lastReading = reading;
    changedAt = now;
  }

  if (reading != stableState && now - changedAt >= 30)
  {
    stableState = reading;
    return stableState == LOW;
  }
  return false;
}

void printLidarSummary(unsigned long received, bool haveSample,
                       const uint8_t sample[5], unsigned long sampleTimeUs)
{
  Serial.print("RX bytes this interval: ");
  Serial.println(received);

  if (haveSample)
  {
    const uint16_t distanceTicks = (uint16_t(sample[4]) << 8) | sample[3]; // * by 256, logic OR the lower byte
    const float distanceCm = distanceTicks / 4.0f / 10;

    const uint16_t packedAngle = (uint16_t(sample[2]) << 8) | sample[1];
    const float angleDegrees = (packedAngle >> 1) / 64.0f;

    Serial.print("LIDAR,");
    Serial.print(sampleTimeUs);
    Serial.print(",");
    Serial.print(angleDegrees, 3);
    Serial.print(",");
    Serial.println(distanceCm, 2);
  }
}
