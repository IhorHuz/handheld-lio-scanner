#define LIDAR_RX 18
#define LIDAR_TX 17

void setup() {
  Serial.begin(115200);
  Serial1.begin(460800, SERIAL_8N1, LIDAR_RX, LIDAR_TX);

  Serial1.write(0xA5);
  Serial1.write(0x25);
  delay(100);

  pinMode(5, INPUT_PULLUP);
}

void loop() {
  static int lastReading = HIGH;
  static int stableState = HIGH;
  static bool scanning = false;
  static unsigned long changedAt = 0;

  static uint8_t point[5];
  static size_t pointBytes = 0;
  static size_t matched = 0;
  static unsigned long received = 0;
  static unsigned long lastSummary = 0;

  constexpr uint8_t scanDescriptor[] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};

  const int reading = digitalRead(5);
  const unsigned long now = millis();

  if (reading != lastReading) {
    lastReading = reading;
    changedAt = now;
  }

  // pressed = low
  if (reading != stableState && now - changedAt >= 30) {
    stableState = reading;
    if (stableState == LOW) {
      scanning = !scanning;
      if (scanning) {
        pointBytes = 0;
        matched = 0;
      }
      Serial1.write(0xA5);
      Serial1.write(scanning ? 0x20 : 0x25);
      Serial.println(scanning ? "scan requested" : "stop requested");
    }
  }

  for (int i = 0; i < 64 && Serial1.available() > 0; ++i) {
    uint8_t b = Serial1.read();
    ++received;

    if (scanning && matched < sizeof(scanDescriptor)) {
      if (b == scanDescriptor[matched]) {
        ++matched;
        if (matched == sizeof(scanDescriptor)) {
          Serial.println("descriptor found");
        }
      } else {
        matched = (b == scanDescriptor[0]) ? 1 : 0;
      }
    } else if (scanning) {
      point[pointBytes] = b;
      ++pointBytes;

      if (pointBytes == sizeof(point)) {
        for (size_t j = 0; j < sizeof(point); ++j) {
          if (j > 0) Serial.print(' ');
          if (point[j] < 0x10) Serial.print('0');
          Serial.print(point[j], HEX);
        }
        Serial.println();
        pointBytes = 0;
      }
    }
  }

  if (now - lastSummary >= 1000) {
    Serial.print("RX bytes this interval: ");
    Serial.println(received);
    received = 0;
    lastSummary = now;
  }
}
