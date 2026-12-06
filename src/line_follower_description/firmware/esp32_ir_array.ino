// Firmware ESP32 untuk 5 sensor IR (1 = garis hitam, 0 = putih)
const int IR_PINS[5] = {32, 33, 25, 26, 27};

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) {
    pinMode(IR_PINS[i], INPUT);
  }
}

void loop() {
  for (int i = 0; i < 5; i++) {
    int val = digitalRead(IR_PINS[i]);
    Serial.print(val);
    if (i < 4) Serial.print(",");
  }
  Serial.println();
  delay(20);
}
