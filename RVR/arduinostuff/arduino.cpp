#include <SPI.h>
#include <RF24.h>

RF24 radio(9, 10); // CE, CSN pins
const byte address[6] = "00001";

int servoPos = 0;   // Start at 0°
bool toggle = false; // Track toggle state

void setup() {
  Serial.begin(9600);
  Serial.println("=== nRF24L01 Transmitter: Toggle Test ===");
  Serial.println("Type 't' + Enter to toggle servo between 0 and 90 degrees.");

  radio.begin();
  radio.openWritingPipe(address);
  radio.setPALevel(RF24_PA_LOW);
  radio.stopListening();
}

void loop() {
  if (Serial.available() > 0) {
    char c = Serial.read();

    // Only toggle if user types 't' or 'T'
    if (c == 't' || c == 'T') {
      toggle = !toggle;
      servoPos = toggle ? 90 : 0;

      // Send angle to receiver
      radio.write(&servoPos, sizeof(servoPos));

      Serial.print("✅ Sent angle: ");
      Serial.println(servoPos);
    }

    // Clear any extra characters like newline
    while (Serial.available() > 0) {
      Serial.read();
    }
  }
}
