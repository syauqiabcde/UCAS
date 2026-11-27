/*
 * Simple relay test for Arduino Due
 * Pin D4 drives the relay module.
 *
 * On boot it blinks the relay once per second so you can hear the click
 * and watch the module's indicator LED.
 *
 * You can also send single characters over Serial Monitor (115200 baud):
 *   o  ->  pin HIGH  (relay energized)
 *   c  ->  pin LOW   (relay de-energized)
 *   t  ->  toggle
 *
 * If your relay module is active-LOW (common for cheap 5V relay boards),
 * flip ON_LEVEL and OFF_LEVEL below.
 */

#define RELAY_PIN   4
#define ON_LEVEL    HIGH
#define OFF_LEVEL   LOW

bool relayOn = false;

void writeRelay(bool on) {
    digitalWrite(RELAY_PIN, on ? ON_LEVEL : OFF_LEVEL);
    relayOn = on;
    Serial.print("Relay = ");
    Serial.println(on ? "ON (pin HIGH)" : "OFF (pin LOW)");
}

void setup() {
    Serial.begin(115200);
    pinMode(RELAY_PIN, OUTPUT);
    writeRelay(false);          // start OFF
    Serial.println("Relay test ready. Commands: o / c / t");
}

unsigned long lastBlink = 0;
const unsigned long BLINK_MS = 1000;

void loop() {
    // Auto-blink every BLINK_MS so you can see/hear it even without commands.
    if (millis() - lastBlink >= BLINK_MS) {
        lastBlink = millis();
        writeRelay(!relayOn);
    }

    // Handle serial commands
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'o') writeRelay(true);
        else if (c == 'c') writeRelay(false);
        else if (c == 't') writeRelay(!relayOn);
    }
}
