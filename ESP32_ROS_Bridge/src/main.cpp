#include <Arduino.h>
#include "bridge.h"

HardwareSerial hover(2);
automo::Bridge *bridge;

void setup() {
    static automo::Bridge supervisor(esp_random());
    bridge = &supervisor;
    Serial.setRxBufferSize(512);
    Serial.begin(115200);  // USB UART is binary only, no debug logging.
    hover.setRxBufferSize(512);
    hover.begin(115200, SERIAL_8N1, 16, 17);
}

void loop() {
    static uint32_t last = 0;
    const uint32_t now = millis();
    bridge->expire(now);
    // Bound work even if either UART is continuously noisy.
    for (int n = 0; n < 256 && hover.available(); ++n)
        bridge->boardByte(hover.read(), now);
    for (int n = 0; n < 128 && Serial.available(); ++n)
        bridge->hostByte(Serial.read(), now);
    if (now - last >= automo::periodMs) {
        last = now;
        auto cmd = bridge->command(now);
        hover.write(reinterpret_cast<const uint8_t *>(&cmd), sizeof(cmd));
        if (Serial.availableForWrite() >= int(sizeof(automo::Status))) {
            auto msg = bridge->report(now);
            Serial.write(reinterpret_cast<const uint8_t *>(&msg), sizeof(msg));
        }
    }
    delay(1);
}
