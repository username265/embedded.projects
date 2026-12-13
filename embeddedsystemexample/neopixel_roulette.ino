#include <Adafruit_NeoPixel.h>

const int LED_COUNT = 12;
const int btn = 2;
const int buz = 8;

Adafruit_NeoPixel strip(
    LED_COUNT, 6, NEO_GRB + NEO_KHZ800
);

void setup() {
    pinMode(btn, INPUT_PULLUP);
    pinMode(buz, OUTPUT);

    strip.begin();
    strip.setBrightness(80);
    strip.show();
}

void loop() {
    if (digitalRead(btn) == LOW) {
        // Button debounce
        delay(20);

        if (digitalRead(btn) == HIGH) {
            return;
        }

        // Initialize random seed
        randomSeed(micros());

        int steps = random(LED_COUNT * 2, LED_COUNT * 4);
        int waitTime = 30;
        int pos = 0;

        // Rotate LEDs with gradual deceleration
        for (int i = 0; i < steps; i++) {
            pos = i % LED_COUNT;

            strip.clear();
            strip.setPixelColor(pos, strip.Color(0, 255, 180));
            strip.show();

            tone(buz, 1200, 15);
            delay(waitTime);

            waitTime += 8;
        }

        // Highlight winning position
        strip.setPixelColor(pos, strip.Color(255, 20, 0));
        strip.show();

        // Winning sound
        tone(buz, 2000, 400);
        delay(400);

        // Wait for button release
        while (digitalRead(btn) == LOW) {
            delay(10);
        }

        delay(20);
    }
}
