#include <LiquidCrystal.h>

// LCD pin configuration: RS, E, DB4, DB5, DB6, DB7
LiquidCrystal lcd(12, 11, 5, 4, 3, 2);

const int trig = 9;
const int echo = 8;
const int buz = 7;

void setup() {
    lcd.begin(16, 2);

    pinMode(trig, OUTPUT);
    pinMode(echo, INPUT);
    pinMode(buz, OUTPUT);
}

void loop() {
    // Generate ultrasonic trigger pulse
    digitalWrite(trig, LOW);
    delayMicroseconds(2);

    digitalWrite(trig, HIGH);
    delayMicroseconds(10);

    digitalWrite(trig, LOW);

    // Measure distance
    unsigned long duration = pulseIn(echo, HIGH, 30000);
    int distance = duration / 58;

    // Display distance
    lcd.setCursor(0, 0);
    lcd.print("                ");
    lcd.setCursor(0, 0);

    if (duration == 0) {
        lcd.print("Dist: --- cm");
    }
    else {
        lcd.print("Dist: ");
        lcd.print(distance);
        lcd.print(" cm");
    }

    // Display status and control buzzer
    lcd.setCursor(0, 1);

    if (duration == 0) {
        lcd.print("STATUS: NO ECHO ");
        noTone(buz);
    }
    else if (distance < 15) {
        lcd.print("STATUS: DANGER! ");
        tone(buz, 1500, 100);
    }
    else {
        lcd.print("STATUS: SAFE    ");
        noTone(buz);
    }

    delay(150);
}
