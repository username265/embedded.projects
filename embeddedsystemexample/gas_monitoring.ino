#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// I2C LCD configuration
LiquidCrystal_I2C lcd(0x20, 16, 2);

// Pin configuration
const int segPins[7] = {2, 3, 4, 5, 6, 7, 8};

const int tensCom = 9;
const int onesCom = 10;

const int fanPin = 11;

const int ledR = 12;
const int ledG = 13;
const int ledB = A1;

const int gasPin = A0;

// 7-segment digit table
const byte digits[10][7] = {
    {1,1,1,1,1,1,0}, // 0
    {0,1,1,0,0,0,0}, // 1
    {1,1,0,1,1,0,1}, // 2
    {1,1,1,1,0,0,1}, // 3
    {0,1,1,0,0,1,1}, // 4
    {1,0,1,1,0,1,1}, // 5
    {1,0,1,1,1,1,1}, // 6
    {1,1,1,0,0,0,0}, // 7
    {1,1,1,1,1,1,1}, // 8
    {1,1,1,1,0,1,1}  // 9
};

int gasPercent = 0;
int rawAdc = 0;

unsigned long lastUpdateMs = 0;

// RGB LED control
void setRGB(bool r, bool g, bool b) {
    digitalWrite(ledR, r);
    digitalWrite(ledG, g);
    digitalWrite(ledB, b);
}

// Write 7-segment pattern
void writeSegments(int n) {
    for (int i = 0; i < 7; i++) {
        digitalWrite(segPins[i], digits[n][i]);
    }
}

// Dual 7-segment multiplexing
void refreshDisplay(int val) {
    int tens = val / 10;
    int ones = val % 10;

    // Tens digit
    digitalWrite(tensCom, HIGH);
    digitalWrite(onesCom, HIGH);

    writeSegments(tens);
    digitalWrite(tensCom, LOW);

    delay(5);

    // Ones digit
    digitalWrite(tensCom, HIGH);
    digitalWrite(onesCom, HIGH);

    writeSegments(ones);
    digitalWrite(onesCom, LOW);

    delay(5);

    // Disable both digits
    digitalWrite(tensCom, HIGH);
    digitalWrite(onesCom, HIGH);
}

void setup() {
    for (int i = 0; i < 7; i++) {
        pinMode(segPins[i], OUTPUT);
    }

    pinMode(tensCom, OUTPUT);
    pinMode(onesCom, OUTPUT);

    digitalWrite(tensCom, HIGH);
    digitalWrite(onesCom, HIGH);

    pinMode(fanPin, OUTPUT);

    pinMode(ledR, OUTPUT);
    pinMode(ledG, OUTPUT);
    pinMode(ledB, OUTPUT);

    pinMode(gasPin, INPUT);

    analogWrite(fanPin, 0);
    setRGB(LOW, HIGH, LOW);

    Serial.begin(9600);

    // LCD initialization
    lcd.init();
    lcd.backlight();

    lcd.setCursor(0, 0);
    lcd.print("SMART GAS SYSTEM");

    lcd.setCursor(0, 1);
    lcd.print("Initializing...");

    delay(800);
    lcd.clear();
}

void loop() {
    // Update sensor and LCD every 250 ms
    if (millis() - lastUpdateMs >= 250) {
        lastUpdateMs = millis();

        rawAdc = analogRead(gasPin);

        gasPercent = map(
            constrain(rawAdc, 480, 815),
            480, 815, 0, 99
        );

        const char* fanTxt;
        const char* statTxt;

        // SAFE: 0-39%
        if (gasPercent < 40) {
            setRGB(LOW, HIGH, LOW);
            analogWrite(fanPin, 0);

            fanTxt = "OFF";
            statTxt = "SAFE";
        }
        // WARNING: 40-69%
        else if (gasPercent < 70) {
            setRGB(HIGH, HIGH, LOW);
            analogWrite(fanPin, 150);

            fanTxt = "MED";
            statTxt = "WARN";
        }
        // DANGER: 70-99%
        else {
            setRGB(HIGH, LOW, LOW);
            analogWrite(fanPin, 255);

            fanTxt = "MAX";
            statTxt = "DANGER";
        }

        // LCD output
        char line1[17];
        char line2[17];

        snprintf(
            line1, sizeof(line1),
            "GAS:%02d%% ADC:%4d",
            gasPercent, rawAdc
        );

        snprintf(
            line2, sizeof(line2),
            "FAN: %-3s %-7s",
            fanTxt, statTxt
        );

        lcd.setCursor(0, 0);
        lcd.print(line1);

        lcd.setCursor(0, 1);
        lcd.print(line2);

        // Serial monitoring
        Serial.print("ADC: ");
        Serial.print(rawAdc);

        Serial.print(" | Gas: ");
        Serial.print(gasPercent);
        Serial.print("%");

        Serial.print(" | Fan: ");
        Serial.print(fanTxt);

        Serial.print(" | Status: ");
        Serial.println(statTxt);
    }

    // Continuous 7-segment refresh
    refreshDisplay(gasPercent);
}
