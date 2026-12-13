#include <Keypad.h>
#include <Servo.h>
#include <Wire.h>
#include <Adafruit_LiquidCrystal.h>

// Keypad configuration
const byte ROWS = 4;
const byte COLS = 4;

char keys[ROWS][COLS] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
};

byte rowPins[ROWS] = {9, 8, 7, 6};
byte colPins[COLS] = {5, 4, 3, 2};

Keypad keypad = Keypad(
    makeKeymap(keys), rowPins, colPins, ROWS, COLS
);

// Servo and LCD configuration
Servo doorServo;
Adafruit_LiquidCrystal lcd(0);

// GPIO configuration
const int SERVO_PIN = 10;
const int GREEN_LED = 11;
const int RED_LED = 12;

// Password configuration
const String PASSWORD = "1234";
String inputCode = "";

// Function declarations
void resetPrompt();
void verifyPassword();

void setup() {
    Serial.begin(9600);

    pinMode(GREEN_LED, OUTPUT);
    pinMode(RED_LED, OUTPUT);

    doorServo.attach(SERVO_PIN);
    doorServo.write(0);

    digitalWrite(GREEN_LED, LOW);
    digitalWrite(RED_LED, HIGH);

    lcd.begin(16, 2);

    resetPrompt();
}

void loop() {
    char key = keypad.getKey();

    if (key == NO_KEY) {
        return;
    }

    // Reset password input
    if (key == '*') {
        resetPrompt();
    }
    // Verify password
    else if (key == '#') {
        verifyPassword();
    }
    // Accept up to four digits
    else if (key >= '0' && key <= '9') {
        if (inputCode.length() < 4) {
            inputCode += key;

            lcd.setCursor(inputCode.length() - 1, 1);
            lcd.print('*');
        }
    }
}

void verifyPassword() {
    lcd.clear();

    if (inputCode == PASSWORD) {
        // Authentication successful
        lcd.print("ACCESS GRANTED");

        digitalWrite(RED_LED, LOW);
        digitalWrite(GREEN_LED, HIGH);

        // Unlock door
        doorServo.write(90);
        delay(3000);

        // Automatically lock door
        doorServo.write(0);

        digitalWrite(GREEN_LED, LOW);
        digitalWrite(RED_LED, HIGH);
    }
    else {
        // Authentication failed
        lcd.print("WRONG PASSWORD");

        // Blink red LED three times
        for (int i = 0; i < 3; i++) {
            digitalWrite(RED_LED, LOW);
            delay(200);

            digitalWrite(RED_LED, HIGH);
            delay(200);
        }
    }

    resetPrompt();
}

void resetPrompt() {
    inputCode = "";

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("ENTER PASSWORD:");
    lcd.setCursor(0, 1);
}
