#include <Servo.h>

// Pin configuration
const int trigPin = 10;
const int echoPin = 11;

const int greenLed = 4;
const int redLed = 5;
const int buzzerPin = 6;
const int servoPin = 9;

Servo gate;

// FSM states
enum ParkingState {
    CLEAR,
    APPROACH,
    STOP,
    OPEN_GATE
};

ParkingState state = CLEAR;

// Distance and timing thresholds
const long STOP_DISTANCE = 25;
const long CLEAR_DISTANCE = 50;

const unsigned long STOP_HOLD_MS = 2000;
unsigned long stopStartMs = 0;

void setup() {
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);

    pinMode(greenLed, OUTPUT);
    pinMode(redLed, OUTPUT);
    pinMode(buzzerPin, OUTPUT);

    gate.attach(servoPin);
    gate.write(0);

    Serial.begin(9600);
}

// Measure ultrasonic distance
long distanceCm() {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);

    digitalWrite(trigPin, LOW);

    const long dur = pulseIn(echoPin, HIGH, 30000);

    return dur == 0 ? 999 : dur / 58;
}

// Update FSM state
void updateState(long cm) {
    if (cm == 999) {
        state = CLEAR;
        stopStartMs = 0;
        return;
    }

    if (state == OPEN_GATE) {
        if (cm > CLEAR_DISTANCE) {
            state = CLEAR;
            stopStartMs = 0;
        }
        return;
    }

    if (cm > CLEAR_DISTANCE) {
        state = CLEAR;
        stopStartMs = 0;
    }
    else if (cm > STOP_DISTANCE) {
        state = APPROACH;
        stopStartMs = 0;
    }
    else {
        if (state != STOP) {
            state = STOP;
            stopStartMs = millis();
        }

        if (millis() - stopStartMs >= STOP_HOLD_MS) {
            state = OPEN_GATE;
        }
    }
}

// Control output devices
void setOutputs() {
    digitalWrite(greenLed,
                 state == CLEAR || state == OPEN_GATE);

    digitalWrite(redLed,
                 state == APPROACH || state == STOP);

    gate.write(state == OPEN_GATE ? 90 : 0);

    if (state == STOP) {
        tone(buzzerPin, 1400, 100);
    }
    else {
        noTone(buzzerPin);
    }
}

// Return current state name
const char* stateName() {
    switch (state) {
        case CLEAR:     return "CLEAR";
        case APPROACH:  return "APPROACH";
        case STOP:      return "STOP";
        case OPEN_GATE: return "OPEN_GATE";
    }

    return "UNKNOWN";
}

void loop() {
    long cm = distanceCm();

    updateState(cm);
    setOutputs();

    Serial.print("cm=");
    Serial.print(cm);

    Serial.print(" | State=");
    Serial.println(stateName());

    delay(100);
}
