// Sensor pins
const int ldrPin = A0;
const int tmpPin = A1;

// Output pins
const int greenLed = 4;
const int redLed = 5;
const int buzzerPin = 6;

// Thresholds
const int DARK_THRESHOLD = 350;
const float HEAT_THRESHOLD = 30.0;

// FSM states
enum State {
    NORMAL,
    NIGHT_MODE,
    HEAT_ALERT,
    SENSOR_FAULT
};

State state = NORMAL;

void setup() {
    pinMode(greenLed, OUTPUT);
    pinMode(redLed, OUTPUT);
    pinMode(buzzerPin, OUTPUT);

    Serial.begin(9600);
}

void loop() {
    // Read sensor data
    int light = analogRead(ldrPin);
    int tempRaw = analogRead(tmpPin);

    // Convert ADC value to temperature
    float voltage = tempRaw * (5.0 / 1024.0);
    float tempC = (voltage - 0.5) * 100.0;

    // Determine FSM state
    if (light == 0 || light == 1023 ||
        tempC < -40.0 || tempC > 125.0) {
        state = SENSOR_FAULT;
    }
    else if (tempC >= HEAT_THRESHOLD) {
        state = HEAT_ALERT;
    }
    else if (light < DARK_THRESHOLD) {
        state = NIGHT_MODE;
    }
    else {
        state = NORMAL;
    }

    // LED control
    digitalWrite(greenLed,
                 state == NIGHT_MODE ||
                 state == SENSOR_FAULT);

    digitalWrite(redLed,
                 state == HEAT_ALERT ||
                 state == SENSOR_FAULT);

    // Buzzer control
    if (state == HEAT_ALERT || state == SENSOR_FAULT) {
        tone(buzzerPin, 1500, 100);
    }
    else {
        noTone(buzzerPin);
    }

    // Serial monitoring
    Serial.print("Light=");
    Serial.print(light);

    Serial.print(" | Temp=");
    Serial.print(tempC, 1);

    Serial.print(" C | State=");

    switch (state) {
        case NORMAL:
            Serial.println("NORMAL");
            break;

        case NIGHT_MODE:
            Serial.println("NIGHT_MODE");
            break;

        case HEAT_ALERT:
            Serial.println("HEAT_ALERT");
            break;

        case SENSOR_FAULT:
            Serial.println("SENSOR_FAULT");
            break;
    }

    delay(100);
}
