#include <Wire.h>
#include <Adafruit_INA219.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

float cachedCurrent = 0.0;
unsigned long lastCurrentRead = 0;

float cachedVoltage = 0.0;
unsigned long lastVoltageRead = 0;

char lastLine0[17] = "";
char lastLine1[17] = "";

// Krótki komunikat na LCD (np. blokada enable / overtemp)
char alertLine0[17] = "";
char alertLine1[17] = "";
unsigned long alertUntil = 0;
const unsigned long ALERT_DURATION_MS = 1500;

// Ekran powitalny
const unsigned long WELCOME_CHAR_DELAY   = 160;
const unsigned long WELCOME_BY_DELAY     = 800;
const unsigned long WELCOME_AUTHOR_DELAY = 1200;

// Sekwencje D6/D8
const unsigned long SEQUENCE_D6_ENABLE_TIME  = 400;
const unsigned long SEQUENCE_D8_ENABLE_TIME  = 525;
const unsigned long SEQUENCE_D6_DISABLE_TIME = 600;

// Timery systemowe
const unsigned long ENCODER_DELAY           = 50;
const unsigned long ENCODER_FAST_WINDOW_MS  = 140;  // okno akceleracji enkodera
const unsigned long DEBOUNCE_DELAY          = 25;
const unsigned long DISPLAY_UPDATE_INTERVAL = 100;
const unsigned long VOLTAGE_UPDATE_INTERVAL = 400;
const unsigned long CONTROL_UPDATE_INTERVAL = 5;
const unsigned long MAIN_LOOP_DELAY         = 1;
const unsigned long ERROR_LOOP_DELAY        = 30;

Adafruit_INA219 ina219;

LiquidCrystal_I2C lcd(0x27, 16, 2);

int encoderPinCLK      = 2;
int encoderPinDT       = 3;
int encoderSW          = 4;
int enablePin          = A2;
int sequencePin1       = 6;
int sequencePin2       = 8;
int relayPin           = 7;
int voltagePin         = A1;
int voltageSwitchPin   = A3;
const int calibrationPin = A0;
const int pwmPin       = 9;

float desiredCurrent = 0.0;
int   pwmValue       = 0;
float pwmAccumulator = 0.0;

// Zliczanie impulsów enkodera w ISR (nie gubimy szybkich obrotów)
volatile int8_t encoderStepAccum = 0;
volatile uint8_t lastCLK;

unsigned long lastEncoderChange = 0;

bool pwmEnabled = false;

bool lastEnableButtonState     = HIGH;
bool currentEnableButtonState  = HIGH;
bool lastEncoderButtonState    = HIGH;
bool currentEncoderButtonState = HIGH;
unsigned long lastDebounceTime          = 0;
unsigned long lastEncoderButtonDebounce = 0;

bool lastVoltageSwitchState      = HIGH;
bool currentVoltageSwitchState   = HIGH;
unsigned long lastVoltageSwitchDebounce = 0;
bool voltageDividerEnabled       = false;
bool safetyLockActive            = false;
bool overTempLockout             = false;
const float SAFETY_VOLTAGE_THRESHOLD = 10.0;

unsigned long enableStartTime  = 0;
unsigned long pin1EnableTime   = 0;
unsigned long disableStartTime = 0;
bool enableSequenceActive      = false;
bool disableSequenceActive     = false;
bool pin1EnableDone            = false;
bool pin2EnableDone            = false;
bool pin1DisableDone           = false;

const float MAX_VOLTAGE = 4.5;

const float CURRENT_STEP      = 10.0;
const float CURRENT_STEP_FAST = 50.0;  // przy szybkim obrocie enkodera
const float MAX_CURRENT       = 400.0;

const float FILTER_R   = 1000.0;
const float FILTER_C   = 2.2e-6;
const float FILTER_TAU = FILTER_R * FILTER_C;

const float AREF_VOLTAGE   = 5.0;
const int   PWM_RESOLUTION = 255;
const float VOLTAGE_PER_PWM = AREF_VOLTAGE / PWM_RESOLUTION;

const int CURRENT_SAMPLES = 5;
float currentBuffer[CURRENT_SAMPLES] = {0};
int   currentIndex = 0;

const int VOLTAGE_SAMPLES = 8;
float voltageBuffer[VOLTAGE_SAMPLES] = {0};
int   voltageIndex = 0;

unsigned long lastDisplayUpdate = 0;

unsigned long lastVoltageUpdate = 0;
float displayVoltage = 0.0;
float displayPower   = 0.0;

const float DEAD_ZONE    = 1.0;
const float MAX_PWM_STEP = 0.5;
const float CONTROL_GAIN = 0.06;
unsigned long lastControlUpdate = 0;

const int NUM_CALIBRATION_POINTS = 9;

struct CalibrationPoint {
    float voltage;
    float current;
} calibration[NUM_CALIBRATION_POINTS] = {
    {0.0,  0},
    {0.1,  10.0},
    {0.2,  20.0},
    {0.3,  30.0},
    {0.4,  40.0},
    {1.0,  100.0},
    {2.0,  200.0},
    {3.0,  300.0},
    {4.0,  400.0},
};

void invalidateDisplayCache() {
    lastLine0[0] = '\0';
    lastLine1[0] = '\0';
}

void showAlert(const char* line0, const char* line1) {
    snprintf(alertLine0, sizeof(alertLine0), "%-16s", line0);
    snprintf(alertLine1, sizeof(alertLine1), "%-16s", line1);
    alertLine0[16] = '\0';
    alertLine1[16] = '\0';
    alertUntil = millis() + ALERT_DURATION_MS;
    invalidateDisplayCache();
}

char statusChar() {
    if (pwmEnabled) return 'E';
    if (overTempLockout) return 'T';
    if (safetyLockActive) return 'S';
    return 'D';
}

float getFilteredCurrent() {
    float newCurrent = ina219.getCurrent_mA();
    if (newCurrent < 0) newCurrent = 0.0;

    currentBuffer[currentIndex] = newCurrent;
    currentIndex = (currentIndex + 1) % CURRENT_SAMPLES;

    float sum = 0.0;
    for (int i = 0; i < CURRENT_SAMPLES; i++) {
        sum += currentBuffer[i];
    }
    float avg = sum / CURRENT_SAMPLES;

    static bool  initialized = false;
    static float filtered    = 0.0;

    if (!initialized) {
        filtered    = avg;
        initialized = true;
        return filtered;
    }

    const float alpha = 0.25;
    float candidate = filtered * (1.0 - alpha) + avg * alpha;

    const float MAX_DELTA = 5.0;
    float delta = candidate - filtered;
    if (delta > MAX_DELTA)      delta = MAX_DELTA;
    else if (delta < -MAX_DELTA) delta = -MAX_DELTA;

    filtered += delta;
    return filtered;
}

float getFilteredVoltageA1() {
    int rawHV = analogRead(voltagePin);
    float hvBase = (rawHV / 1023.0) * AREF_VOLTAGE;
    hvBase *= 100.0;

    int rawCal = analogRead(calibrationPin);
    float vCal = (rawCal / 1023.0) * AREF_VOLTAGE;

    const float MIN_GAIN = 0.9167;
    const float MAX_GAIN = 1.0833;

    float gain = MIN_GAIN + (vCal / AREF_VOLTAGE) * (MAX_GAIN - MIN_GAIN);

    // Zastosuj kalibrację
    float hvCalibrated = hvBase * gain;

    voltageBuffer[voltageIndex] = hvCalibrated;
    voltageIndex = (voltageIndex + 1) % VOLTAGE_SAMPLES;

    float sum = 0.0;
    for (int i = 0; i < VOLTAGE_SAMPLES; i++) {
        sum += voltageBuffer[i];
    }
    return sum / VOLTAGE_SAMPLES;
}

float getDesiredCurrentForVoltage(float voltage) {
    float rawCurrent = 0.0;

    for (int i = 0; i < NUM_CALIBRATION_POINTS - 1; i++) {
        if (voltage >= calibration[i].voltage && voltage < calibration[i+1].voltage) {
            float slope = (calibration[i+1].current - calibration[i].current) /
                          (calibration[i+1].voltage - calibration[i].voltage);
            rawCurrent = calibration[i].current + slope * (voltage - calibration[i].voltage);
            break;
        }
    }

    return round(rawCurrent / 10.0) * 10.0;
}

void encoderISR() {
    int currentCLK = digitalRead(encoderPinCLK);

    if (currentCLK != lastCLK) {
        if (digitalRead(encoderPinDT) != currentCLK) {
            encoderStepAccum++;
        } else {
            encoderStepAccum--;
        }
    }
    lastCLK = currentCLK;
}

void updateCurrentMeasurement() {
    if (millis() - lastCurrentRead >= CONTROL_UPDATE_INTERVAL) {
        cachedCurrent = getFilteredCurrent();
        lastCurrentRead = millis();
    }
}

void updateVoltageMeasurement() {
    if (millis() - lastVoltageRead >= VOLTAGE_UPDATE_INTERVAL) {
        cachedVoltage = getFilteredVoltageA1();
        lastVoltageRead = millis();
    }
}

void handleEnableButton() {
    int reading = digitalRead(enablePin);

    if (reading != lastEnableButtonState) {
        lastDebounceTime = millis();
    }

    if ((millis() - lastDebounceTime) > DEBOUNCE_DELAY) {
        if (reading != currentEnableButtonState) {
            currentEnableButtonState = reading;

            if (currentEnableButtonState == LOW) {
                if (!pwmEnabled && safetyLockActive) {
                    showAlert("HV SAFETY LOCK", "U>10V: rozladuj");
                    lastEnableButtonState = reading;
                    return;
                }
                if (!pwmEnabled && overTempLockout) {
                    showAlert("TEMP LOCKOUT", "czekaj <40C");
                    lastEnableButtonState = reading;
                    return;
                }
                if (!pwmEnabled && desiredCurrent == 0) {
                    showAlert("USTAW PRAD", "encoder: Set mA");
                    lastEnableButtonState = reading;
                    return;
                }

                pwmEnabled = !pwmEnabled;

                if (pwmEnabled) {
                    if (desiredCurrent > 0) {
                        enableStartTime      = millis();
                        enableSequenceActive = true;
                        pin1EnableDone       = false;
                        pin2EnableDone       = false;
                    }
                } else {
                    pwmValue       = 0;
                    pwmAccumulator = 0.0;
                    noInterrupts();
                    OCR1A = 0;
                    interrupts();

                    digitalWrite(sequencePin2, LOW);

                    disableStartTime      = millis();
                    disableSequenceActive = true;
                    pin1DisableDone       = false;

                    enableSequenceActive = false;
                }

                invalidateDisplayCache();
            }
        }
    }

    lastEnableButtonState = reading;
}

void handleEncoderButton() {
    int reading = digitalRead(encoderSW);

    if (reading != lastEncoderButtonState) {
        lastEncoderButtonDebounce = millis();
    }

    if ((millis() - lastEncoderButtonDebounce) > DEBOUNCE_DELAY) {
        if (reading != currentEncoderButtonState) {
            currentEncoderButtonState = reading;

            if (currentEncoderButtonState == LOW && !pwmEnabled) {
                desiredCurrent = 0.0;
                invalidateDisplayCache();
            }
        }
    }

    lastEncoderButtonState = reading;
}

void handleEncoder() {
    int8_t steps;
    noInterrupts();
    steps = encoderStepAccum;
    encoderStepAccum = 0;
    interrupts();

    if (pwmEnabled) {
        return;
    }

    if (steps == 0) {
        return;
    }

    unsigned long now = millis();
    bool fastSpin = (now - lastEncoderChange) < ENCODER_FAST_WINDOW_MS;
    // Wiele impulsów w jednym odczycie albo szybkie kolejne obroty → większy krok
    float stepSize = (fastSpin || abs(steps) >= 3) ? CURRENT_STEP_FAST : CURRENT_STEP;

    desiredCurrent += (float)steps * stepSize;
    desiredCurrent  = constrain(desiredCurrent, 0.0, MAX_CURRENT);
    // Trzymaj ustawienie na siatce 10 mA
    desiredCurrent  = round(desiredCurrent / CURRENT_STEP) * CURRENT_STEP;
    lastEncoderChange = now;
    invalidateDisplayCache();
}

int calculatePWM(float voltage) {
    float pwmFloat = (voltage / AREF_VOLTAGE) * PWM_RESOLUTION;
    int pwm = round(pwmFloat);
    return constrain(pwm, 0, 255);
}

float calculateVoltage(int pwm) {
    return (pwm * VOLTAGE_PER_PWM);
}

void handleVoltageDividerSwitch() {
    int reading = digitalRead(voltageSwitchPin);

    if (reading != lastVoltageSwitchState) {
        lastVoltageSwitchDebounce = millis();
    }

    if ((millis() - lastVoltageSwitchDebounce) > DEBOUNCE_DELAY) {
        if (reading != currentVoltageSwitchState) {
            currentVoltageSwitchState = reading;
        }
    }

    lastVoltageSwitchState = reading;

    float currentVoltage = cachedVoltage;

    bool dividerShouldBeOn = true;
    bool prevSafety = safetyLockActive;

    if (pwmEnabled) {
        dividerShouldBeOn = (currentVoltageSwitchState == LOW);
        safetyLockActive  = false;
    } else {
        dividerShouldBeOn = true;

        if (currentVoltage >= SAFETY_VOLTAGE_THRESHOLD) {
            safetyLockActive = true;
        } else {
            safetyLockActive = false;
        }
    }

    if (prevSafety != safetyLockActive) {
        invalidateDisplayCache();
    }

    digitalWrite(relayPin, dividerShouldBeOn ? HIGH : LOW);
    voltageDividerEnabled = dividerShouldBeOn;
}

void precisionCurrentControl() {
    if (!pwmEnabled) return;
    if (!pin2EnableDone) return;

    if ((millis() - lastControlUpdate) < CONTROL_UPDATE_INTERVAL) {
        return;
    }
    lastControlUpdate = millis();

    float currentCurrent = cachedCurrent;
    float error          = desiredCurrent - currentCurrent;

    if (abs(error) <= DEAD_ZONE) {
        return;
    }

    float correction = error * CONTROL_GAIN;
    float maxStep    = (abs(error) > 15.0) ? MAX_PWM_STEP * 1.2 : MAX_PWM_STEP;

    if (correction > maxStep)       correction = maxStep;
    else if (correction < -maxStep) correction = -maxStep;

    pwmAccumulator += correction;
    pwmAccumulator = constrain(pwmAccumulator, 0.0, 255.0);

    pwmValue = (int)round(pwmAccumulator);
    noInterrupts();
    OCR1A = pwmValue;
    interrupts();
}

void handleSequenceTimers() {
    unsigned long currentTime = millis();

    if (enableSequenceActive) {
        if (!pin1EnableDone && (currentTime - enableStartTime >= SEQUENCE_D6_ENABLE_TIME)) {
            digitalWrite(sequencePin1, HIGH);
            pin1EnableDone = true;
            pin1EnableTime = currentTime;
        }

        if (pin1EnableDone && !pin2EnableDone && (currentTime - pin1EnableTime >= SEQUENCE_D8_ENABLE_TIME)) {
            digitalWrite(sequencePin2, HIGH);
            pin2EnableDone       = true;
            enableSequenceActive = false;
        }
    }

    if (disableSequenceActive) {
        if (!pin1DisableDone && (currentTime - disableStartTime >= SEQUENCE_D6_DISABLE_TIME)) {
            digitalWrite(sequencePin1, LOW);
            pin1DisableDone       = true;
            disableSequenceActive = false;
        }
    }
}

const int ntcPin = A6;

const float NTC_SERIES_RESISTOR      = 100000.0;
const float NTC_NOMINAL_RESISTANCE   = 100000.0;
const float NTC_NOMINAL_TEMPERATURE  = 25.0;
const float NTC_BETA_COEFFICIENT     = 3950.0;
const float NTC_SHUTDOWN_TEMPERATURE = 50.0;
const float NTC_RESET_TEMPERATURE    = 40.0;

float readNtcTemperatureC() {
    int adc = analogRead(ntcPin);
    if (adc <= 0 || adc >= 1023) {
        return 150.0;
    }

    float resistance = NTC_SERIES_RESISTOR * ((float)adc / (1023.0 - (float)adc));

    // Steinhart–Hart (wersja uproszczona z B-eta)
    float steinhart = resistance / NTC_NOMINAL_RESISTANCE;
    steinhart = log(steinhart);
    steinhart /= NTC_BETA_COEFFICIENT;
    steinhart += 1.0 / (NTC_NOMINAL_TEMPERATURE + 273.15);
    steinhart = 1.0 / steinhart;
    steinhart -= 273.15;

    return steinhart;
}

void thermalShutdownDisableLoad() {
    if (!pwmEnabled) return;

    pwmEnabled      = false;
    pwmValue        = 0;
    pwmAccumulator  = 0.0;
    noInterrupts();
    OCR1A = 0;
    interrupts();

    digitalWrite(sequencePin2, LOW);

    disableStartTime      = millis();
    disableSequenceActive = true;
    pin1DisableDone       = false;

    enableSequenceActive = false;

    showAlert("OVERTEMP!", "obciazenie OFF");
}

void handleTemperatureProtection() {
    static unsigned long lastTempRead = 0;
    const unsigned long TEMP_READ_INTERVAL = 500;
    bool prevLock = overTempLockout;

    unsigned long now = millis();
    if (now - lastTempRead < TEMP_READ_INTERVAL) {
        return;
    }
    lastTempRead = now;

    float tempC = readNtcTemperatureC();

    if (tempC >= NTC_SHUTDOWN_TEMPERATURE) {
        if (pwmEnabled) {
            thermalShutdownDisableLoad();
        }
        overTempLockout = true;
    }
    else if (overTempLockout && tempC <= NTC_RESET_TEMPERATURE) {
        overTempLockout = false;
    }

    if (prevLock != overTempLockout) {
        invalidateDisplayCache();
    }
}

void updateDisplay();

void setup() {
    Serial.begin(9600);
    Wire.begin();

    lcd.init();
    lcd.backlight();
    lcd.clear();

    const char* welcomeText = "DUMMYLOAD V2";
    int startPos = 2;

    lcd.setCursor(startPos, 0);
    for (int i = 0; welcomeText[i] != '\0'; i++) {
        lcd.print(welcomeText[i]);
        delay(WELCOME_CHAR_DELAY);
    }

    lcd.setCursor(2, 1);
    lcd.print("by:");
    delay(WELCOME_BY_DELAY);
    lcd.print(" STWuRCA");

    delay(WELCOME_AUTHOR_DELAY);
    lcd.clear();

    analogReference(EXTERNAL);

    if (!ina219.begin()) {
        lcd.clear();
        lcd.print("BLAD INA219!");
        lcd.setCursor(0, 1);
        lcd.print("Sprawdz podlacz");
        while (1) { delay(ERROR_LOOP_DELAY); }
    }

    // Konfiguracja pinów
    pinMode(pwmPin, OUTPUT);
    pinMode(encoderPinCLK, INPUT_PULLUP);
    pinMode(encoderPinDT, INPUT_PULLUP);
    pinMode(encoderSW, INPUT_PULLUP);
    pinMode(enablePin, INPUT_PULLUP);
    pinMode(calibrationPin, INPUT);

    pinMode(sequencePin1, OUTPUT);
    pinMode(sequencePin2, OUTPUT);
    pinMode(relayPin, OUTPUT);
    pinMode(voltagePin, INPUT);
    pinMode(voltageSwitchPin, INPUT_PULLUP);

    digitalWrite(sequencePin1, LOW);
    digitalWrite(sequencePin2, LOW);
    digitalWrite(relayPin, LOW);
    updateCurrentMeasurement();
    updateVoltageMeasurement();

    for (int i = 0; i < CURRENT_SAMPLES; i++) currentBuffer[i]  = 0.0;
    for (int i = 0; i < VOLTAGE_SAMPLES; i++) voltageBuffer[i] = 0.0;

    lastEnableButtonState     = digitalRead(enablePin);
    currentEnableButtonState  = lastEnableButtonState;
    lastEncoderButtonState    = digitalRead(encoderSW);
    currentEncoderButtonState = lastEncoderButtonState;
    lastVoltageSwitchState    = digitalRead(voltageSwitchPin);
    currentVoltageSwitchState = lastVoltageSwitchState;
    lastCLK = PIND & (1 << 2);

    attachInterrupt(digitalPinToInterrupt(encoderPinCLK), encoderISR, CHANGE);
    float initI = ina219.getCurrent_mA();
    for (int i = 0; i < CURRENT_SAMPLES; i++) currentBuffer[i] = initI;

    float initV = cachedVoltage;
    for (int i = 0; i < VOLTAGE_SAMPLES; i++) voltageBuffer[i] = initV;

    TCCR1A = 0;
    TCCR1B = 0;

    TCCR1A |= (1 << WGM10);
    TCCR1B |= (1 << WGM12);

    TCCR1A |= (1 << COM1A1);
    TCCR1B |= (1 << CS11);

    noInterrupts();
    OCR1A = 0;
    interrupts();

    pwmValue           = 0;
    pwmAccumulator     = 0.0;
    voltageDividerEnabled = false;
    safetyLockActive      = false;
    overTempLockout       = false;
    encoderStepAccum      = 0;
}

void loop() {
    updateCurrentMeasurement();
    updateVoltageMeasurement();

    handleEnableButton();
    handleEncoderButton();
    handleVoltageDividerSwitch();
    handleEncoder();
    handleSequenceTimers();
    precisionCurrentControl();
    handleTemperatureProtection();

    if ((millis() - lastDisplayUpdate) >= DISPLAY_UPDATE_INTERVAL) {
        updateDisplay();
        lastDisplayUpdate = millis();
    }

    delay(MAIN_LOOP_DELAY);
}

void formatPowerField(char* out, size_t outSize, float powerMw) {
    // powerMw = V * mA → miliwaty; wynik max 5 znaków (mieści się w linii 16)
    if (powerMw < 1000.0f) {
        snprintf(out, outSize, "%3dmW", (int)powerMw);          // "850mW"
    } else {
        float watts = powerMw / 1000.0f;
        if (watts < 100.0f) {
            int tenths = (int)round(watts * 10.0f);
            snprintf(out, outSize, "%2d.%dW", tenths / 10, tenths % 10);  // "24.5W"
        } else {
            snprintf(out, outSize, "%3dW", (int)round(watts));   // "120W"
        }
    }
}

void updateDisplay() {
    float currentCurrent = cachedCurrent;
    char newLine0[17];
    char newLine1[17];

    if (alertUntil != 0 && (long)(millis() - alertUntil) < 0) {
        memcpy(newLine0, alertLine0, 17);
        memcpy(newLine1, alertLine1, 17);
    } else {
        if (alertUntil != 0) {
            alertUntil = 0;
            invalidateDisplayCache();
        }

        if ((millis() - lastVoltageUpdate) >= VOLTAGE_UPDATE_INTERVAL) {
            displayVoltage = getFilteredVoltageA1();

            if (voltageDividerEnabled && pwmEnabled) {
                // V * mA = mW
                displayPower = (displayVoltage * currentCurrent);
            } else {
                displayPower = 0.0;
            }

            lastVoltageUpdate = millis();
        }

        // Stałe kolumny 16×2: Set:XXX mA / XXX V / status
        // "Set:400mA 450V E" = 16 znaków przy max wartościach
        snprintf(newLine0, sizeof(newLine0), "Set:%3dmA%4dV %c",
                 (int)desiredCurrent,
                 (int)displayVoltage,
                 statusChar());

        char powerField[8] = "";
        if (voltageDividerEnabled && pwmEnabled) {
            formatPowerField(powerField, sizeof(powerField), displayPower);
        }

        // "I:400mA 24.5W  " / "I: 10mA  850mW"
        snprintf(newLine1, sizeof(newLine1), "I:%3dmA %5s",
                 (int)currentCurrent,
                 powerField);
    }

    // Dopełnij do 16 znaków spacjami (LCD bez śmieci z poprzedniej klatki)
    size_t len0 = strlen(newLine0);
    size_t len1 = strlen(newLine1);
    while (len0 < 16) newLine0[len0++] = ' ';
    while (len1 < 16) newLine1[len1++] = ' ';
    newLine0[16] = '\0';
    newLine1[16] = '\0';

    if (strcmp(newLine0, lastLine0) != 0) {
        lcd.setCursor(0, 0);
        lcd.print(newLine0);
        memcpy(lastLine0, newLine0, 17);
    }

    if (strcmp(newLine1, lastLine1) != 0) {
        lcd.setCursor(0, 1);
        lcd.print(newLine1);
        memcpy(lastLine1, newLine1, 17);
    }
}
