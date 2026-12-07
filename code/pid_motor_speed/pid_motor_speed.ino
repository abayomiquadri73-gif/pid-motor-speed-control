/*
  PID speed control of a DC motor with encoder feedback

  Hardware
    Arduino Uno (ATmega328P)
    JGA25-371 12 V DC motor with 11 PPR Hall/optical encoder
    L298 dual H-bridge driver
    4x4 membrane keypad (set speed, start, stop, clear)
    16x2 I2C LCD (address 0x27)

  Keypad
    digits  type the set speed in rpm
    #       start the motor at the typed speed
    D       stop the motor
    *       clear the input

  Libraries (Arduino Library Manager)
    Keypad by Mark Stanley and Alexander Brevig
    LiquidCrystal I2C by Frank de Brabander

  Controller
    Ziegler-Nichols step-response tuning from the open-loop test
    (dead time L = 6 s, time constant T = 4 s):
        Kp = 1.2 T / L = 0.8,  Ti = 2L = 12 s,  Td = 0.5L = 3 s
        Ki = Kp / Ti = 0.067,  Kd = Kp * Td = 2.4
    Discretised with the Tustin (bilinear) transform at a 4 s sample time:
        C(z) = (2.134 - 2.132 z^-1 + 0.534 z^-2) / (1 - z^-2)
    which gives the difference equation used in loop():
        u[k] = u[k-2] + 2.134 e[k] - 2.132 e[k-1] + 0.534 e[k-2]
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>

// ---------------- Pins ----------------
// Encoder channel A must be on an interrupt pin (D2 = INT0 on the Uno).
const byte ENCODER_A_PIN = 2;
const byte ENCODER_B_PIN = 3;     // wired for future direction sensing
const byte MOTOR_PWM_PIN = 5;     // L298 ENA (PWM)
const byte MOTOR_IN1_PIN = 4;     // L298 IN1 (IN2 tied to GND: one direction)

// Keypad rows and columns
const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  { '1', '2', '3', 'A' },
  { '4', '5', '6', 'B' },
  { '7', '8', '9', 'C' },
  { '*', '0', '#', 'D' }
};
byte rowPins[ROWS] = { 13, 12, 11, 10 };
byte colPins[COLS] = { 9, 8, 7, 6 };
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------------- Settings ----------------
const unsigned long SAMPLE_MS = 4000;   // controller sample time (must match the Tustin design)
const int PULSES_PER_REV = 11;          // encoder resolution
const float MAX_SPEED_RPM = 7600.0;     // measured speed at full PWM (255)

// Discrete PID coefficients (see header)
const float B0 = 2.134;
const float B1 = -2.132;
const float B2 = 0.534;

// ---------------- State ----------------
volatile unsigned long pulseCount = 0;  // updated in the interrupt
bool motorRunning = false;
float setpoint = 0;        // rpm
float measured = 0;        // rpm
float u = 0, u1 = 0, u2 = 0;   // controller output: now, 1 and 2 samples ago
float e1 = 0, e2 = 0;          // error 1 and 2 samples ago
int pwm = 0;
String inputBuffer = "";
unsigned long lastSample = 0;

// ---------------- Encoder ----------------
void onEncoderPulse() {
  pulseCount++;
}

float readSpeedRpm(unsigned long elapsedMs) {
  // Copy and reset the counter with interrupts off, so a pulse arriving
  // mid-read cannot corrupt the 4-byte value.
  noInterrupts();
  unsigned long pulses = pulseCount;
  pulseCount = 0;
  interrupts();
  if (elapsedMs == 0) return 0;
  // revolutions per minute = pulses / PPR / (elapsed time in minutes)
  return (pulses * 60000.0) / (PULSES_PER_REV * (float)elapsedMs);
}

// ---------------- Motor ----------------
void setPwm(int value) {
  pwm = constrain(value, 0, 255);
  analogWrite(MOTOR_PWM_PIN, pwm);
}

void resetController() {
  u = u1 = u2 = 0;
  e1 = e2 = 0;
}

void stopMotor() {
  motorRunning = false;
  setpoint = 0;
  setPwm(0);
  resetController();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Motor stopped");
}

// ---------------- Display ----------------
void showStatus() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("RPM: ");
  lcd.print((int)measured);
  lcd.setCursor(0, 1);
  lcd.print("Set: ");
  lcd.print((int)setpoint);
}

// ---------------- Keypad ----------------
void handleKey(char key) {
  if (key == '#') {                       // start
    if (inputBuffer.length() > 0) {
      setpoint = constrain(inputBuffer.toInt(), 0, (int)MAX_SPEED_RPM);
      inputBuffer = "";
      if (setpoint > 0) {
        resetController();
        motorRunning = true;
        showStatus();
      }
    }
  } else if (key == 'D') {                // stop
    inputBuffer = "";
    stopMotor();
  } else if (key == '*') {                // clear input
    inputBuffer = "";
    lcd.clear();
  } else if (isDigit(key) && inputBuffer.length() < 4) {
    inputBuffer += key;
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Enter speed:");
    lcd.setCursor(0, 1);
    lcd.print(inputBuffer);
    lcd.print(" RPM");
  }
}

// ---------------- Setup and loop ----------------
void setup() {
  pinMode(MOTOR_PWM_PIN, OUTPUT);
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  digitalWrite(MOTOR_IN1_PIN, HIGH);      // forward
  setPwm(0);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), onEncoderPulse, RISING);

  Serial.begin(9600);
  Serial.println("time_s,setpoint_rpm,speed_rpm,pwm");   // CSV header for logging

  lcd.init();
  lcd.backlight();
  lcd.print("PID speed ctrl");
  lcd.setCursor(0, 1);
  lcd.print("Type rpm then #");
  lastSample = millis();
}

void loop() {
  char key = keypad.getKey();
  if (key != NO_KEY) handleKey(key);

  unsigned long now = millis();
  if (now - lastSample >= SAMPLE_MS) {
    measured = readSpeedRpm(now - lastSample);
    lastSample = now;

    if (motorRunning) {
      float e = setpoint - measured;
      u = u2 + B0 * e + B1 * e1 + B2 * e2;

      // Limit the controller output to what the motor can do. Storing the
      // limited value also stops the integral action from winding up.
      u = constrain(u, 0.0, MAX_SPEED_RPM);

      // Controller output is a speed command; convert to PWM duty
      setPwm((int)(u * 255.0 / MAX_SPEED_RPM + 0.5));

      u2 = u1; u1 = u;
      e2 = e1; e1 = e;
      showStatus();
    }

    // One CSV line per sample: copy from the Serial Monitor into Excel to plot
    Serial.print(now / 1000.0, 1); Serial.print(',');
    Serial.print(setpoint, 0);     Serial.print(',');
    Serial.print(measured, 0);     Serial.print(',');
    Serial.println(pwm);
  }
}
