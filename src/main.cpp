#include <Arduino.h>
#include <Servo.h>
#include <math.h>
#include <string.h>

const int COXA1_SERVO = 30; // servo port definitions
const int FEMUR1_SERVO = 28;
const int TIBIA1_SERVO = 26;

const int COXA2_SERVO = 15;
const int FEMUR2_SERVO = 16;
const int TIBIA2_SERVO = 17;

const int COXA3_SERVO = 36;
const int FEMUR3_SERVO = 34;
const int TIBIA3_SERVO = 32;

const int COXA4_SERVO = 40;
const int FEMUR4_SERVO = 42;
const int TIBIA4_SERVO = 44;

const int COXA5_SERVO = A8;
const int FEMUR5_SERVO = A9;
const int TIBIA5_SERVO = A4;

const int COXA6_SERVO = A7;
const int FEMUR6_SERVO = A6;
const int TIBIA6_SERVO = A5;

const int COXA_LENGTH = 51; // leg part lengths
const int FEMUR_LENGTH = 65;
const int TIBIA_LENGTH = 121;

const int TRAVEL = 30; // translate and rotate travel limit constant

const long A12DEG = 209440; // 12 degrees in radians x 1,000,000
const long A30DEG = 523599; // 30 degrees in radians x 1,000,000

const int FRAME_TIME_MS = 20; // frame time (20msec = 50Hz)

const float HOME_X[6] = {82.0, 0.0, -82.0, -82.0, 0.0, 82.0}; // coxa-to-toe home positions
const float HOME_Y[6] = {82.0, 116.0, 82.0, -82.0, -116.0, -82.0};
const float HOME_Z[6] = {-80.0, -80.0, -80.0, -80.0, -80.0, -80.0};

const float BODY_X[6] = {110.4, 0.0, -110.4, -110.4, 0.0, 110.4}; // body center-to-coxa servo distances
const float BODY_Y[6] = {58.4, 90.8, 58.4, -58.4, -90.8, -58.4};
const float BODY_Z[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

const int COXA_CAL[6] = {2, -1, -1, -3, -2, -3}; // servo calibration constants
const int FEMUR_CAL[6] = {4, -2, 0, -1, 0, 0};
const int TIBIA_CAL[6] = {0, -3, -3, -2, -3, -1};

unsigned long currentTime; // frame timer variables
unsigned long previousTime;

// Power monitoring hardware.
// Battery divider: 30k from pack+ to A3, 10k from A3 to pack-/GND.
// ACS712-30A module: analog OUT -> A15, VCC -> Mega 5V, GND -> common GND.
const uint8_t BATTERY_VOLTAGE_PIN = A3;
const uint8_t BATTERY_CURRENT_PIN = A15;
const float ADC_REFERENCE_VOLTAGE = 5.00f;       // Mega DEFAULT reference (AVcc); calibrate if needed.
const float VOLTAGE_DIVIDER_TOP_OHMS = 30000.0f;
const float VOLTAGE_DIVIDER_BOTTOM_OHMS = 10000.0f;
const float ACS712_SENSITIVITY_V_PER_A = 0.066f; // ACS712-30A: nominal 66 mV/A.
const uint8_t POWER_ADC_SAMPLES = 16;
float acs712ZeroAdc = 512.0f;
float filteredCurrentAmps = 0.0f;
float batteryVoltageVolts = 0.0f;

// mode and control variables
int temp;
int mode = 0;       //? 0 (none), 1 (walking), 2 (translate), 3 (rotate), 4 (one leg lift), 99 (set all to 90 degree)
int gait = 0;       //? 0 (tripod), 1 (wave), 2 (ripple), 3 (tetrapod)
int gait_speed = 0; //? 0 (1080/fast), 1 (3240/slow)
int reset_position = true;
int capture_offsets = false;

// Web control safety state. The robot starts disarmed and holds its current
// servo positions until the operator explicitly selects a mode or gait.
bool robotStopped = true;
unsigned long lastControlPacketMs = 0;
const unsigned long CONTROL_TIMEOUT_MS = 500;
unsigned long lastTelemetryPacketMs = 0;
char controlLineBuffer[96];
uint8_t controlLineIndex = 0;

// USB Serial diagnostics: counters are reported once per second.
unsigned long lastUartDebugMs = 0;
uint16_t controlFramesRxWindow = 0;
uint16_t eventFramesRxWindow = 0;
uint16_t telemetryBundlesTxWindow = 0;
char lastUartRxLine[96] = "(none)";

float L0, L3; // inverse kinematics variables
float gamma_femur;
float phi_tibia, phi_femur;
float theta_tibia, theta_femur, theta_coxa;

// leg lift mode variables
int leg1_IK_control = true;
int leg6_IK_control = true;
float leg1_coxa, leg1_femur, leg1_tibia;
float leg6_coxa, leg6_femur, leg6_tibia;

int leg_num; // positioning and walking variables
int totalX, totalY, totalZ;
int tick, duration, numTicks;
int z_height_left, z_height_right;
int commandedX, commandedY, commandedR;
int translateX, translateY, translateZ;
float step_height_multiplier = 1.0;
float strideX, strideY, strideR;
float sinRotX, sinRotY, sinRotZ;
float cosRotX, cosRotY, cosRotZ;
float rotOffsetX, rotOffsetY, rotOffsetZ;
float amplitudeX, amplitudeY, amplitudeZ;
float offset_X[6], offset_Y[6], offset_Z[6];
float current_X[6], current_Y[6], current_Z[6];

int tripod_case[6] = {1, 2, 1, 2, 1, 2};   // for tripod gait walking
int ripple_case[6] = {2, 6, 4, 1, 3, 5};   // for ripple gait
int wave_case[6] = {1, 2, 3, 4, 5, 6};     // for wave gait
int tetrapod_case[6] = {1, 3, 2, 1, 2, 3}; // for tetrapod gait

int servos_angles[6][3] = {};

Servo coxa1_servo; // 18 servos
Servo femur1_servo;
Servo tibia1_servo;

Servo coxa2_servo;
Servo femur2_servo;
Servo tibia2_servo;

Servo coxa3_servo;
Servo femur3_servo;
Servo tibia3_servo;

Servo coxa4_servo;
Servo femur4_servo;
Servo tibia4_servo;

Servo coxa5_servo;
Servo femur5_servo;
Servo tibia5_servo;

Servo coxa6_servo;
Servo femur6_servo;
Servo tibia6_servo;

// Joystick values are scaled to the Mega's original 0..255 control range.
int LX = 127;
int LY = 127;
int RX = 127;
int RY = 127;

void leg_IK(int leg_number, float X, float Y, float Z);
void tripod_gait();
void wave_gait();
void ripple_gait();
void tetrapod_gait();
void translate_control();
void rotate_control();
void one_leg_lift();
void set_all_90();
void compute_strides();
void compute_amplitudes();
void print_debug();
void print_servos_position();

// Controller variables are declared below in the existing hexapod code.
void receiveController();
void processControlLine(char* line);
void clearOffsets();
void resetGaitPhases();
void sendRobotTelemetry();
void printUartDebugSummary();
float readAdcAverage(uint8_t pin, uint8_t samples);
void calibrateCurrentSensorZero();
void updatePowerMeasurements();

float readAdcAverage(uint8_t pin, uint8_t samples) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < samples; ++i) {
    sum += analogRead(pin);
    delayMicroseconds(50);
  }
  return (float)sum / (float)samples;
}

// Calibrate at startup while the monitored battery/load current is zero.
// Keep the ACS712 board powered from Mega 5V, but disconnect the servo pack
// during Mega startup calibration; reconnect it after the board has booted.
void calibrateCurrentSensorZero() {
  uint32_t sum = 0;
  const uint16_t samples = 256;
  for (uint16_t i = 0; i < samples; ++i) {
    sum += analogRead(BATTERY_CURRENT_PIN);
    delay(1);
  }
  acs712ZeroAdc = (float)sum / (float)samples;
}

void updatePowerMeasurements() {
  const float voltageRaw = readAdcAverage(BATTERY_VOLTAGE_PIN, POWER_ADC_SAMPLES);
  const float dividerRatio = (VOLTAGE_DIVIDER_TOP_OHMS + VOLTAGE_DIVIDER_BOTTOM_OHMS) /
                             VOLTAGE_DIVIDER_BOTTOM_OHMS;
  const float adcPinVoltage = ((float)voltageRaw * ADC_REFERENCE_VOLTAGE) / 1023.0f;
  batteryVoltageVolts = adcPinVoltage * dividerRatio;

  const float currentRaw = readAdcAverage(BATTERY_CURRENT_PIN, POWER_ADC_SAMPLES);
  const float currentSensorVoltage = ((float)currentRaw - acs712ZeroAdc) *
                                     ADC_REFERENCE_VOLTAGE / 1023.0f;
  float measuredCurrent = fabs(currentSensorVoltage / ACS712_SENSITIVITY_V_PER_A);

  // Suppress the small residual around zero, then low-pass filter the display.
  if (measuredCurrent < 0.08f) measuredCurrent = 0.0f;
  filteredCurrentAmps += 0.25f * (measuredCurrent - filteredCurrentAmps);
}

void setup() {
  // Start serial and prepare ADC inputs before attaching servo outputs.
  Serial.begin(115200);
  Serial1.begin(115200);
  analogReference(DEFAULT);
  pinMode(BATTERY_VOLTAGE_PIN, INPUT);
  pinMode(BATTERY_CURRENT_PIN, INPUT);
  delay(20);
  calibrateCurrentSensorZero();
  Serial.println("[MEGA] HEXA CONTROL firmware started");
  Serial.println("[UART1] 115200 baud | RX1=19 | TX1=18");
  Serial.print("[POWER] ACS712 zero ADC=");
  Serial.println(acs712ZeroAdc, 2);

  // attach servos
  coxa1_servo.attach(COXA1_SERVO, 610, 2400);
  femur1_servo.attach(FEMUR1_SERVO, 610, 2400);
  tibia1_servo.attach(TIBIA1_SERVO, 610, 2400);
  coxa2_servo.attach(COXA2_SERVO, 610, 2400);
  femur2_servo.attach(FEMUR2_SERVO, 610, 2400);
  tibia2_servo.attach(TIBIA2_SERVO, 610, 2400);
  coxa3_servo.attach(COXA3_SERVO, 610, 2400);
  femur3_servo.attach(FEMUR3_SERVO, 610, 2400);
  tibia3_servo.attach(TIBIA3_SERVO, 610, 2400);
  coxa4_servo.attach(COXA4_SERVO, 610, 2400);
  femur4_servo.attach(FEMUR4_SERVO, 610, 2400);
  tibia4_servo.attach(TIBIA4_SERVO, 610, 2400);
  coxa5_servo.attach(COXA5_SERVO, 610, 2400);
  femur5_servo.attach(FEMUR5_SERVO, 610, 2400);
  tibia5_servo.attach(TIBIA5_SERVO, 610, 2400);
  coxa6_servo.attach(COXA6_SERVO, 610, 2400);
  femur6_servo.attach(FEMUR6_SERVO, 610, 2400);
  tibia6_servo.attach(TIBIA6_SERVO, 610, 2400);

  // clear offsets
  for (leg_num = 0; leg_num < 6; leg_num++) {
    offset_X[leg_num] = 0.0;
    offset_Y[leg_num] = 0.0;
    offset_Z[leg_num] = 0.0;
  }
}

void loop() {
  receiveController();

  currentTime = millis();
  if ((currentTime - previousTime) > FRAME_TIME_MS) {
    previousTime = currentTime;

    // Independent Mega-side failsafe: missing valid control frames freezes the
    // last servo targets, even if the ESP32 or browser stops responding.
    if (!robotStopped && lastControlPacketMs != 0 &&
        (currentTime - lastControlPacketMs) > CONTROL_TIMEOUT_MS) {
      robotStopped = true;
      mode = 0;
      Serial.println("CONTROL TIMEOUT - MOTION HELD");
    }

    if (!robotStopped) {
      // Reset all feet to their home coordinates when a new mode is selected.
      if (reset_position == true) {
        for (leg_num = 0; leg_num < 6; leg_num++) {
          current_X[leg_num] = HOME_X[leg_num];
          current_Y[leg_num] = HOME_Y[leg_num];
          current_Z[leg_num] = HOME_Z[leg_num];
        }
        reset_position = false;
      }

      // Position legs using IK calculations - except calibration mode.
      if (mode < 99) {
        for (leg_num = 0; leg_num < 6; leg_num++) {
          leg_IK(leg_num,
                 current_X[leg_num] + offset_X[leg_num],
                 current_Y[leg_num] + offset_Y[leg_num],
                 current_Z[leg_num] + offset_Z[leg_num]);
        }
      }

      // Reset manual-leg first-pass flags when leaving leg-lift mode.
      if (mode != 4) {
        leg1_IK_control = true;
        leg6_IK_control = true;
      }

      print_debug();

      if (mode == 1) {
        if (gait == 0) tripod_gait();
        if (gait == 1) wave_gait();
        if (gait == 2) ripple_gait();
        if (gait == 3) tetrapod_gait();
      }
      if (mode == 2) translate_control();
      if (mode == 3) rotate_control();
      if (mode == 4) one_leg_lift();
      if (mode == 99) set_all_90();
    }

    // USB debug output remains available. Network telemetry is sent at 10 Hz.
    print_servos_position();
    sendRobotTelemetry();
    // printUartDebugSummary();
  }
}

void leg_IK(int leg_number, float X, float Y, float Z) {
  // compute target femur-to-toe (L3) length
  L0 = sqrt(sq(X) + sq(Y)) - COXA_LENGTH;
  L3 = sqrt(sq(L0) + sq(Z));

  // process only if reach is within possible range (not too long or too short!)
  if ((L3 < (TIBIA_LENGTH + FEMUR_LENGTH)) && (L3 > (TIBIA_LENGTH - FEMUR_LENGTH))) {
    // compute tibia angle
    phi_tibia = acos((sq(FEMUR_LENGTH) + sq(TIBIA_LENGTH) - sq(L3)) / (2 * FEMUR_LENGTH * TIBIA_LENGTH));
    theta_tibia = phi_tibia * RAD_TO_DEG - 23.0 + TIBIA_CAL[leg_number];
    theta_tibia = constrain(theta_tibia, 0.0, 180.0);

    // compute femur angle
    gamma_femur = atan2(Z, L0);
    phi_femur = acos((sq(FEMUR_LENGTH) + sq(L3) - sq(TIBIA_LENGTH)) / (2 * FEMUR_LENGTH * L3));
    theta_femur = (phi_femur + gamma_femur) * RAD_TO_DEG + 14.0 + 90.0 + FEMUR_CAL[leg_number];
    theta_femur = constrain(theta_femur, 0.0, 180.0);

    // compute coxa angle
    theta_coxa = atan2(X, Y) * RAD_TO_DEG + COXA_CAL[leg_number];

    // output to the appropriate leg
    switch (leg_number) {
    case 0:
      if (leg1_IK_control == true) {    // flag for IK or manual control of leg
        theta_coxa = theta_coxa + 45.0; // compensate for leg mounting
        theta_coxa = constrain(theta_coxa, 0.0, 180.0);
        int cxt = int(theta_coxa);
        coxa1_servo.write(cxt);
        // Serial.print(cxt);
        // Serial.print(" ");
        int fmt = int(theta_femur);
        femur1_servo.write(fmt);
        // Serial.print(fmt);
        // Serial.print(" ");
        int tbt = int(theta_tibia);
        tibia1_servo.write(tbt);
        // Serial.println(tbt);

        // Serial.print("1: [");
        // Serial.print(cxt);
        // Serial.print(", ");
        // Serial.print(fmt);
        // Serial.print(", ");
        // Serial.print(tbt);
        // Serial.println("]");

        servos_angles[0][0] = cxt;
        servos_angles[0][1] = fmt;
        servos_angles[0][2] = tbt;
      }
      break;
    case 1:
      theta_coxa = theta_coxa + 90.0; // compensate for leg mounting
      theta_coxa = constrain(theta_coxa, 0.0, 180.0);
      coxa2_servo.write(int(theta_coxa));
      femur2_servo.write(int(theta_femur));
      tibia2_servo.write(int(theta_tibia));

      // Serial.print("2: [");
      // Serial.print(int(theta_coxa));
      // Serial.print(", ");
      // Serial.print(int(theta_femur));
      // Serial.print(", ");
      // Serial.print(int(theta_tibia));
      // Serial.println("]");

      servos_angles[1][0] = int(theta_coxa);
      servos_angles[1][1] = int(theta_femur);
      servos_angles[1][2] = int(theta_tibia);

      break;
    case 2:
      theta_coxa = theta_coxa + 135.0; // compensate for leg mounting
      theta_coxa = constrain(theta_coxa, 0.0, 180.0);
      coxa3_servo.write(int(theta_coxa));
      femur3_servo.write(int(theta_femur));
      tibia3_servo.write(int(theta_tibia));

      // Serial.print("3: [");
      // Serial.print(int(theta_coxa));
      // Serial.print(", ");
      // Serial.print(int(theta_femur));
      // Serial.print(", ");
      // Serial.print(int(theta_tibia));
      // Serial.println("]");

      servos_angles[2][0] = int(theta_coxa);
      servos_angles[2][1] = int(theta_femur);
      servos_angles[2][2] = int(theta_tibia);

      break;
    case 3:
      if (theta_coxa < 0) {              // compensate for leg mounting
        theta_coxa = theta_coxa + 225.0; // (need to use different
      } else {                           //  positive and negative offsets
        theta_coxa = theta_coxa - 135.0; //  due to atan2 results above!)
      }
      theta_coxa = constrain(theta_coxa, 0.0, 180.0);
      coxa4_servo.write(int(theta_coxa));
      femur4_servo.write(int(theta_femur));
      tibia4_servo.write(int(theta_tibia));

      // Serial.print("4: [");
      // Serial.print(int(theta_coxa));
      // Serial.print(", ");
      // Serial.print(int(theta_femur));
      // Serial.print(", ");
      // Serial.print(int(theta_tibia));
      // Serial.println("]");

      servos_angles[3][0] = int(theta_coxa);
      servos_angles[3][1] = int(theta_femur);
      servos_angles[3][2] = int(theta_tibia);

      break;
    case 4:
      if (theta_coxa < 0) {              // compensate for leg mounting
        theta_coxa = theta_coxa + 270.0; // (need to use different
      } else {                           //  positive and negative offsets
        theta_coxa = theta_coxa - 90.0;  //  due to atan2 results above!)
      }
      theta_coxa = constrain(theta_coxa, 0.0, 180.0);
      coxa5_servo.write(int(theta_coxa));
      femur5_servo.write(int(theta_femur));
      tibia5_servo.write(int(theta_tibia));

      // Serial.print("5: [");
      // Serial.print(int(theta_coxa));
      // Serial.print(", ");
      // Serial.print(int(theta_femur));
      // Serial.print(", ");
      // Serial.print(int(theta_tibia));
      // Serial.println("]");

      servos_angles[4][0] = int(theta_coxa);
      servos_angles[4][1] = int(theta_femur);
      servos_angles[4][2] = int(theta_tibia);

      break;
    case 5:
      if (leg6_IK_control == true) {       // flag for IK or manual control of leg
        if (theta_coxa < 0) {              // compensate for leg mounting
          theta_coxa = theta_coxa + 315.0; // (need to use different
        } else {                           //  positive and negative offsets
          theta_coxa = theta_coxa - 45.0;  //  due to atan2 results above!)
        }
        theta_coxa = constrain(theta_coxa, 0.0, 180.0);
        coxa6_servo.write(int(theta_coxa));
        femur6_servo.write(int(theta_femur));
        tibia6_servo.write(int(theta_tibia));

        // Serial.print("6: [");
        // Serial.print(int(theta_coxa));
        // Serial.print(", ");
        // Serial.print(int(theta_femur));
        // Serial.print(", ");
        // Serial.print(int(theta_tibia));
        // Serial.println("]");

        servos_angles[5][0] = int(theta_coxa);
        servos_angles[5][1] = int(theta_femur);
        servos_angles[5][2] = int(theta_tibia);
      }
      break;
    }
  }
}

// Tripod Gait
// Group of 3 legs move forward while the other 3 legs provide support
void tripod_gait() {
  // read commanded values from controller
  commandedX = map(RY, 0, 255, 127, -127);
  commandedY = map(RX, 0, 255, -127, 127);
  commandedR = map(LX, 0, 255, 127, -127);

  // if commands more than deadband then process
  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0)) {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 2.0); // total ticks divided into the two cases
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (tripod_case[leg_num]) {
      case 1: // move foot forward (raise and lower)
        current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / numTicks);
        current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / numTicks);
        current_Z[leg_num] = HOME_Z[leg_num] + abs(amplitudeZ) * sin(M_PI * tick / numTicks);
        if (tick >= numTicks - 1) tripod_case[leg_num] = 2;
        break;
      case 2: // move foot back (on the ground)
        current_X[leg_num] = HOME_X[leg_num] + amplitudeX * cos(M_PI * tick / numTicks);
        current_Y[leg_num] = HOME_Y[leg_num] + amplitudeY * cos(M_PI * tick / numTicks);
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) tripod_case[leg_num] = 1;
        break;
      }
    }
    // increment tick
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}

// Wave Gait
// Legs move forward one at a time while the other 5 legs provide support
void wave_gait() {
  // read commanded values from controller
  commandedX = map(RY, 0, 255, 127, -127);
  commandedY = map(RX, 0, 255, -127, 127);
  commandedR = map(LX, 0, 255, 127, -127);

  // if commands more than deadband then process
  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0)) {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 6.0); // total ticks divided into the six cases
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (wave_case[leg_num]) {
      case 1: // move foot forward (raise and lower)
        current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / numTicks);
        current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / numTicks);
        current_Z[leg_num] = HOME_Z[leg_num] + abs(amplitudeZ) * sin(M_PI * tick / numTicks);
        if (tick >= numTicks - 1) wave_case[leg_num] = 6;
        break;
      case 2: // move foot back one-fifth (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) wave_case[leg_num] = 1;
        break;
      case 3: // move foot back one-fifth (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) wave_case[leg_num] = 2;
        break;
      case 4: // move foot back one-fifth (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1)
          wave_case[leg_num] = 3;
        break;
      case 5: // move foot back one-fifth (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) wave_case[leg_num] = 4;
        break;
      case 6: // move foot back one-fifth (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) wave_case[leg_num] = 5;
        break;
      }
    }
    // increment tick
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}

// Ripple Gait
// Left legs move forward rear-to-front while right also do the same,
// but right side is offset so RR starts midway through the LM stroke
void ripple_gait() {
  // read commanded values from controller
  commandedX = map(RY, 0, 255, 127, -127);
  commandedY = map(RX, 0, 255, -127, 127);
  commandedR = map(LX, 0, 255, 127, -127);

  // if commands more than deadband then process
  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0)) {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 6.0); // total ticks divided into the six cases
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (ripple_case[leg_num]) {
      case 1: // move foot forward (raise)
        current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / (numTicks * 2));
        current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / (numTicks * 2));
        current_Z[leg_num] = HOME_Z[leg_num] + abs(amplitudeZ) * sin(M_PI * tick / (numTicks * 2));
        if (tick >= numTicks - 1) ripple_case[leg_num] = 2;
        break;
      case 2: // move foot forward (lower)
        current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * (numTicks + tick) / (numTicks * 2));
        current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * (numTicks + tick) / (numTicks * 2));
        current_Z[leg_num] = HOME_Z[leg_num] + abs(amplitudeZ) * sin(M_PI * (numTicks + tick) / (numTicks * 2));
        if (tick >= numTicks - 1) ripple_case[leg_num] = 3;
        break;
      case 3: // move foot back one-quarter (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) ripple_case[leg_num] = 4;
        break;
      case 4: // move foot back one-quarter (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) ripple_case[leg_num] = 5;
        break;
      case 5: // move foot back one-quarter (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) ripple_case[leg_num] = 6;
        break;
      case 6: // move foot back one-quarter (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) ripple_case[leg_num] = 1;
        break;
      }
    }
    // increment tick
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}

// Tetrapod Gait
// Right front and left rear legs move forward together, then right
// rear and left middle, and finally right middle and left front.
void tetrapod_gait() {
  // read commanded values from controller
  commandedX = map(RY, 0, 255, 127, -127);
  commandedY = map(RX, 0, 255, -127, 127);
  commandedR = map(LX, 0, 255, 127, -127);

  // if commands more than deadband then process
  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0)) {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 3.0); // total ticks divided into the three cases
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (tetrapod_case[leg_num]) {
      case 1: // move foot forward (raise and lower)
        current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / numTicks);
        current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / numTicks);
        current_Z[leg_num] = HOME_Z[leg_num] + abs(amplitudeZ) * sin(M_PI * tick / numTicks);
        if (tick >= numTicks - 1) tetrapod_case[leg_num] = 2;
        break;
      case 2: // move foot back one-half (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) tetrapod_case[leg_num] = 3;
        break;
      case 3: // move foot back one-half (on the ground)
        current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks;
        current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks;
        current_Z[leg_num] = HOME_Z[leg_num];
        if (tick >= numTicks - 1) tetrapod_case[leg_num] = 1;
        break;
      }
    }
    // increment tick
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}

// Compute walking stride lengths
void compute_strides() {
  // compute stride lengths
  strideX = 90 * commandedX / 127;
  strideY = 90 * commandedY / 127;
  strideR = 35 * commandedR / 127;

  // compute rotation trig
  sinRotZ = sin(radians(strideR));
  cosRotZ = cos(radians(strideR));

  // set duration for normal and slow speed modes
  if (gait_speed == 0) duration = 1080;
  else duration = 3240;
}

// Compute walking amplitudes
void compute_amplitudes() {
  // compute total distance from center of body to toe
  totalX = HOME_X[leg_num] + BODY_X[leg_num];
  totalY = HOME_Y[leg_num] + BODY_Y[leg_num];

  // compute rotational offset
  rotOffsetX = totalY * sinRotZ + totalX * cosRotZ - totalX;
  rotOffsetY = totalY * cosRotZ - totalX * sinRotZ - totalY;

  // compute X and Y amplitude and constrain to prevent legs from crashing into each other
  amplitudeX = ((strideX + rotOffsetX) / 2.0);
  amplitudeY = ((strideY + rotOffsetY) / 2.0);
  amplitudeX = constrain(amplitudeX, -50, 50);
  amplitudeY = constrain(amplitudeY, -50, 50);

  // compute Z amplitude
  if (abs(strideX + rotOffsetX) > abs(strideY + rotOffsetY)) {
    amplitudeZ = step_height_multiplier * (strideX + rotOffsetX) / 4.0;
  } else {
    amplitudeZ = step_height_multiplier * (strideY + rotOffsetY) / 4.0;
  }
}

// Body translate with controller (xyz axes)
void translate_control() {
  // compute X direction move
  translateX = map(RY, 0, 255, -2 * TRAVEL, 2 * TRAVEL);
  for (leg_num = 0; leg_num < 6; leg_num++) {
    current_X[leg_num] = HOME_X[leg_num] + translateX;
  }

  // compute Y direction move
  translateY = map(RX, 0, 255, 2 * TRAVEL, -2 * TRAVEL);
  for (leg_num = 0; leg_num < 6; leg_num++) {
    current_Y[leg_num] = HOME_Y[leg_num] + translateY;
  }

  // compute Z direction move
  translateZ = LY;
  if (translateZ > 127) {
    translateZ = map(translateZ, 128, 255, 0, TRAVEL);
  } else {
    translateZ = map(translateZ, 0, 127, -3 * TRAVEL, 0);
  }

  for (leg_num = 0; leg_num < 6; leg_num++) {
    current_Z[leg_num] = HOME_Z[leg_num] + translateZ;
  }

  // lock in offsets if commanded
  if (capture_offsets == true) {
    for (leg_num = 0; leg_num < 6; leg_num++) {
      offset_X[leg_num] = offset_X[leg_num] + translateX;
      offset_Y[leg_num] = offset_Y[leg_num] + translateY;
      offset_Z[leg_num] = offset_Z[leg_num] + translateZ;
      current_X[leg_num] = HOME_X[leg_num];
      current_Y[leg_num] = HOME_Y[leg_num];
      current_Z[leg_num] = HOME_Z[leg_num];
    }
  }

  // if offsets were commanded, exit current mode
  if (capture_offsets == true) {
    capture_offsets = false;
    mode = 0;
  }
}

// Body rotate with controller (xyz axes)
void rotate_control() {
  // compute rotation sin/cos values using controller inputs
  sinRotX = sin((map(RX, 0, 255, A12DEG, -A12DEG)) / 1000000.0);
  cosRotX = cos((map(RX, 0, 255, A12DEG, -A12DEG)) / 1000000.0);
  sinRotY = sin((map(RY, 0, 255, A12DEG, -A12DEG)) / 1000000.0);
  cosRotY = cos((map(RY, 0, 255, A12DEG, -A12DEG)) / 1000000.0);
  sinRotZ = sin((map(LX, 0, 255, -A30DEG, A30DEG)) / 1000000.0);
  cosRotZ = cos((map(LX, 0, 255, -A30DEG, A30DEG)) / 1000000.0);

  // compute Z direction move
  translateZ = LY;
  if (translateZ > 127) {
    translateZ = map(translateZ, 128, 255, 0, TRAVEL);
  } else {
    translateZ = map(translateZ, 0, 127, -3 * TRAVEL, 0);
  }

  for (int leg_num = 0; leg_num < 6; leg_num++) {
    // compute total distance from center of body to toe
    totalX = HOME_X[leg_num] + BODY_X[leg_num];
    totalY = HOME_Y[leg_num] + BODY_Y[leg_num];
    totalZ = HOME_Z[leg_num] + BODY_Z[leg_num];

    // perform 3 axis rotations
    rotOffsetX = totalX * cosRotY * cosRotZ + totalY * sinRotX * sinRotY * cosRotZ + totalY * cosRotX * sinRotZ - totalZ * cosRotX * sinRotY * cosRotZ + totalZ * sinRotX * sinRotZ - totalX;
    rotOffsetY = -totalX * cosRotY * sinRotZ - totalY * sinRotX * sinRotY * sinRotZ + totalY * cosRotX * cosRotZ + totalZ * cosRotX * sinRotY * sinRotZ + totalZ * sinRotX * cosRotZ - totalY;
    rotOffsetZ = totalX * sinRotY - totalY * sinRotX * cosRotY + totalZ * cosRotX * cosRotY - totalZ;

    // Calculate foot positions to achieve desired rotation
    current_X[leg_num] = HOME_X[leg_num] + rotOffsetX;
    current_Y[leg_num] = HOME_Y[leg_num] + rotOffsetY;
    current_Z[leg_num] = HOME_Z[leg_num] + rotOffsetZ + translateZ;

    // lock in offsets if commanded
    if (capture_offsets == true) {
      offset_X[leg_num] = offset_X[leg_num] + rotOffsetX;
      offset_Y[leg_num] = offset_Y[leg_num] + rotOffsetY;
      offset_Z[leg_num] = offset_Z[leg_num] + rotOffsetZ + translateZ;
      current_X[leg_num] = HOME_X[leg_num];
      current_Y[leg_num] = HOME_Y[leg_num];
      current_Z[leg_num] = HOME_Z[leg_num];
    }
  }

  // if offsets were commanded, exit current mode
  if (capture_offsets == true) {
    capture_offsets = false;
    mode = 0;
  }
}

// One leg lift mode
// also can set z step height using capture offsets
void one_leg_lift() {
  // read current leg servo 1 positions the first time
  if (leg1_IK_control == true) {
    leg1_coxa = coxa1_servo.read();
    leg1_femur = femur1_servo.read();
    leg1_tibia = tibia1_servo.read();
    leg1_IK_control = false;
  }

  // read current leg servo 6 positions the first time
  if (leg6_IK_control == true) {
    leg6_coxa = coxa6_servo.read();
    leg6_femur = femur6_servo.read();
    leg6_tibia = tibia6_servo.read();
    leg6_IK_control = false;
  }

  // process right joystick left/right axis
  temp = RX;
  temp = map(temp, 0, 255, 45, -45);
  int cxt1 = constrain(int(leg1_coxa + temp), 45, 135);
  coxa1_servo.write(cxt1);
  servos_angles[0][0] = cxt1;
  // Serial.print("1: [");
  // Serial.print(int(cxt));
  // Serial.print(", ");
  // Serial.print(cxt);
  // Serial.print(" ");

  // process right joystick up/down axis
  temp = RY;
  if (temp < 117) {                  // if joystick moved up
    temp = map(temp, 116, 0, 0, 24); // move leg 1
    int fmt = constrain(int(leg1_femur + temp), 0, 170);
    femur1_servo.write(fmt);
    servos_angles[0][1] = fmt;
    // Serial.print(fmt);
    // Serial.print(", ");
    // Serial.print(fmt);
    // Serial.print(" ");
    int tbt = constrain(int(leg1_tibia + 4 * temp), 0, 170);
    tibia1_servo.write(tbt);
    servos_angles[0][2] = tbt;
    // Serial.print(tbt);
    // Serial.println("]");
    // Serial.println(tbt);
  } else {                                      // if joystick moved down
    z_height_right = constrain(temp, 140, 255); // set Z step height
    z_height_right = map(z_height_right, 140, 255, 1, 8);
  }

  // process left joystick left/right axis
  temp = LX;
  temp = map(temp, 0, 255, 45, -45);
  int cxt6 = constrain(int(leg6_coxa + temp), 45, 135);
  coxa6_servo.write(cxt6);
  servos_angles[5][0] = cxt6;
  // Serial.print("6: [");
  // Serial.print(cxt);
  // Serial.print(", ");

  // process left joystick up/down axis
  temp = LY;
  if (temp < 117) {                  // if joystick moved up
    temp = map(temp, 116, 0, 0, 24); // move leg 6
    int fmt = constrain(int(leg6_femur + temp), 0, 170);
    femur6_servo.write(fmt);
    servos_angles[5][1] = fmt;
    // Serial.print(fmt);
    // Serial.print(", ");

    int tbt = constrain(int(leg6_tibia + 4 * temp), 0, 170);
    tibia6_servo.write(tbt);
    servos_angles[5][2] = tbt;
    // Serial.print(tbt);
    // Serial.println("]");

  } else {                                     // if joystick moved down
    z_height_left = constrain(temp, 140, 255); // set Z step height
    z_height_left = map(z_height_left, 140, 255, 1, 8);
  }

  // process z height adjustment
  if (z_height_left > z_height_right) {
    z_height_right = z_height_left; // use max left or right value
  }
  if (capture_offsets == true) { // lock in Z height if commanded
    step_height_multiplier = 1.0 + ((z_height_right - 1.0) / 3.0);
    capture_offsets = false;
  }
}

// Set all servos to 90 degrees
// Note: this is useful for calibration/alignment of the servos
// i.e: set COXA_CAL[6], FEMUR_CAL[6], and TIBIA_CAL[6] values in
//      constants section above so all angles appear as 90 degrees
void set_all_90() {
  int cxt = 90 + COXA_CAL[0];
  coxa1_servo.write(cxt);
  // Serial.print(cxt);
  // Serial.print(" ");
  int fmt = 90 + FEMUR_CAL[0];
  femur1_servo.write(fmt);
  // Serial.print(fmt);
  // Serial.print(" ");
  int tbt = 90 + TIBIA_CAL[0];
  tibia1_servo.write(tbt);
  // Serial.println(tbt);

  coxa2_servo.write(90 + COXA_CAL[1]);
  femur2_servo.write(90 + FEMUR_CAL[1]);
  tibia2_servo.write(90 + TIBIA_CAL[1]);

  coxa3_servo.write(90 + COXA_CAL[2]);
  femur3_servo.write(90 + FEMUR_CAL[2]);
  tibia3_servo.write(90 + TIBIA_CAL[2]);

  coxa4_servo.write(90 + COXA_CAL[3]);
  femur4_servo.write(90 + FEMUR_CAL[3]);
  tibia4_servo.write(90 + TIBIA_CAL[3]);

  coxa5_servo.write(90 + COXA_CAL[4]);
  femur5_servo.write(90 + FEMUR_CAL[4]);
  tibia5_servo.write(90 + TIBIA_CAL[4]);

  coxa6_servo.write(90 + COXA_CAL[5]);
  femur6_servo.write(90 + FEMUR_CAL[5]);
  tibia6_servo.write(90 + TIBIA_CAL[5]);

  servos_angles[0][0] = cxt;
  servos_angles[0][1] = fmt;
  servos_angles[0][2] = tbt;

  servos_angles[1][0] = 90 + COXA_CAL[1];
  servos_angles[1][1] = 90 + FEMUR_CAL[1];
  servos_angles[1][2] = 90 + TIBIA_CAL[1];

  servos_angles[2][0] = 90 + COXA_CAL[2];
  servos_angles[2][1] = 90 + FEMUR_CAL[2];
  servos_angles[2][2] = 90 + TIBIA_CAL[2];

  servos_angles[3][0] = 90 + COXA_CAL[3];
  servos_angles[3][1] = 90 + FEMUR_CAL[3];
  servos_angles[3][2] = 90 + TIBIA_CAL[3];

  servos_angles[4][0] = 90 + COXA_CAL[4];
  servos_angles[4][1] = 90 + FEMUR_CAL[4];
  servos_angles[4][2] = 90 + TIBIA_CAL[4];

  servos_angles[5][0] = 90 + COXA_CAL[5];
  servos_angles[5][1] = 90 + FEMUR_CAL[5];
  servos_angles[5][2] = 90 + TIBIA_CAL[5];

  // Serial.print("1: [");
  // Serial.print(cxt);
  // Serial.print(", ");
  // Serial.print(fmt);
  // Serial.print(", ");
  // Serial.print(tbt);
  // Serial.println("]");

  // Serial.print("2: [");
  // Serial.print(90 + COXA_CAL[1]);
  // Serial.print(", ");
  // Serial.print(90 + FEMUR_CAL[1]);
  // Serial.print(", ");
  // Serial.print(90 + TIBIA_CAL[1]);
  // Serial.println("]");

  // Serial.print("3: [");
  // Serial.print(90 + COXA_CAL[2]);
  // Serial.print(", ");
  // Serial.print(90 + FEMUR_CAL[2]);
  // Serial.print(", ");
  // Serial.print(90 + TIBIA_CAL[2]);
  // Serial.println("]");

  // Serial.print("4: [");
  // Serial.print(90 + COXA_CAL[3]);
  // Serial.print(", ");
  // Serial.print(90 + FEMUR_CAL[3]);
  // Serial.print(", ");
  // Serial.print(90 + TIBIA_CAL[3]);
  // Serial.println("]");

  // Serial.print("5: [");
  // Serial.print(90 + COXA_CAL[4]);
  // Serial.print(", ");
  // Serial.print(90 + FEMUR_CAL[4]);
  // Serial.print(", ");
  // Serial.print(90 + TIBIA_CAL[4]);
  // Serial.println("]");

  // Serial.print("6: [");
  // Serial.print(90 + COXA_CAL[5]);
  // Serial.print(", ");
  // Serial.print(90 + FEMUR_CAL[5]);
  // Serial.print(", ");
  // Serial.print(90 + TIBIA_CAL[5]);
  // Serial.println("]");
}

// Print Debug Data
void print_debug() {
  // output IK data
  // Serial.print(int(theta_coxa));
  // Serial.print(",");
  // Serial.print(int(theta_femur));
  // Serial.print(",");
  // Serial.print(int(theta_tibia));
  // Serial.print(",");

  // output XYZ coordinates for all legs
  // for(leg_num=0; leg_num<6; leg_num++)
  // {
  //   Serial.print(int(current_X[leg_num]));
  //   if(leg_num<5) Serial.print(",");
  // }
  // Serial.print("  ");
  // for(leg_num=0; leg_num<6; leg_num++)
  // {
  //   Serial.print(int(current_Y[leg_num]));
  //   if(leg_num<5) Serial.print(",");
  // }
  // Serial.print("  ");
  // for(leg_num=0; leg_num<6; leg_num++)
  // {
  //   Serial.print(int(current_Z[leg_num]));
  //   if(leg_num<5) Serial.print(",");
  // }
  // Serial.print("  \n");

  // display elapsed frame time (ms) and battery voltage (V)
  // currentTime = millis();
  // Serial.print(currentTime - previousTime);
  // Serial.print(",");
  // Serial.print(float(batt_voltage) / 100.0);
  // Serial.print("Mode: ");
  // Serial.print(mode);
  // Serial.print("\tGait: ");
  // Serial.print(gait);
  // Serial.print("\tSpeed: ");
  // Serial.print(gait_speed);
  // Serial.print("\n");
}

void receiveController() {
  while (Serial1.available()) {
    const char c = (char)Serial1.read();

    if (c == '\r') continue;

    if (c == '\n') {
      controlLineBuffer[controlLineIndex] = '\0';
      if (controlLineIndex > 0) processControlLine(controlLineBuffer);
      controlLineIndex = 0;
      continue;
    }

    if (controlLineIndex < sizeof(controlLineBuffer) - 1) {
      controlLineBuffer[controlLineIndex++] = c;
    } else {
      // Discard oversized lines and resynchronize at the next newline.
      controlLineIndex = 0;
    }
  }
}

void resetGaitPhases() {
  for (int i = 0; i < 6; ++i) {
    tripod_case[i] = (i % 2 == 0) ? 1 : 2;
    wave_case[i] = i + 1;
  }
  ripple_case[0] = 2; ripple_case[1] = 6; ripple_case[2] = 4;
  ripple_case[3] = 1; ripple_case[4] = 3; ripple_case[5] = 5;
  tetrapod_case[0] = 1; tetrapod_case[1] = 3; tetrapod_case[2] = 2;
  tetrapod_case[3] = 1; tetrapod_case[4] = 2; tetrapod_case[5] = 3;
  tick = 0;
}

void clearOffsets() {
  capture_offsets = false;
  for (int i = 0; i < 6; ++i) {
    offset_X[i] = 0.0;
    offset_Y[i] = 0.0;
    offset_Z[i] = 0.0;
  }
  leg1_IK_control = true;
  leg6_IK_control = true;
  step_height_multiplier = 1.0;
  z_height_left = 0;
  z_height_right = 0;
}

// WebSocket control frame forwarded by the ESP32:
// C,mode,gait,speed,LX,LY,RX,RY
// Event frame:
// E,ARM | E,STOP | E,HOME | E,CAPTURE | E,CLEAR
void processControlLine(char* line) {
  strncpy(lastUartRxLine, line, sizeof(lastUartRxLine) - 1);
  lastUartRxLine[sizeof(lastUartRxLine) - 1] = '\0';

  if (strncmp(line, "C,", 2) == 0) {
    int values[7];
    uint8_t count = 0;
    char* token = strtok(line, ",");

    while (token != nullptr && count < 8) {
      if (count > 0) values[count - 1] = atoi(token);
      ++count;
      token = strtok(nullptr, ",");
    }

    // 8 CSV fields total: command plus seven integer values.
    if (count != 8 || token != nullptr) return;

    const int requestedMode = values[0];
    const int requestedGait = values[1];
    const int requestedSpeed = values[2];
    const int requestedLX = values[3];
    const int requestedLY = values[4];
    const int requestedRX = values[5];
    const int requestedRY = values[6];

    const bool validMode = (requestedMode == 0 || requestedMode == 1 ||
                            requestedMode == 2 || requestedMode == 3 ||
                            requestedMode == 4 || requestedMode == 99);
    if (!validMode || requestedGait < 0 || requestedGait > 3 ||
        requestedSpeed < 0 || requestedSpeed > 1 ||
        requestedLX < -100 || requestedLX > 100 ||
        requestedLY < -100 || requestedLY > 100 ||
        requestedRX < -100 || requestedRX > 100 ||
        requestedRY < -100 || requestedRY > 100) {
      return;
    }

    const bool movementSelectionChanged =
      (requestedMode != mode) || (requestedGait != gait);

    mode = requestedMode;
    gait = requestedGait;
    gait_speed = requestedSpeed;

    LX = map(requestedLX, -100, 100, 0, 255);
    LY = map(requestedLY, -100, 100, 0, 255);
    RX = map(requestedRX, -100, 100, 0, 255);
    RY = map(requestedRY, -100, 100, 255, 0);

    if (movementSelectionChanged) {
      reset_position = true;
      resetGaitPhases();
    }

    lastControlPacketMs = millis();
    ++controlFramesRxWindow;
    return;
  }

  if (strncmp(line, "E,", 2) != 0) return;
  ++eventFramesRxWindow;
  const char* eventName = line + 2;

  if (strcmp(eventName, "STOP") == 0) {
    // Holds the current servo targets; does not cut servo power.
    robotStopped = true;
    mode = 0;
    LX = LY = RX = RY = 127;
    Serial.println("REMOTE STOP - MOTION HELD");
  } else if (strcmp(eventName, "ARM") == 0) {
    robotStopped = false;
    lastControlPacketMs = millis();
    Serial.println("REMOTE CONTROL ARMED");
  } else if (strcmp(eventName, "HOME") == 0) {
    clearOffsets();
    mode = 0;
    reset_position = true;
    robotStopped = false;
    lastControlPacketMs = millis();
    Serial.println("HOME POSITION REQUESTED");
  } else if (strcmp(eventName, "CAPTURE") == 0) {
    capture_offsets = true;
  } else if (strcmp(eventName, "CLEAR") == 0) {
    clearOffsets();
  }
}

void sendRobotTelemetry() {
  const unsigned long now = millis();
  if (now - lastTelemetryPacketMs < 100) return;
  lastTelemetryPacketMs = now;

  // Refresh analog telemetry at the same 10 Hz rate.
  updatePowerMeasurements();

  // Status frame: T,mode,gait,speed,stopped
  Serial1.print("T,");
  Serial1.print(mode); Serial1.print(',');
  Serial1.print(gait); Serial1.print(',');
  Serial1.print(gait_speed); Serial1.print(',');
  Serial1.println(robotStopped ? 1 : 0);

  // Power frame: P,battery_millivolts,current_milliamps
  const long batteryMillivolts = (long)(batteryVoltageVolts * 1000.0f + 0.5f);
  const long currentMilliamps = (long)(filteredCurrentAmps * 1000.0f + 0.5f);
  Serial1.print("P,");
  Serial1.print(batteryMillivolts);
  Serial1.print(',');
  Serial1.println(currentMilliamps);

  // Servo frame: S,18 angle values in leg/joint order.
  Serial1.print("S");
  for (int leg = 0; leg < 6; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      Serial1.print(',');
      Serial1.print(servos_angles[leg][joint]);
    }
  }
  Serial1.println();
  ++telemetryBundlesTxWindow;
}

// Low-volume diagnostics on the Mega USB Serial port.
// Expected while the browser is connected: RX C ~= 50/s, TX telemetry ~= 10/s.
void printUartDebugSummary() {
  const unsigned long now = millis();
  if (now - lastUartDebugMs < 1000) return;
  lastUartDebugMs = now;

  Serial.print("[UART1] RX control/s=");
  Serial.print(controlFramesRxWindow);
  Serial.print(" events/s=");
  Serial.print(eventFramesRxWindow);
  Serial.print(" TX telemetry/s=");
  Serial.print(telemetryBundlesTxWindow);
  Serial.print(" | last RX: ");
  Serial.println(lastUartRxLine);

  controlFramesRxWindow = 0;
  eventFramesRxWindow = 0;
  telemetryBundlesTxWindow = 0;
}

void print_servos_position() {
  Serial.print("SERVO|");

  for (int leg = 0; leg < 6; leg++) {
    for (int joint = 0; joint < 3; joint++) {
      Serial.print(servos_angles[leg][joint]);

      if (joint < 2) Serial.print(",");
    }

    if (leg < 5) Serial.print("|");
  }

  Serial.println();
}
