// ---------------------------------------------------------------------------
// motor_control.ino
// Firmware for the 3-finger gripper motor driver (6 joint actuators).
//
// Talks to raspberry_pi_node.py over USB serial with a tiny ASCII protocol:
//   PC -> MCU :  "T,t0,t1,t2,t3,t4,t5\n"   torque/effort command per joint
//   MCU -> PC :  "P,q0,q1,q2,q3,q4,q5\n"   measured joint angle [rad], 50 Hz
//   PC -> MCU :  "E,1\n" / "E,0\n"          e-stop engage / release
//
// Two build variants are provided; pick one with the USE_DYNAMIXEL flag:
//   * USE_DYNAMIXEL = 1 : Robotis XL-330/XM servos on a half-duplex TTL bus
//                         (current-based control approximates joint torque).
//   * USE_DYNAMIXEL = 0 : Hobby servos (PWM position) with a feed-forward map
//                         from desired effort to a position increment.
//
// SAFETY: hardware e-stop on pin ESTOP_PIN (active-low, INPUT_PULLUP); a
// command watchdog that releases the hand if the PC goes silent; and per-joint
// soft limits. NOT yet validated on hardware — verify pin map and servo IDs.
//
// License: MIT
// ---------------------------------------------------------------------------
#define USE_DYNAMIXEL 0          // 0 = hobby servos (PWM), 1 = Dynamixel TTL

#define N_JOINTS        6
#define ESTOP_PIN       2        // active-low e-stop button
#define LED_PIN         13
#define CMD_TIMEOUT_MS  500      // watchdog: release if no command in this time
#define LOOP_HZ         50

// Soft joint limits [rad] — must match the mechanism and the MuJoCo model.
const float Q_MIN[N_JOINTS] = {-0.20, -0.10, -0.20, -0.10, -0.20, -0.10};
const float Q_MAX[N_JOINTS] = { 1.60,  1.70,  1.60,  1.70,  1.60,  1.70};
const float MAX_EFFORT      = 2.5;   // N*m, matches actuator ctrlrange

float q_meas[N_JOINTS];              // measured joint angle [rad]
float effort_cmd[N_JOINTS];          // commanded effort [N*m]
unsigned long last_cmd_ms = 0;
bool estop = false;

// ---------------------------------------------------------------------------
#if USE_DYNAMIXEL
  #include <Dynamixel2Arduino.h>
  // Wiring: half-duplex TTL on Serial1, direction pin 22 (board dependent).
  Dynamixel2Arduino dxl(Serial1, 22);
  const uint8_t DXL_ID[N_JOINTS] = {1, 2, 3, 4, 5, 6};
  using namespace ControlTableItem;

  void motorsBegin() {
    dxl.begin(1000000);
    dxl.setPortProtocolVersion(2.0);
    for (int i = 0; i < N_JOINTS; i++) {
      dxl.torqueOff(DXL_ID[i]);
      dxl.setOperatingMode(DXL_ID[i], OP_CURRENT);  // current ~ torque
      dxl.torqueOn(DXL_ID[i]);
    }
  }
  float readJoint(int i) {
    // ticks -> rad (XL-330: 4096 ticks / 2*pi), centred at 2048.
    float ticks = dxl.getPresentPosition(DXL_ID[i]);
    return (ticks - 2048.0) * (2.0 * PI / 4096.0);
  }
  void writeJoint(int i, float effort) {
    // Map effort [N*m] -> goal current [mA] (linear, servo-specific gain).
    float mA = constrain(effort * 350.0, -1500.0, 1500.0);
    dxl.setGoalCurrent(DXL_ID[i], mA);
  }
  void releaseAll() { for (int i=0;i<N_JOINTS;i++) dxl.setGoalCurrent(DXL_ID[i],0); }

#else  // ---- hobby-servo PWM variant ----
  #include <Servo.h>
  Servo servo[N_JOINTS];
  const uint8_t SERVO_PIN[N_JOINTS] = {3, 5, 6, 9, 10, 11};
  float q_cmd[N_JOINTS];               // integrated position command [rad]

  void motorsBegin() {
    for (int i = 0; i < N_JOINTS; i++) {
      servo[i].attach(SERVO_PIN[i]);
      q_cmd[i] = 0.0;
    }
  }
  float readJoint(int i) { return q_cmd[i]; }   // open-loop estimate
  void writeJoint(int i, float effort) {
    // Effort -> small position increment (admittance-like), then to microseconds.
    q_cmd[i] += 0.0008 * effort;
    q_cmd[i] = constrain(q_cmd[i], Q_MIN[i], Q_MAX[i]);
    int us = (int)(1500 + q_cmd[i] * (1000.0 / PI));  // ~1.5ms centre
    servo[i].writeMicroseconds(constrain(us, 1000, 2000));
  }
  void releaseAll() { for (int i=0;i<N_JOINTS;i++){ q_cmd[i]*=0.9; writeJoint(i,0);} }
#endif
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(1000000);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  motorsBegin();
  for (int i = 0; i < N_JOINTS; i++) { effort_cmd[i] = 0; q_meas[i] = 0; }
  last_cmd_ms = millis();
}

void parseCommand(const String &line) {
  if (line.startsWith("T,")) {
    int idx = 2, j = 0;
    while (j < N_JOINTS && idx > 0) {
      int comma = line.indexOf(',', idx);
      String tok = (comma < 0) ? line.substring(idx) : line.substring(idx, comma);
      effort_cmd[j++] = constrain(tok.toFloat(), -MAX_EFFORT, MAX_EFFORT);
      idx = (comma < 0) ? -1 : comma + 1;
    }
    last_cmd_ms = millis();
  } else if (line.startsWith("E,")) {
    estop = (line.charAt(2) == '1');
  }
}

void loop() {
  static unsigned long next = 0;

  // --- read serial commands (non-blocking) ---
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    parseCommand(line);
  }

  // --- fixed-rate control + telemetry ---
  unsigned long now = millis();
  if (now < next) return;
  next = now + (1000 / LOOP_HZ);

  bool estop_hw = (digitalRead(ESTOP_PIN) == LOW);
  bool watchdog = (now - last_cmd_ms) > CMD_TIMEOUT_MS;
  bool safe_stop = estop || estop_hw;
  digitalWrite(LED_PIN, safe_stop ? HIGH : LOW);

  for (int i = 0; i < N_JOINTS; i++) {
    q_meas[i] = readJoint(i);
    if (safe_stop) { /* hold zero effort */ }
    else if (watchdog) { writeJoint(i, 0.0); }   // fail-safe release
    else { writeJoint(i, effort_cmd[i]); }
  }
  if (safe_stop) releaseAll();

  // --- telemetry: "P,q0,...,q5" ---
  Serial.print("P");
  for (int i = 0; i < N_JOINTS; i++) { Serial.print(','); Serial.print(q_meas[i], 4); }
  Serial.print('\n');
}
