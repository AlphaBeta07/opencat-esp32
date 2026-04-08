/*
 * ============================================================
 *  RobotDog Firmware  –  ESP32-C3 Super Mini + PCA9685
 * ============================================================
 *
 *  Control via:
 *    • USB Serial  (115200 baud)
 *    • Bluetooth Serial ("RobotDog" device name)
 *
 *  Commands (case-insensitive):
 *    FORWARD   – continuous walking gait forward
 *    SPIN_LEFT  – continuous spin-turn left
 *    SPIN_RIGHT – continuous spin-turn right
 *    STAND     – trick: rise to stand pose
 *    CROUCH    – trick: lower to crouch pose
 *    PUSHUP    – trick: several push-up reps
 *    DANCE     – trick: side-to-side dance
 *    WORM      – trick: worm/peristaltic crawl
 *    JUMP      – trick: jump animation
 *    STOP      – halt and hold current pose
 *    HELP      – list commands
 *
 *  Leg / servo layout (PCA9685 channels):
 *
 *      Front-Left  (FL)          Front-Right  (FR)
 *        ch 0 = shoulder (hip)     ch 2 = shoulder (hip)
 *        ch 1 = knee               ch 3 = knee
 *
 *      Rear-Left   (RL)          Rear-Right   (RR)
 *        ch 4 = shoulder (hip)     ch 6 = shoulder (hip)
 *        ch 5 = knee               ch 7 = knee
 *
 *  Positive shoulder angle  → leg swings forward
 *  Negative shoulder angle  → leg swings backward
 *  High knee angle          → leg lifts (knee bends up)
 *  Low  knee angle          → leg extends (straight down)
 *
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BluetoothSerial.h"

// ============================================================
//  ██████╗  ██████╗ ███╗   ██╗███████╗████████╗███████╗
//  ██╔════╝ ██╔═══██╗████╗  ██║██╔════╝╚══██╔══╝██╔════╝
//  ██║      ██║   ██║██╔██╗ ██║███████╗   ██║   ███████╗
//  ██║      ██║   ██║██║╚██╗██║╚════██║   ██║   ╚════██║
//  ╚██████╗ ╚██████╔╝██║ ╚████║███████║   ██║   ███████║
//   ╚═════╝  ╚═════╝ ╚═╝  ╚═══╝╚══════╝   ╚═╝   ╚══════╝
// ============================================================

// --- PCA9685 PWM pulse widths (microseconds) ----------------
// Measure your actual servos; typical SG90 = 500–2400 µs
constexpr uint16_t SERVO_MIN_US   = 500;   // pulse width for 0°
constexpr uint16_t SERVO_MAX_US   = 2400;  // pulse width for 180°
constexpr float    SERVO_FREQ_HZ  = 50.0f; // PWM frequency

// --- Neutral (rest) angles for each channel (degrees) -------
// Tune these until the dog stands level on all four legs.
// Index matches PCA9685 channel number.
constexpr int8_t SERVO_NEUTRAL[8] = {
  90,   // ch0  FL shoulder
  90,   // ch1  FL knee
  90,   // ch2  FR shoulder
  90,   // ch3  FR knee
  90,   // ch4  RL shoulder
  90,   // ch5  RL knee
  90,   // ch6  RR shoulder
  90,   // ch7  RR knee
};

// --- Servo direction correction ------------------------------
// Set -1 for channels where mechanical mounting reverses direction
constexpr int8_t SERVO_DIR[8] = {
   1,   // ch0  FL shoulder
   1,   // ch1  FL knee
  -1,   // ch2  FR shoulder  (mirrored)
  -1,   // ch3  FR knee      (mirrored)
   1,   // ch4  RL shoulder
   1,   // ch5  RL knee
  -1,   // ch6  RR shoulder  (mirrored)
  -1,   // ch7  RR knee      (mirrored)
};

// --- Walking gait parameters --------------------------------
constexpr uint16_t WALK_STEP_MS     = 120;  // ms per gait sub-step
constexpr int8_t   WALK_AMPLITUDE   = 25;   // shoulder swing ±degrees
constexpr int8_t   WALK_LIFT        = 30;   // knee lift degrees above neutral

// --- Trick animation parameters -----------------------------
constexpr uint16_t TRICK_STEP_MS    = 80;   // ms per trick sub-step
constexpr int8_t   STAND_KNEE_ANGLE = 60;   // knee angle for tall stand
constexpr int8_t   CROUCH_KNEE_ANGLE= 130;  // knee angle for deep crouch
constexpr uint8_t  PUSHUP_REPS      = 4;    // number of push-up repetitions
constexpr int8_t   DANCE_SWING      = 20;   // shoulder swing for dance
constexpr uint8_t  DANCE_CYCLES     = 4;    // full side-to-side cycles
constexpr uint8_t  WORM_CYCLES      = 3;    // peristaltic crawl cycles
constexpr int8_t   JUMP_CROUCH_KNEE = 140;  // deep crouch before jump
constexpr int8_t   JUMP_EXT_KNEE    = 50;   // fully extended knee during jump

// --- I2C pins (ESP32-C3 Super Mini default) -----------------
constexpr uint8_t  I2C_SDA_PIN      = 8;
constexpr uint8_t  I2C_SCL_PIN      = 9;

// --- Bluetooth device name ----------------------------------
constexpr char     BT_DEVICE_NAME[] = "RobotDog";


// ============================================================
//  GLOBALS
// ============================================================

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
BluetoothSerial SerialBT;

// Current logical pose: offset from neutral for each channel (-90..+90)
int8_t currentPose[8] = {0};

// Gait state
enum class Mode { IDLE, WALK_FORWARD, SPIN_LEFT, SPIN_RIGHT };
volatile Mode currentMode = Mode::IDLE;


// ============================================================
//  SERVO HELPERS
// ============================================================

/** Convert degrees (0–180) to PCA9685 tick count */
uint16_t degreesToTicks(uint8_t degrees) {
  float usPerTick = 1000000.0f / (SERVO_FREQ_HZ * 4096.0f);
  float us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * degrees / 180.0f;
  return (uint16_t)(us / usPerTick);
}

/**
 * Set a servo channel to an absolute angle (0–180°).
 * Clamps to valid range automatically.
 */
void setServoAngle(uint8_t ch, int16_t angle) {
  angle = constrain(angle, 0, 180);
  pwm.setPWM(ch, 0, degreesToTicks((uint8_t)angle));
}

/**
 * Set a servo channel using an offset from its neutral position.
 * Positive offset direction is corrected per SERVO_DIR[].
 *
 *  ch     – PCA9685 channel (0-7)
 *  offset – degrees offset from neutral (negative = opposite direction)
 */
void setServoOffset(uint8_t ch, int8_t offset) {
  int16_t angle = SERVO_NEUTRAL[ch] + SERVO_DIR[ch] * offset;
  setServoAngle(ch, angle);
  currentPose[ch] = offset;
}

/** Apply an entire 8-channel pose snapshot (offsets from neutral) */
void applyPose(const int8_t pose[8]) {
  for (uint8_t i = 0; i < 8; i++) {
    setServoOffset(i, pose[i]);
  }
}

/** Move all servos back to neutral (0 offset) */
void poseNeutral() {
  static const int8_t neutral[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  applyPose(neutral);
}

/**
 * Smooth linear interpolation from current pose to a target pose.
 * steps  – number of intermediate frames
 * stepMs – delay between frames
 */
void interpolateTo(const int8_t target[8], uint8_t steps, uint16_t stepMs) {
  for (uint8_t s = 1; s <= steps; s++) {
    for (uint8_t ch = 0; ch < 8; ch++) {
      int8_t val = (int8_t)(currentPose[ch] +
                   (int16_t)(target[ch] - currentPose[ch]) * s / steps);
      setServoOffset(ch, val);
    }
    delay(stepMs);
  }
}


// ============================================================
//  WALKING GAITS
// ============================================================

/*
 *  Diagonal gait (trot): FL+RR move together, FR+RL move together.
 *
 *  Phase A: FL+RR swing forward / lift knee
 *           FR+RL push backward / ground contact
 *  Phase B: FR+RL swing forward / lift knee
 *           FL+RR push backward / ground contact
 *
 *  Channels:
 *    shoulder: ch0(FL) ch2(FR) ch4(RL) ch6(RR)
 *    knee:     ch1(FL) ch3(FR) ch5(RL) ch7(RR)
 */

// Channel index aliases for readability
constexpr uint8_t FL_SH = 0, FL_KN = 1;
constexpr uint8_t FR_SH = 2, FR_KN = 3;
constexpr uint8_t RL_SH = 4, RL_KN = 5;
constexpr uint8_t RR_SH = 6, RR_KN = 7;

/**
 * Execute one complete trot cycle (two half-steps).
 *
 *  fwdAmp   – forward amplitude for shoulders (+ = forward)
 *  spinBias – extra offset added to left-side shoulders,
 *             subtracted from right-side (creates spin-turn)
 */
void trotCycle(int8_t fwdAmp, int8_t spinBias) {
  // ---- Phase A: FL+RR lift & swing forward ----
  // Lift diagonal pair
  setServoOffset(FL_KN,  WALK_LIFT);
  setServoOffset(RR_KN,  WALK_LIFT);
  setServoOffset(FR_KN, -WALK_LIFT / 2);
  setServoOffset(RL_KN, -WALK_LIFT / 2);
  delay(WALK_STEP_MS / 2);

  // Swing
  setServoOffset(FL_SH,  fwdAmp + spinBias);
  setServoOffset(RR_SH,  fwdAmp - spinBias);
  setServoOffset(FR_SH, -fwdAmp + spinBias);
  setServoOffset(RL_SH, -fwdAmp - spinBias);

  // Set down
  setServoOffset(FL_KN, 0);
  setServoOffset(RR_KN, 0);
  delay(WALK_STEP_MS / 2);

  // ---- Phase B: FR+RL lift & swing forward ----
  setServoOffset(FR_KN,  WALK_LIFT);
  setServoOffset(RL_KN,  WALK_LIFT);
  setServoOffset(FL_KN, -WALK_LIFT / 2);
  setServoOffset(RR_KN, -WALK_LIFT / 2);
  delay(WALK_STEP_MS / 2);

  setServoOffset(FR_SH,  fwdAmp + spinBias);
  setServoOffset(RL_SH,  fwdAmp - spinBias);
  setServoOffset(FL_SH, -fwdAmp + spinBias);
  setServoOffset(RR_SH, -fwdAmp - spinBias);

  setServoOffset(FR_KN, 0);
  setServoOffset(RL_KN, 0);
  delay(WALK_STEP_MS / 2);
}


// ============================================================
//  TRICK ANIMATIONS
// ============================================================

/** Stand up tall */
void trickStand() {
  int8_t pose[8];
  // Zero all shoulders, extend knees to stand angle
  for (uint8_t i = 0; i < 8; i++) pose[i] = 0;
  pose[FL_KN] = pose[FR_KN] = pose[RL_KN] = pose[RR_KN] =
      (int8_t)(-STAND_KNEE_ANGLE + 90);  // offset from neutral 90°
  // Actually encode as simple offset: negative offset = more extended
  pose[FL_KN] = STAND_KNEE_ANGLE - 90;
  pose[FR_KN] = STAND_KNEE_ANGLE - 90;
  pose[RL_KN] = STAND_KNEE_ANGLE - 90;
  pose[RR_KN] = STAND_KNEE_ANGLE - 90;
  interpolateTo(pose, 8, TRICK_STEP_MS);
  delay(300);
}

/** Crouch low */
void trickCrouch() {
  int8_t pose[8] = {0};
  int8_t kneeOffset = CROUCH_KNEE_ANGLE - 90; // offset from 90° neutral
  pose[FL_KN] = kneeOffset;
  pose[FR_KN] = kneeOffset;
  pose[RL_KN] = kneeOffset;
  pose[RR_KN] = kneeOffset;
  interpolateTo(pose, 8, TRICK_STEP_MS);
  delay(400);
}

/** Push-ups */
void trickPushup() {
  int8_t low[8]  = {0};
  int8_t high[8] = {0};
  int8_t crouchOff = CROUCH_KNEE_ANGLE - 90;
  int8_t standOff  = STAND_KNEE_ANGLE  - 90;

  low[FL_KN]  = low[FR_KN]  = low[RL_KN]  = low[RR_KN]  = crouchOff;
  high[FL_KN] = high[FR_KN] = high[RL_KN] = high[RR_KN] = standOff;

  // Only front legs do the "push"; rear stays fixed (simulate)
  for (uint8_t rep = 0; rep < PUSHUP_REPS; rep++) {
    // Lower front
    int8_t midLow[8] = {0};
    midLow[FL_KN] = crouchOff;
    midLow[FR_KN] = crouchOff;
    midLow[RL_KN] = standOff;
    midLow[RR_KN] = standOff;
    interpolateTo(midLow, 5, TRICK_STEP_MS);
    delay(80);

    // Push up front
    int8_t midHigh[8] = {0};
    midHigh[FL_KN] = standOff;
    midHigh[FR_KN] = standOff;
    midHigh[RL_KN] = standOff;
    midHigh[RR_KN] = standOff;
    interpolateTo(midHigh, 5, TRICK_STEP_MS);
    delay(80);
  }
  poseNeutral();
}

/** Side-to-side dance */
void trickDance() {
  for (uint8_t c = 0; c < DANCE_CYCLES; c++) {
    // Lean left: raise right legs, lower left
    int8_t left[8] = {0};
    left[FR_SH] =  DANCE_SWING;
    left[RR_SH] =  DANCE_SWING;
    left[FL_SH] = -DANCE_SWING;
    left[RL_SH] = -DANCE_SWING;
    left[FR_KN] =  15;
    left[RR_KN] =  15;
    interpolateTo(left, 6, TRICK_STEP_MS);
    delay(120);

    // Lean right
    int8_t right[8] = {0};
    right[FL_SH] =  DANCE_SWING;
    right[RL_SH] =  DANCE_SWING;
    right[FR_SH] = -DANCE_SWING;
    right[RR_SH] = -DANCE_SWING;
    right[FL_KN] =  15;
    right[RL_KN] =  15;
    interpolateTo(right, 6, TRICK_STEP_MS);
    delay(120);
  }
  poseNeutral();
}

/** Worm / peristaltic crawl */
void trickWorm() {
  for (uint8_t c = 0; c < WORM_CYCLES; c++) {
    // 1. Rear crouches, front extends (body bunches at rear)
    int8_t phase1[8] = {0};
    phase1[RL_KN] =  CROUCH_KNEE_ANGLE - 90;
    phase1[RR_KN] =  CROUCH_KNEE_ANGLE - 90;
    phase1[FL_KN] =  STAND_KNEE_ANGLE  - 90;
    phase1[FR_KN] =  STAND_KNEE_ANGLE  - 90;
    phase1[FL_SH] =  WALK_AMPLITUDE;
    phase1[FR_SH] =  WALK_AMPLITUDE;
    interpolateTo(phase1, 8, TRICK_STEP_MS);
    delay(100);

    // 2. Rear extends, pulls body forward
    int8_t phase2[8] = {0};
    phase2[RL_KN] =  STAND_KNEE_ANGLE  - 90;
    phase2[RR_KN] =  STAND_KNEE_ANGLE  - 90;
    phase2[FL_KN] =  CROUCH_KNEE_ANGLE - 90;
    phase2[FR_KN] =  CROUCH_KNEE_ANGLE - 90;
    phase2[RL_SH] =  WALK_AMPLITUDE;
    phase2[RR_SH] =  WALK_AMPLITUDE;
    interpolateTo(phase2, 8, TRICK_STEP_MS);
    delay(100);

    // 3. All legs neutral
    poseNeutral();
    delay(80);
  }
}

/** Jump */
void trickJump() {
  // 1. Wind-up crouch
  int8_t crouch[8] = {0};
  crouch[FL_KN] = JUMP_CROUCH_KNEE - 90;
  crouch[FR_KN] = JUMP_CROUCH_KNEE - 90;
  crouch[RL_KN] = JUMP_CROUCH_KNEE - 90;
  crouch[RR_KN] = JUMP_CROUCH_KNEE - 90;
  interpolateTo(crouch, 6, TRICK_STEP_MS);
  delay(100);

  // 2. Explosive extension (simulates push-off)
  int8_t extend[8] = {0};
  extend[FL_KN] = JUMP_EXT_KNEE - 90;
  extend[FR_KN] = JUMP_EXT_KNEE - 90;
  extend[RL_KN] = JUMP_EXT_KNEE - 90;
  extend[RR_KN] = JUMP_EXT_KNEE - 90;
  interpolateTo(extend, 3, 20);  // fast!

  // 3. Tuck in air
  int8_t tuck[8] = {0};
  tuck[FL_KN] = 30;
  tuck[FR_KN] = 30;
  tuck[RL_KN] = 30;
  tuck[RR_KN] = 30;
  interpolateTo(tuck, 3, 25);
  delay(80);  // "air time"

  // 4. Land and absorb
  interpolateTo(crouch, 4, 30);
  delay(100);

  // 5. Recover to neutral
  poseNeutral();
  delay(200);
}


// ============================================================
//  COMMAND PROCESSING
// ============================================================

void printHelp(Stream &s) {
  s.println(F("============================="));
  s.println(F("  RobotDog Commands"));
  s.println(F("============================="));
  s.println(F("  FORWARD    - walk forward"));
  s.println(F("  SPIN_LEFT  - spin left"));
  s.println(F("  SPIN_RIGHT - spin right"));
  s.println(F("  STOP       - stop & hold"));
  s.println(F("  STAND      - stand tall"));
  s.println(F("  CROUCH     - crouch low"));
  s.println(F("  PUSHUP     - do push-ups"));
  s.println(F("  DANCE      - side-to-side"));
  s.println(F("  WORM       - worm crawl"));
  s.println(F("  JUMP       - jump!"));
  s.println(F("  HELP       - this list"));
  s.println(F("============================="));
}

void handleCommand(const String &raw) {
  String cmd = raw;
  cmd.trim();
  cmd.toUpperCase();

  // Echo to both ports
  Serial.print(F("[CMD] ")); Serial.println(cmd);
  SerialBT.print(F("[CMD] ")); SerialBT.println(cmd);

  if (cmd == "FORWARD") {
    currentMode = Mode::WALK_FORWARD;
    Serial.println(F(">> Walking forward"));
    SerialBT.println(F(">> Walking forward"));
  }
  else if (cmd == "SPIN_LEFT") {
    currentMode = Mode::SPIN_LEFT;
    Serial.println(F(">> Spinning left"));
    SerialBT.println(F(">> Spinning left"));
  }
  else if (cmd == "SPIN_RIGHT") {
    currentMode = Mode::SPIN_RIGHT;
    Serial.println(F(">> Spinning right"));
    SerialBT.println(F(">> Spinning right"));
  }
  else if (cmd == "STOP") {
    currentMode = Mode::IDLE;
    poseNeutral();
    Serial.println(F(">> Stopped"));
    SerialBT.println(F(">> Stopped"));
  }
  else if (cmd == "STAND") {
    currentMode = Mode::IDLE;
    trickStand();
    Serial.println(F(">> Stand done"));
    SerialBT.println(F(">> Stand done"));
  }
  else if (cmd == "CROUCH") {
    currentMode = Mode::IDLE;
    trickCrouch();
    Serial.println(F(">> Crouch done"));
    SerialBT.println(F(">> Crouch done"));
  }
  else if (cmd == "PUSHUP") {
    currentMode = Mode::IDLE;
    trickPushup();
    Serial.println(F(">> Push-ups done"));
    SerialBT.println(F(">> Push-ups done"));
  }
  else if (cmd == "DANCE") {
    currentMode = Mode::IDLE;
    trickDance();
    Serial.println(F(">> Dance done"));
    SerialBT.println(F(">> Dance done"));
  }
  else if (cmd == "WORM") {
    currentMode = Mode::IDLE;
    trickWorm();
    Serial.println(F(">> Worm done"));
    SerialBT.println(F(">> Worm done"));
  }
  else if (cmd == "JUMP") {
    currentMode = Mode::IDLE;
    trickJump();
    Serial.println(F(">> Jump done"));
    SerialBT.println(F(">> Jump done"));
  }
  else if (cmd == "HELP") {
    printHelp(Serial);
    printHelp(SerialBT);
  }
  else if (cmd.length() > 0) {
    Serial.print(F("Unknown command: ")); Serial.println(cmd);
    SerialBT.print(F("Unknown command: ")); SerialBT.println(cmd);
  }
}

/** Read a newline-terminated command from a Stream, non-blocking */
String readLine(Stream &s) {
  static String usbBuf = "";
  static String  btBuf = "";

  String *buf = (&s == &Serial) ? &usbBuf : &btBuf;

  while (s.available()) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (buf->length() > 0) {
        String line = *buf;
        buf->clear();
        return line;
      }
    } else {
      *buf += c;
    }
  }
  return "";
}


// ============================================================
//  SETUP & LOOP
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F("\n== RobotDog booting =="));

  // I2C
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  // PCA9685
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);   // internal 27 MHz oscillator
  pwm.setPWMFreq(SERVO_FREQ_HZ);
  delay(10);

  // Move all servos to neutral
  poseNeutral();
  Serial.println(F("Servos initialised to neutral"));

  // Bluetooth
  if (!SerialBT.begin(BT_DEVICE_NAME)) {
    Serial.println(F("BT init failed!"));
  } else {
    Serial.print(F("Bluetooth ready as \""));
    Serial.print(BT_DEVICE_NAME);
    Serial.println(F("\""));
  }

  printHelp(Serial);
  Serial.println(F("Ready.\n"));
}

void loop() {
  // --- Check for incoming commands ---
  String usbCmd = readLine(Serial);
  if (usbCmd.length() > 0) handleCommand(usbCmd);

  String btCmd = readLine(SerialBT);
  if (btCmd.length() > 0) handleCommand(btCmd);

  // --- Execute continuous gait if active ---
  switch (currentMode) {
    case Mode::WALK_FORWARD:
      trotCycle(WALK_AMPLITUDE, 0);
      break;

    case Mode::SPIN_LEFT:
      // Spin: both sides swing same direction → robot spins
      trotCycle(0, WALK_AMPLITUDE);
      break;

    case Mode::SPIN_RIGHT:
      trotCycle(0, -WALK_AMPLITUDE);
      break;

    case Mode::IDLE:
    default:
      delay(10); // nothing to do, yield
      break;
  }
}
