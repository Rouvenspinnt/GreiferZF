#include <MobaTools.h>

// ---- SERIELLE AUSGABE ----
// Pin 1 (TX0) ist der Sendepin der seriellen Schnittstelle. Solange der
// Reset-Taster an Pin 1 haengt, muss die serielle Ausgabe aus sein (0).
// Zum Debuggen am PC auf 1 stellen - dann funktioniert der Reset-Taster nicht.
#define DEBUG_SERIAL 0
#if DEBUG_SERIAL
  #define LOG(x)   Serial.print(x)
  #define LOGLN(x) Serial.println(x)
#else
  #define LOG(x)
  #define LOGLN(x)
#endif

// ---- PIN DEFINITIONS ----
// X Axis
const uint8_t X_STEP = 54, X_DIR = 55, X_EN = 38;
// Y Axis
const uint8_t Y_STEP = 60, Y_DIR = 61, Y_EN = 56;
// Z Axis
const uint8_t Z_STEP = 46, Z_DIR = 48, Z_EN = 62;
// K Axis (Claw)
const uint8_t K_STEP = 26, K_DIR = 28, K_EN = 24;
// ---- MOTOR SPECIFICATIONS ----
const int STEPS_PER_REV = 200;
const int MICROSTEPS_PER_REV = 1600;
MoToStepper stepX(STEPS_PER_REV, STEPDIR);
MoToStepper stepY(STEPS_PER_REV, STEPDIR);
MoToStepper stepZ(STEPS_PER_REV, STEPDIR);

// ---- MOTOR SPEEDS ----
const int X_SPEED = 2500; //1500
const int Y_SPEED = 2500; //1500
const int Z_SPEED = 1000;
const int K_SPEED = 2000;

// ---- JOYSTICK BUTTONS ----
const uint8_t BTN_XRIGHT = 42;
const uint8_t BTN_XLEFT = 40;
const uint8_t BTN_YUP = 64;
const uint8_t BTN_YDOWN = 44;

// ---- CONTROL BUTTON ----
const uint8_t BTN_DOWN = 59;

// ---- RESET BUTTON ----
// Taster zwischen Pin 1 und GND (interner Pullup, gedrueckt = LOW).
// Stoppt alle Motoren und startet neu wie nach dem Einschalten (Z faehrt hoch).
const uint8_t BTN_RESET = 1;
const unsigned long RESET_DEBOUNCE_TIME = 50;

// ---- ENDSTOP SENSORS ----
const uint8_t X_MIN_ENDSTOP = 3;
const uint8_t X_MAX_ENDSTOP = 2;
const uint8_t Y_RE_MIN_ENDSTOP = 15;
const uint8_t Y_RE_MAX_ENDSTOP = 14;
const uint8_t Y_LI_MIN_ENDSTOP = 66;
const uint8_t Y_LI_MAX_ENDSTOP = 65;
const uint8_t Z_ENDSTOP = 18;

// ---- SEQUENCE TIMING ----
const unsigned long Z_DROP_TIME = 3500;
const unsigned long K_CLOSE_TIME = 7000;
const unsigned long Z_STABILIZE_TIME = 300;
const unsigned long Z_PULL_UP_TIME = 8000;
const unsigned long K_OPEN_TIME = 4000;
const unsigned long FINAL_WAIT_TIME = 1000;

// ---- K MOTOR PULSE CONTROL ----
volatile int k_direction = 0;
volatile unsigned long k_pulse_interval = 0;
volatile unsigned long k_last_pulse_time = 0;

// ---- SEQUENCE STATE MACHINE ----
enum SequenceState {
  IDLE,
  Z_PULLUP_INIT,
  XY_HOME_INIT,
  Z_DROP,
  K_CLOSE,
  Z_STABILIZE,
  Z_PULL_UP,
  XY_RETURN_TO_HOME,
  K_OPEN,
  FINAL_WAIT
};
SequenceState currentState = Z_PULLUP_INIT;
unsigned long stateStartTime = 0;
bool lastButtonState = HIGH;
unsigned long lastButtonReleaseTime = 0;
unsigned long resetLowSince = 0;   // seit wann der Reset-Taster LOW ist
bool resetHandled = false;         // Reset fuer diesen Tastendruck schon ausgefuehrt

// ---- FUNCTION DECLARATIONS ----
void handleJoystickControl(bool xMinHit, bool xMaxHit, bool yMinHitR, bool yMaxHitR,
                           bool yMinHitL, bool yMaxHitL);
void handleSequence(bool xMinHit, bool yMaxHitL, bool zHit);
void transitionToState(SequenceState newState);
unsigned long getStateElapsedTime();
void moveK(int direction, int speed);
void stopK();
void pulseKMotor();
bool resetPressed();
void doReset();

// ============================================================================
// SETUP
// ============================================================================

void setup() {
#if DEBUG_SERIAL
  Serial.begin(9600);
#else
  // Pin 1 als Eingang fuer den Reset-Taster (UART bleibt aus)
  pinMode(BTN_RESET, INPUT_PULLUP);
#endif
  LOGLN("\n\n=== Claw Machine Starting ===");
  LOGLN("XYZ Motors: ST4118L1804-A (NEMA 17)");
  LOGLN("K Motor: Astrosyn NEMA 11 (Direct Pulse Control)");
  LOGLN("Power Supply: 15V 5A\n");
  // Initialize enable pins (LOW = enabled)
  pinMode(X_EN, OUTPUT);
  pinMode(Y_EN, OUTPUT);
  pinMode(Z_EN, OUTPUT);
  pinMode(K_EN, OUTPUT);
  digitalWrite(X_EN, LOW);
  digitalWrite(Y_EN, LOW);
  digitalWrite(Z_EN, LOW); // start with Z held (braked)
  digitalWrite(K_EN, LOW);
  // Initialize K motor control pins
  pinMode(K_STEP, OUTPUT);
  pinMode(K_DIR, OUTPUT);
  digitalWrite(K_STEP, LOW);
  digitalWrite(K_DIR, LOW);
  delay(100);
  // Attach XYZ stepper motors
  stepX.attach(X_STEP, X_DIR);
  stepY.attach(Y_STEP, Y_DIR);
  stepZ.attach(Z_STEP, Z_DIR);
  // Set XYZ motor speeds
  stepX.setSpeed(X_SPEED);
  stepY.setSpeed(Y_SPEED);
  stepZ.setSpeed(Z_SPEED);
  LOG("X Speed: ");
  LOG(X_SPEED);
  LOGLN(" steps/sec");
  LOG("Y Speed: ");
  LOG(Y_SPEED);
  LOGLN(" steps/sec");
  LOG("Z Speed: ");
  LOG(Z_SPEED);
  LOGLN(" steps/sec");
  LOG("K Speed: ");
  LOG(K_SPEED);
  LOGLN(" steps/sec (Direct Pulse Control)\n");
  LOGLN("=== SEQUENCE TIMING ===");
  LOG("Z_DROP_TIME: ");
  LOG(Z_DROP_TIME);
  LOGLN(" ms");
  LOG("K_CLOSE_TIME: ");
  LOG(K_CLOSE_TIME);
  LOGLN(" ms");
  LOG("K_OPEN_TIME: ");
  LOG(K_OPEN_TIME);
  LOGLN(" ms");
  LOG("FINAL_WAIT_TIME: ");
  LOG(FINAL_WAIT_TIME);
  LOGLN(" ms\n");
  // Initialize joystick buttons
  pinMode(BTN_XRIGHT, INPUT_PULLUP);
  pinMode(BTN_XLEFT, INPUT_PULLUP);
  pinMode(BTN_YUP, INPUT_PULLUP);
  pinMode(BTN_YDOWN, INPUT_PULLUP);
  pinMode(BTN_DOWN, INPUT_PULLUP);
  // Initialize endstop sensors
  pinMode(X_MIN_ENDSTOP, INPUT_PULLUP);
  pinMode(X_MAX_ENDSTOP, INPUT_PULLUP);
  pinMode(Y_RE_MIN_ENDSTOP, INPUT_PULLUP);
  pinMode(Y_RE_MAX_ENDSTOP, INPUT_PULLUP);
  pinMode(Y_LI_MIN_ENDSTOP, INPUT_PULLUP);
  pinMode(Y_LI_MAX_ENDSTOP, INPUT_PULLUP);
  pinMode(Z_ENDSTOP, INPUT_PULLUP);
  // Set initial motor directions
  stepX.rotate(0);
  stepY.rotate(0);
  stepZ.rotate(-1);  // Set to pull up direction initially
  LOGLN("Setup complete! Homing: Z hoch, dann X/Y in Home-Position.\n");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
#if !DEBUG_SERIAL
  // ---- RESET BUTTON (hat Vorrang vor allem anderen) ----
  if (resetPressed()) {
    doReset();
    return;
  }
#endif
  // ---- PULSE K MOTOR ----
  pulseKMotor();
  // ---- READ ENDSTOP SENSORS ----
  // X-Endschalter sind Oeffner (normally closed) gegen GND:
  // nicht betaetigt = geschlossen = LOW, betaetigt = offen = HIGH.
  // Kabelbruch liest ebenfalls HIGH -> X bleibt sicher stehen.
  bool xMinHit = (digitalRead(X_MIN_ENDSTOP) == HIGH);
  bool xMaxHit = (digitalRead(X_MAX_ENDSTOP) == HIGH);
  bool yMinHitR = (digitalRead(Y_RE_MIN_ENDSTOP) == LOW);
  bool yMaxHitR = (digitalRead(Y_RE_MAX_ENDSTOP) == LOW);
  bool yMinHitL = (digitalRead(Y_LI_MIN_ENDSTOP) == LOW);
  bool yMaxHitL = (digitalRead(Y_LI_MAX_ENDSTOP) == LOW);
  bool zHit = (digitalRead(Z_ENDSTOP) == LOW);
  // ---- READ CONTROL BUTTON ----
  bool downPressed = (digitalRead(BTN_DOWN) == LOW);
  // ---- BUTTON PRESS DETECTION ----
  if (downPressed && !lastButtonState && currentState == IDLE) {
    if (millis() - lastButtonReleaseTime > 200) {
      LOGLN("Button pressed - Starting sequence!\n");
      transitionToState(Z_DROP);
    }
  }
  // Track when button is released
  if (!downPressed && lastButtonState) {
    lastButtonReleaseTime = millis();
  }
  // Update button state
  lastButtonState = downPressed;
  // ---- HANDLE SEQUENCE OR JOYSTICK CONTROL ----
  if (currentState != IDLE) {
    handleSequence(xMinHit, yMaxHitL, zHit);
  } else {
    handleJoystickControl(xMinHit, xMaxHit, yMinHitR, yMaxHitR, yMinHitL, yMaxHitL);
    // IMPORTANT: keep Z motor braked (holding torque) while idle so brief endstop contact loss
    // doesn't release the motor and let the claw drop.
    digitalWrite(Z_EN, LOW); // LOW = enabled/holding
    stepZ.rotate(0);
    stopK();
  }
}

// ============================================================================
// K MOTOR CONTROL - DIRECT PULSE
// ============================================================================

void moveK(int direction, int speed) {
  k_direction = direction;
  if (speed > 0) {
    k_pulse_interval = 1000000 / speed;
  } else {
    k_pulse_interval = 0;
  }
  // SWAPPED: LOW = Open, HIGH = Close
  if (direction == 1) {
    digitalWrite(K_DIR, LOW);   // Open
  } else if (direction == -1) {
    digitalWrite(K_DIR, HIGH);  // Close
  }
  digitalWrite(K_EN, LOW);  // Enable motor
}
void stopK() {
  k_direction = 0;
  k_pulse_interval = 0;
  digitalWrite(K_EN, HIGH);  // Disable motor
  digitalWrite(K_STEP, LOW);
}
void pulseKMotor() {
  if (k_direction == 0 || k_pulse_interval == 0) {
    return;
  }
  unsigned long now = micros();
  if (now - k_last_pulse_time >= k_pulse_interval) {
    digitalWrite(K_STEP, HIGH);
    delayMicroseconds(2);
    digitalWrite(K_STEP, LOW);
    k_last_pulse_time = now;
  }
}

// ============================================================================
// JOYSTICK CONTROL HANDLER
// ============================================================================

// Joystick-Steuerung: Beim Bewegen des Joysticks wird eine Fahrtrichtung
// festgelegt und gehalten, bis losgelassen wird. Endschalter werden beachtet.
enum JoyDir { DIR_NONE, DIR_X_RIGHT, DIR_X_LEFT, DIR_Y_UP, DIR_Y_DOWN };
JoyDir joyDir = DIR_NONE;
uint8_t joyStableMask = 0;            // entprellter Joystick-Zustand
uint8_t joyRawMask = 0;               // zuletzt gelesener Rohzustand
unsigned long joyRawChangeTime = 0;
const unsigned long JOY_DEBOUNCE_TIME = 30;
bool joyInit = false;

void handleJoystickControl(bool xMinHit, bool xMaxHit, bool yMinHitR, bool yMaxHitR,
                           bool yMinHitL, bool yMaxHitL) {
  uint8_t raw = 0;
  if (digitalRead(BTN_XRIGHT) == LOW) raw |= 1;
  if (digitalRead(BTN_XLEFT)  == LOW) raw |= 2;
  if (digitalRead(BTN_YUP)    == LOW) raw |= 4;
  if (digitalRead(BTN_YDOWN)  == LOW) raw |= 8;

  // Entprellen: Zustand erst uebernehmen, wenn er JOY_DEBOUNCE_TIME stabil ist
  if (raw != joyRawMask) {
    joyRawMask = raw;
    joyRawChangeTime = millis();
  }
  if (raw != joyStableMask && millis() - joyRawChangeTime >= JOY_DEBOUNCE_TIME) {
    joyStableMask = raw;
    if (joyStableMask == 0) {
      joyDir = DIR_NONE;                       // losgelassen -> Stopp
    } else {
      if (!joyInit) {
        randomSeed(micros());
        joyInit = true;
      }
      joyDir = (JoyDir)random(DIR_X_RIGHT, DIR_Y_DOWN + 1);
      LOG("Joystick bewegt -> Richtung ");
      LOGLN((int)joyDir);
    }
  }

  bool yMinHit = yMinHitR || yMinHitL;
  bool yMaxHit = yMaxHitR || yMaxHitL;
  int8_t xDir = 0, yDir = 0;
  switch (joyDir) {
    case DIR_X_RIGHT: if (!xMaxHit) xDir = 1;  break;
    case DIR_X_LEFT:  if (!xMinHit) xDir = -1; break;
    case DIR_Y_UP:    if (!yMaxHit) yDir = 1;  break;
    case DIR_Y_DOWN:  if (!yMinHit) yDir = -1; break;
    default: break;
  }
  stepX.rotate(xDir);
  stepY.rotate(yDir);
}
// ============================================================================
// SEQUENCE STATE MACHINE
// ============================================================================
void handleSequence(bool xMinHit, bool yMaxHitL, bool zHit) {
  unsigned long elapsed = getStateElapsedTime();
  switch (currentState) {
    case Z_PULLUP_INIT:
      stepX.rotate(0);
      stepY.rotate(0);
      stopK();
      // Pull Z up on startup until endstop is hit
      digitalWrite(Z_EN, LOW);
      stepZ.rotate(-1);
      if (zHit) {
        stepZ.rotate(0);
        LOGLN("Z_PULLUP_INIT complete (endstop hit) -> XY_HOME_INIT");
        transitionToState(XY_HOME_INIT);
      }
      break;

    case XY_HOME_INIT:
      // Nach dem Einschalten / Reset: X und Y in die Home-Position
      // (X an X-Min, Y an Y-Max links - wie bei der Rueckfahrt zum Auswurf).
      // Z bleibt oben gehalten, der Greifer bleibt aus.
      stopK();
      digitalWrite(Z_EN, LOW);
      stepZ.rotate(0);
      stepX.rotate(xMinHit ? 0 : -1);
      stepY.rotate(yMaxHitL ? 0 : 1);
      if (xMinHit && yMaxHitL) {
        LOGLN("XY_HOME_INIT complete -> IDLE\n");
        transitionToState(IDLE);
      }
      break;
 
    case Z_DROP:
      stepX.rotate(0);
      stepY.rotate(0);
      stopK();
      // Release Z brake so the claw can drop
      digitalWrite(Z_EN, HIGH); // HIGH = disabled (motor free) for drop
      stepZ.rotate(0);
      if (elapsed >= Z_DROP_TIME) {
        LOGLN("Z_DROP complete -> K_CLOSE");
        transitionToState(K_CLOSE);
      }
      break;
    case K_CLOSE:
      // Re-enable Z holding during K_CLOSE to avoid unwanted movement
      digitalWrite(Z_EN, LOW);
      stepZ.rotate(0);
      stepX.rotate(0);
      stepY.rotate(0);
      moveK(-1, K_SPEED);
      if (elapsed >= K_CLOSE_TIME) {
        stopK();
        LOG("K_CLOSE complete after ");
        LOG(elapsed);
        LOGLN(" ms -> Z_STABILIZE");
        transitionToState(Z_STABILIZE);
      }
      break;
    case Z_STABILIZE:
      stepX.rotate(0);
      stepY.rotate(0);
      stopK();
      digitalWrite(Z_EN, LOW);
      stepZ.rotate(0);
      if (elapsed >= Z_STABILIZE_TIME) {
        LOGLN("Z_STABILIZE complete -> Z_PULL_UP");
        transitionToState(Z_PULL_UP);
      }
      break;
    case Z_PULL_UP:
      stepX.rotate(0);
      stepY.rotate(0);
      stopK();
      // Pull Z up under motor control (holding enabled)
      digitalWrite(Z_EN, LOW);
      stepZ.rotate(-1);
      if (zHit || elapsed >= Z_PULL_UP_TIME) {
        stepZ.rotate(0);
        LOG("Z_PULL_UP complete (");
        if (zHit) {
          LOGLN("endstop hit) -> XY_RETURN_TO_HOME");
        } else {
          LOGLN("timeout) -> XY_RETURN_TO_HOME");
        }
        transitionToState(XY_RETURN_TO_HOME);
      }
      break;
    case XY_RETURN_TO_HOME:
      stepZ.rotate(0);
      stopK();
      digitalWrite(Z_EN, LOW);
      if (!xMinHit) {
        stepX.rotate(-1);
      } else {
        stepX.rotate(0);
      }
      if (!yMaxHitL) {
        stepY.rotate(1);
      } else {
        stepY.rotate(0);
      }
      if (xMinHit && yMaxHitL) {
        stepX.rotate(0);
        stepY.rotate(0);
        LOGLN("XY_RETURN_TO_HOME complete -> K_OPEN");
        transitionToState(K_OPEN);
      }
      break;
    case K_OPEN:
      stepX.rotate(0);
      stepY.rotate(0);
      stepZ.rotate(0);
      moveK(1, K_SPEED);
      if (elapsed >= K_OPEN_TIME) {
        stopK();
        LOG("K_OPEN complete after ");
        LOG(elapsed);
        LOGLN(" ms -> FINAL_WAIT");
        transitionToState(FINAL_WAIT);
      }
      break;
    case FINAL_WAIT:
      stepX.rotate(0);
      stepY.rotate(0);
      stepZ.rotate(0);
      stopK();
      if (elapsed >= FINAL_WAIT_TIME) {
        LOGLN("FINAL_WAIT complete -> IDLE\n");
        transitionToState(IDLE);
      }
      break;
    case IDLE:
    default:
      stepX.rotate(0);
      stepY.rotate(0);
      stepZ.rotate(0);
      stopK();
      break;
  }
}
// ============================================================================
// HELPER FUNCTIONS
// ============================================================================
void transitionToState(SequenceState newState) {
  currentState = newState;
  stateStartTime = millis();
  // Ensure Z is braked when entering IDLE
  if (newState == IDLE) {
    digitalWrite(Z_EN, LOW); // keep Z held when idle
    stepZ.rotate(0);
    // Joystick neu auswerten: alte Richtung von vor dem Spielzug verwerfen
    joyDir = DIR_NONE;
    joyStableMask = 0;
  }
}
unsigned long getStateElapsedTime() {
  return millis() - stateStartTime;
}

// ============================================================================
// RESET BUTTON
// ============================================================================
// Liefert genau einmal true pro Tastendruck, wenn der Taster mindestens
// RESET_DEBOUNCE_TIME ms durchgehend gedrueckt ist.
bool resetPressed() {
  if (digitalRead(BTN_RESET) == HIGH) {
    resetLowSince = 0;
    resetHandled = false;
    return false;
  }
  if (resetLowSince == 0) {
    resetLowSince = millis();
    if (resetLowSince == 0) resetLowSince = 1;
  }
  if (!resetHandled && millis() - resetLowSince >= RESET_DEBOUNCE_TIME) {
    resetHandled = true;
    return true;
  }
  return false;
}

// Alles zuruecksetzen und wie nach dem Einschalten neu referenzieren:
// alle Motoren stoppen, Z faehrt hoch bis zum Endschalter, danach fahren
// X und Y in ihre Home-Position, dann IDLE (spielbereit).
void doReset() {
  stepX.rotate(0);
  stepY.rotate(0);
  stopK();
  digitalWrite(Z_EN, LOW);
  stepZ.rotate(0);
  k_last_pulse_time = 0;
  lastButtonState = HIGH;            // Start-Taster-Erkennung zuruecksetzen
  lastButtonReleaseTime = millis();
  LOGLN("RESET -> Homing (Z, dann X/Y)\n");
  transitionToState(Z_PULLUP_INIT);
}
