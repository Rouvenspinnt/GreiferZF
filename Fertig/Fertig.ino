#include <MobaTools.h>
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

// ---- FUNCTION DECLARATIONS ----
void handleJoystickControl(bool xMinHit, bool xMaxHit, bool yMinHitR, bool yMaxHitR,
                           bool yMinHitL, bool yMaxHitL);
void handleSequence(bool xMinHit, bool yMaxHitL, bool zHit);
void transitionToState(SequenceState newState);
unsigned long getStateElapsedTime();
void moveK(int direction, int speed);
void stopK();
void pulseKMotor();

// ============================================================================
// SETUP
// ============================================================================

void setup() {
  Serial.begin(9600);
  Serial.println("\n\n=== Claw Machine Starting ===");
  Serial.println("XYZ Motors: ST4118L1804-A (NEMA 17)");
  Serial.println("K Motor: Astrosyn NEMA 11 (Direct Pulse Control)");
  Serial.println("Power Supply: 15V 5A\n");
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
  Serial.print("X Speed: ");
  Serial.print(X_SPEED);
  Serial.println(" steps/sec");
  Serial.print("Y Speed: ");
  Serial.print(Y_SPEED);
  Serial.println(" steps/sec");
  Serial.print("Z Speed: ");
  Serial.print(Z_SPEED);
  Serial.println(" steps/sec");
  Serial.print("K Speed: ");
  Serial.print(K_SPEED);
  Serial.println(" steps/sec (Direct Pulse Control)\n");
  Serial.println("=== SEQUENCE TIMING ===");
  Serial.print("Z_DROP_TIME: ");
  Serial.print(Z_DROP_TIME);
  Serial.println(" ms");
  Serial.print("K_CLOSE_TIME: ");
  Serial.print(K_CLOSE_TIME);
  Serial.println(" ms");
  Serial.print("K_OPEN_TIME: ");
  Serial.print(K_OPEN_TIME);
  Serial.println(" ms");
  Serial.print("FINAL_WAIT_TIME: ");
  Serial.print(FINAL_WAIT_TIME);
  Serial.println(" ms\n");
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
  Serial.println("Setup complete! Z axis will pull up on startup.\n");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
  // ---- PULSE K MOTOR ----
  pulseKMotor();
  // ---- READ ENDSTOP SENSORS ----
  bool xMinHit = (digitalRead(X_MIN_ENDSTOP) == LOW);
  bool xMaxHit = (digitalRead(X_MAX_ENDSTOP) == LOW);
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
      Serial.println("Button pressed - Starting sequence!\n");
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

void handleJoystickControl(bool xMinHit, bool xMaxHit, bool yMinHitR, bool yMaxHitR,
                           bool yMinHitL, bool yMaxHitL) {
  bool xRightPressed = (digitalRead(BTN_XRIGHT) == LOW);
  bool xLeftPressed = (digitalRead(BTN_XLEFT) == LOW);
  bool yUpPressed = (digitalRead(BTN_YUP) == LOW);
  bool yDownPressed = (digitalRead(BTN_YDOWN) == LOW);
  // ---- X AXIS CONTROL ----
  if (xMinHit && xMaxHit) {
    stepX.rotate(0);
  } else if (xMinHit) {
    stepX.rotate(xRightPressed ? 1 : 0);
  } else if (xMaxHit) {
    stepX.rotate(xLeftPressed ? -1 : 0);
  } else {
    if (xRightPressed && !xLeftPressed) {
      stepX.rotate(1);
    } else if (xLeftPressed && !xRightPressed) {
      stepX.rotate(-1);
    } else {
      stepX.rotate(0);
    }
  }
  // ---- Y AXIS CONTROL ----
  if ((yMinHitR || yMinHitL) && (yMaxHitR || yMaxHitL)) {
    stepY.rotate(0);
  } else if (yMinHitR || yMinHitL) {
    stepY.rotate(yUpPressed ? 1 : 0);
  } else if (yMaxHitR || yMaxHitL) {
    stepY.rotate(yDownPressed ? -1 : 0);
  } else {
    if (yUpPressed && !yDownPressed) {
      stepY.rotate(1);
    } else if (yDownPressed && !yUpPressed) {
      stepY.rotate(-1);
    } else {
      stepY.rotate(0);
    }
  }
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
        Serial.println("Z_PULLUP_INIT complete (endstop hit) -> IDLE\n");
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
        Serial.println("Z_DROP complete -> K_CLOSE");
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
        Serial.print("K_CLOSE complete after ");
        Serial.print(elapsed);
        Serial.println(" ms -> Z_STABILIZE");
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
        Serial.println("Z_STABILIZE complete -> Z_PULL_UP");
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
        Serial.print("Z_PULL_UP complete (");
        if (zHit) {
          Serial.println("endstop hit) -> XY_RETURN_TO_HOME");
        } else {
          Serial.println("timeout) -> XY_RETURN_TO_HOME");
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
        Serial.println("XY_RETURN_TO_HOME complete -> K_OPEN");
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
        Serial.print("K_OPEN complete after ");
        Serial.print(elapsed);
        Serial.println(" ms -> FINAL_WAIT");
        transitionToState(FINAL_WAIT);
      }
      break;
    case FINAL_WAIT:
      stepX.rotate(0);
      stepY.rotate(0);
      stepZ.rotate(0);
      stopK();
      if (elapsed >= FINAL_WAIT_TIME) {
        Serial.println("FINAL_WAIT complete -> IDLE\n");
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
  }
}
unsigned long getStateElapsedTime() {
  return millis() - stateStartTime;
}