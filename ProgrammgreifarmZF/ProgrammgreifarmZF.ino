// Greifautomat – Arduino Mega 2560 + RAMPS 1.5
// Steckplaetze: X, Y, Z, E0 (= Greifer/Kralle K). Enable-Pins: LOW = Motor an.
//
// Ablauf beim Einschalten und nach dem Reset-Taster:
//   Z hoch bis Endschalter -> Kralle zu bis Endschalter -> X/Y in Home-Position -> bereit
// Spielablauf nach dem Start-Taster:
//   Z faellt -> Kralle zu -> Z hoch -> zurueck zum Auswurf -> Kralle auf -> bereit
#include <MobaTools.h>

// ============================================================================
// EINSTELLUNGEN
// ============================================================================

// ---- Serielle Ausgabe ----
// Pin 1 (TX0) ist der Sendepin der seriellen Schnittstelle und wird hier fuer
// den Reset-Taster benutzt. Deshalb ist die Ausgabe standardmaessig aus (0).
// Zum Fehlersuchen am PC auf 1 stellen - dann geht der Reset-Taster nicht.
#define DEBUG_SERIAL 0
#if DEBUG_SERIAL
  #define LOG(x)   Serial.print(x)
  #define LOGLN(x) Serial.println(x)
#else
  #define LOG(x)
  #define LOGLN(x)
#endif

// ---- Pins (RAMPS 1.5) ----
const uint8_t X_STEP = 54, X_DIR = 55, X_EN = 38;
const uint8_t Y_STEP = 60, Y_DIR = 61, Y_EN = 56;
const uint8_t Z_STEP = 46, Z_DIR = 48, Z_EN = 62;
const uint8_t K_STEP = 26, K_DIR = 28, K_EN = 24;     // E0

const uint8_t BTN_XRIGHT = 42, BTN_XLEFT = 40, BTN_YUP = 64, BTN_YDOWN = 44;
const uint8_t BTN_START  = 59;                        // Greif-/Start-Taster
const uint8_t BTN_RESET  = 1;                         // Reset-Taster zwischen Pin 1 und GND
const uint8_t MODE_LED   = 13;                        // LED "L" auf dem Mega: an = Betriebsart 2

// Endschalter, alle zwischen Pin und GND (interner Pullup)
const uint8_t X_MIN_ENDSTOP = 3,  X_MAX_ENDSTOP = 2;  // Oeffner (NC)
const uint8_t Y_RE_MIN_ENDSTOP = 15, Y_RE_MAX_ENDSTOP = 14;  // Schliesser (NO)
const uint8_t Y_LI_MIN_ENDSTOP = 66, Y_LI_MAX_ENDSTOP = 65;  // Schliesser (NO)
const uint8_t Z_ENDSTOP = 18;                         // Schliesser (NO), Z oben
const uint8_t K_ENDSTOP = 19;                         // Schliesser (NO), Kralle zu (Z-Max-Anschluss)

// ---- Motoren ----
const int STEPS_PER_REV = 200;
const int X_SPEED = 2500, Y_SPEED = 2500, Z_SPEED = 1000;   // MobaTools setSpeed(): U/min * 10
const uint16_t K_SPEED = 2000;                        // Kralle in Schritten/s (Maximum auf AVR: 2500)

// Richtungen: falls ein Motor verkehrt herum faehrt, hier das Vorzeichen tauschen.
// MobaTools: rotate(1) setzt DIR auf LOW, rotate(-1) auf HIGH.
const int8_t X_HOME_DIR = -1;                         // Richtung X-Min (Auswurf)
const int8_t Y_HOME_DIR = 1;                          // Richtung Y-Max (Auswurf)
const int8_t Z_UP_DIR   = -1;
const int8_t K_OPEN_DIR = 1, K_CLOSE_DIR = -1;        // an K_DIR: LOW = auf, HIGH = zu

// ---- Zeiten (ms) ----
const unsigned long Z_DROP_TIME      = 3500;
const unsigned long K_CLOSE_TIME     = 7000;
const unsigned long Z_STABILIZE_TIME = 300;
const unsigned long Z_PULL_UP_TIME   = 8000;          // danach weiter, auch ohne Endschalter
const unsigned long K_OPEN_TIME      = 4000;
const unsigned long FINAL_WAIT_TIME  = 1000;
const unsigned long PRESS_TIME       = 5;             // so lange muss ein Taster sicher gedrueckt sein
const unsigned long DEBOUNCE_TIME    = 50;            // danach Prellen ignorieren
const unsigned long MODE_GRACE_TIME  = 1500;          // 2. Start-Druck zaehlt noch so lange nach Loslassen von Reset

// Sicherheits-Timeouts: laenger als die laengste echte Fahrt, an der Maschine pruefen.
const unsigned long Z_INIT_TIMEOUT = 15000;
const unsigned long K_INIT_TIMEOUT = 10000;
const unsigned long HOME_TIMEOUT   = 20000;

// ---- Betriebsart 2 ----
// Die Kralle gibt kurz nach Beginn des Hochziehens langsam nach.
// Umschalten: Reset-Taster gedrueckt halten und dabei 2x den Start-Taster druecken.
// Nach dem Einschalten ist immer Betriebsart 1 (normal) aktiv.
const unsigned long K_RELAX_DELAY = 300;              // ms nach Beginn des Hochziehens
const uint16_t K_RELAX_SPEED      = 400;              // Schritte/s (normal: K_SPEED)
const long K_RELAX_STEPS          = 3000;             // so weit geht sie hoechstens auf

// ============================================================================
// ZUSTAND
// ============================================================================

MoToStepper stepX(STEPS_PER_REV, STEPDIR);
MoToStepper stepY(STEPS_PER_REV, STEPDIR);
MoToStepper stepZ(STEPS_PER_REV, STEPDIR);
MoToStepper stepK(STEPS_PER_REV, STEPDIR);

enum State { Z_HOME, K_HOME, XY_HOME, IDLE,
             Z_DROP, K_CLOSE, Z_STABILIZE, Z_PULL_UP, XY_RETURN, K_OPEN, FINAL_WAIT,
             ERROR_STOP };
State state;
unsigned long stateStart = 0;

bool relaxMode = false;                                // Betriebsart 2 aktiv
bool relaxStarted = false;                             // Kralle gibt in diesem Spielzug nach
unsigned long liftStart = 0;                           // Beginn des Hochziehens
unsigned long kOpenTime = K_OPEN_TIME;                 // Oeffnungszeit fuer diesen Spielzug
uint8_t modePresses = 0;                               // Start-Druecke waehrend Reset gehalten
unsigned long resetReleased = 0;                       // wann Reset losgelassen wurde

// Entprellter Taster (gegen GND, interner Pullup). update() liefert true beim Druecken.
// Auch ein ganz kurzer Tipp zaehlt: Der neue Zustand muss nur PRESS_TIME ms anliegen,
// danach wird DEBOUNCE_TIME ms lang jedes Prellen ignoriert.
struct Button {
  uint8_t pin;
  bool held;
  unsigned long accepted;                              // letzte uebernommene Aenderung
  unsigned long since;                                 // seit wann der Pin vom Zustand abweicht (0 = gar nicht)
  void begin(uint8_t p) {
    pin = p;
    pinMode(pin, INPUT_PULLUP);
    held = (digitalRead(pin) == LOW);                  // beim Start gedrueckt = erst loslassen
    accepted = millis();
    since = 0;
  }
  bool update() {
    bool now = (digitalRead(pin) == LOW);
    unsigned long ms = millis();
    if (now == held) { since = 0; return false; }
    if (since == 0) since = ms | 1;
    if (ms - since >= PRESS_TIME && ms - accepted >= DEBOUNCE_TIME) {
      held = now;
      accepted = ms;
      since = 0;
      return held;
    }
    return false;
  }
};
Button startBtn;
#if !DEBUG_SERIAL
Button resetBtn;
#endif

// ============================================================================
// HILFSFUNKTIONEN
// ============================================================================

bool low(uint8_t pin) { return digitalRead(pin) == LOW; }

void enter(State s) {
  state = s;
  stateStart = millis();
}

void stopXY() { stepX.rotate(0); stepY.rotate(0); }

void kPower(bool on) { digitalWrite(K_EN, on ? LOW : HIGH); }

// Fehler: alles anhalten, Z und Kralle bleiben bestromt (nichts faellt herunter).
// Weiter geht es mit dem Reset-Taster.
void fail(const char *msg) {
  stopXY();
  stepZ.rotate(0);
  stepK.rotate(0);
  digitalWrite(Z_EN, LOW);
  LOG("FEHLER: ");
  LOGLN(msg);
  enter(ERROR_STOP);
}

// Joystick-Richtung, gesperrt in Richtung eines ausgeloesten Endschalters.
int8_t jog(bool plusBtn, bool minusBtn, bool minHit, bool maxHit) {
  int8_t d = (int8_t)plusBtn - (int8_t)minusBtn;
  if ((d > 0 && maxHit) || (d < 0 && minHit)) return 0;
  return d;
}

// Alles anhalten und neu referenzieren (wie nach dem Einschalten).
void startHoming() {
  stopXY();
  stepK.rotate(0);
  stepK.setSpeedSteps(K_SPEED * 10);
  relaxStarted = false;
  digitalWrite(Z_EN, LOW);                             // Z halten, nichts faellt herunter
  stepZ.rotate(Z_UP_DIR);
  LOGLN("Homing: Z hoch");
  enter(Z_HOME);
}

// Kralle am Auswurf oeffnen. Hat sie vorher schon nachgegeben, wird die Zeit um
// diese Schritte verkuerzt, damit sie in derselben Position endet wie sonst auch.
void startOpenK() {
  long done = relaxStarted ? labs(stepK.readSteps()) : 0;
  stepK.setSpeedSteps(K_SPEED * 10);
  unsigned long saved = (unsigned long)(done * 1000L / K_SPEED);
  kOpenTime = saved < K_OPEN_TIME ? K_OPEN_TIME - saved : 0;
  kPower(true);
  stepK.rotate(K_OPEN_DIR);
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
#if DEBUG_SERIAL
  Serial.begin(115200);
#endif
  LOGLN("\n=== Greifautomat startet ===");

  pinMode(MODE_LED, OUTPUT);
  digitalWrite(MODE_LED, LOW);

  pinMode(X_EN, OUTPUT); pinMode(Y_EN, OUTPUT); pinMode(Z_EN, OUTPUT); pinMode(K_EN, OUTPUT);
  digitalWrite(X_EN, LOW);
  digitalWrite(Y_EN, LOW);
  digitalWrite(Z_EN, LOW);
  kPower(false);                                       // Kralle erst beim Benutzen bestromen

  const uint8_t inputs[] = { BTN_XRIGHT, BTN_XLEFT, BTN_YUP, BTN_YDOWN,
                             X_MIN_ENDSTOP, X_MAX_ENDSTOP, Y_RE_MIN_ENDSTOP, Y_RE_MAX_ENDSTOP,
                             Y_LI_MIN_ENDSTOP, Y_LI_MAX_ENDSTOP, Z_ENDSTOP, K_ENDSTOP };
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);
  startBtn.begin(BTN_START);
#if !DEBUG_SERIAL
  resetBtn.begin(BTN_RESET);                           // UART bleibt aus, Pin 1 = Reset-Taster
#endif

  stepX.attach(X_STEP, X_DIR);
  stepY.attach(Y_STEP, Y_DIR);
  stepZ.attach(Z_STEP, Z_DIR);
  stepK.attach(K_STEP, K_DIR);
  stepX.setSpeed(X_SPEED);
  stepY.setSpeed(Y_SPEED);
  stepZ.setSpeed(Z_SPEED);
  stepK.setSpeedSteps(K_SPEED * 10);

  startHoming();
}

// ============================================================================
// LOOP
// ============================================================================

void loop() {
  // ---- Taster ----
  bool startPressed = startBtn.update();
  bool resetHeld = false;
#if !DEBUG_SERIAL
  bool wasHeld = resetBtn.held;
  if (resetBtn.update()) {                             // Reset hat Vorrang, auch aus ERROR_STOP
    modePresses = 0;
    startHoming();
  }
  resetHeld = resetBtn.held;
  if (wasHeld && !resetHeld) resetReleased = millis();

  // Betriebsart wechseln: Reset halten und 2x Start druecken. Der 2. Druck zaehlt
  // auch noch kurz nach dem Loslassen von Reset. Diese Druecke starten kein Spiel.
  bool inGrace = modePresses > 0 && millis() - resetReleased < MODE_GRACE_TIME;
  if (!resetHeld && !inGrace) modePresses = 0;
  if (startPressed && (resetHeld || inGrace)) {
    startPressed = false;
    if (++modePresses >= 2) {
      modePresses = 0;
      relaxMode = !relaxMode;
      digitalWrite(MODE_LED, relaxMode ? HIGH : LOW);
    }
  }
#endif

  // ---- Endschalter ----
  bool xMin = !low(X_MIN_ENDSTOP), xMax = !low(X_MAX_ENDSTOP);   // Oeffner: ausgeloest = HIGH
  bool yMin = low(Y_RE_MIN_ENDSTOP) || low(Y_LI_MIN_ENDSTOP);
  bool yMax = low(Y_RE_MAX_ENDSTOP) || low(Y_LI_MAX_ENDSTOP);
  bool zTop = low(Z_ENDSTOP);
  bool kClosed = low(K_ENDSTOP);
  unsigned long t = millis() - stateStart;

  // ---- Betriebsart 2: kurz nach Beginn des Hochziehens gibt die Kralle langsam nach ----
  if (relaxMode && !relaxStarted && (state == Z_PULL_UP || state == XY_RETURN) &&
      millis() - liftStart >= K_RELAX_DELAY) {
    relaxStarted = true;
    stepK.setZero();
    stepK.setSpeedSteps(K_RELAX_SPEED * 10);
    stepK.doSteps((long)K_OPEN_DIR * K_RELAX_STEPS);
  }

  // ---- Ablauf ----
  switch (state) {
    // -- Homing nach Einschalten / Reset --
    case Z_HOME:
      if (zTop) {
        stepZ.rotate(0);
        LOGLN("Homing: Kralle zu");
        kPower(true);
        stepK.rotate(K_CLOSE_DIR);
        enter(K_HOME);
      } else if (t > Z_INIT_TIMEOUT) fail("Z-Endschalter nicht erreicht");
      break;

    case K_HOME:
      if (kClosed) {
        stepK.rotate(0);
        kPower(false);
        LOGLN("Homing: X/Y");
        enter(XY_HOME);
      } else if (t > K_INIT_TIMEOUT) fail("Kralle hat Endschalter nicht erreicht");
      break;

    case XY_HOME:
      stepX.rotate(xMin ? 0 : X_HOME_DIR);
      stepY.rotate(yMax ? 0 : Y_HOME_DIR);
      if (xMin && yMax) { stopXY(); LOGLN("bereit"); enter(IDLE); }
      else if (t > HOME_TIMEOUT) fail("Home-Position nicht erreicht");
      break;

    // -- Spielen --
    case IDLE:
      stepX.rotate(jog(low(BTN_XRIGHT), low(BTN_XLEFT), xMin, xMax));
      stepY.rotate(jog(low(BTN_YUP), low(BTN_YDOWN), yMin, yMax));
      if (startPressed && !resetHeld) {
        stopXY();
        relaxStarted = false;
        digitalWrite(Z_EN, HIGH);                      // Z frei: Kralle faellt durch Eigengewicht
        LOGLN("Start!");
        enter(Z_DROP);
      }
      break;

    case Z_DROP:
      if (t >= Z_DROP_TIME) {
        digitalWrite(Z_EN, LOW);
        kPower(true);
        stepK.rotate(K_CLOSE_DIR);
        enter(K_CLOSE);
      }
      break;

    case K_CLOSE:
      if (kClosed) stepK.rotate(0);                    // ganz zu (kein Preis): nicht gegen den Anschlag
      if (t >= K_CLOSE_TIME) { stepK.rotate(0); enter(Z_STABILIZE); }  // bleibt bestromt = haelt fest
      break;

    case Z_STABILIZE:
      if (t >= Z_STABILIZE_TIME) {
        stepZ.rotate(Z_UP_DIR);
        liftStart = millis();
        enter(Z_PULL_UP);
      }
      break;

    case Z_PULL_UP:
      if (zTop || t >= Z_PULL_UP_TIME) {
        stepZ.rotate(0);
        LOGLN(zTop ? "Z oben" : "Z: Zeit abgelaufen");
        enter(XY_RETURN);
      }
      break;

    case XY_RETURN:
      stepX.rotate(xMin ? 0 : X_HOME_DIR);
      stepY.rotate(yMax ? 0 : Y_HOME_DIR);
      if (xMin && yMax) {
        stopXY();
        startOpenK();
        enter(K_OPEN);
      } else if (t > HOME_TIMEOUT) fail("Auswurf nicht erreicht");
      break;

    case K_OPEN:
      if (t >= kOpenTime) {
        stepK.rotate(0);
        kPower(false);
        enter(FINAL_WAIT);
      }
      break;

    case FINAL_WAIT:
      if (t >= FINAL_WAIT_TIME) { LOGLN("bereit"); enter(IDLE); }
      break;

    case ERROR_STOP:
      break;                                           // bleibt stehen bis Reset-Taster
  }
}
