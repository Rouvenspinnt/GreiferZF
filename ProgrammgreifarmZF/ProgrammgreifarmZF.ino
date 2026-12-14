// Greifautomat – Arduino Mega 2560 + RAMPS 1.5
// Steckplätze: X, Y, Z, E0 (= Greifer K). Enable-Pins: LOW = Motor an.
#include <MobaTools.h>

// ---- SERIELLE AUSGABE ----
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

// ---- PINS (RAMPS 1.5) ----
const uint8_t X_STEP = 54, X_DIR = 55, X_EN = 38;
const uint8_t Y_STEP = 60, Y_DIR = 61, Y_EN = 56;
const uint8_t Z_STEP = 46, Z_DIR = 48, Z_EN = 62;
const uint8_t K_STEP = 26, K_DIR = 28, K_EN = 24;   // E0

const uint8_t BTN_XRIGHT = 42, BTN_XLEFT = 40, BTN_YUP = 64, BTN_YDOWN = 44;
const uint8_t BTN_DOWN = 59;                          // Start-Taster
const uint8_t BTN_RESET = 1;                          // Reset-Taster zwischen Pin 1 und GND
const uint8_t MODE_LED = 13;                          // LED auf dem Mega-Board: an = Betriebsart 2

const uint8_t X_MIN_ENDSTOP = 3,  X_MAX_ENDSTOP = 2;
const uint8_t Y_RE_MIN_ENDSTOP = 15, Y_RE_MAX_ENDSTOP = 14;
const uint8_t Y_LI_MIN_ENDSTOP = 66, Y_LI_MAX_ENDSTOP = 65;
const uint8_t Z_ENDSTOP = 18;
// Greifer-Endschalter "Kralle zu": RAMPS-Anschluss Z-Max (Pin 19), gegen GND.
const uint8_t K_ENDSTOP = 19;
const bool K_ENDSTOP_NC = false;  // true = Oeffner (NC), false = Schliesser (NO)

// ---- MOTOREN ----
const int STEPS_PER_REV = 200;
// setSpeed() erwartet U/min * 10 (MobaTools), K läuft über setSpeedSteps() in Schritten pro 10 s.
const int X_SPEED = 2500, Y_SPEED = 2500, Z_SPEED = 1000;
const uint16_t K_SPEED_STEPS = 2000;                  // Schritte/s (MobaTools-Maximum auf AVR: 2500)

MoToStepper stepX(STEPS_PER_REV, STEPDIR);
MoToStepper stepY(STEPS_PER_REV, STEPDIR);
MoToStepper stepZ(STEPS_PER_REV, STEPDIR);
MoToStepper stepK(STEPS_PER_REV, STEPDIR);

// Greiferrichtung: an K_DIR LOW = öffnen, HIGH = schließen (wie im Originalprogramm).
// MobaTools: rotate(1) setzt DIR auf LOW, rotate(-1) auf HIGH.
const int K_OPEN_DIR = 1, K_CLOSE_DIR = -1;           // falls verkehrt herum: Vorzeichen tauschen

// ---- ZEITEN (ms) ----
const unsigned long Z_DROP_TIME      = 3500;
const unsigned long K_CLOSE_TIME     = 7000;
const unsigned long Z_STABILIZE_TIME = 300;
const unsigned long Z_PULL_UP_TIME   = 8000;          // danach weiter, auch ohne Endschalter
const unsigned long K_OPEN_TIME      = 4000;
const unsigned long FINAL_WAIT_TIME  = 1000;
// Sicherheits-Timeouts: länger als die längste echte Fahrt, an der Maschine prüfen.
const unsigned long Z_INIT_TIMEOUT   = 15000;
const unsigned long HOME_TIMEOUT     = 20000;
const unsigned long K_HOME_TIMEOUT   = 10000;         // Kralle muss so schnell am Endschalter sein
// Normalposition der Kralle: so viele Schritte vom Endschalter "zu" aus oeffnen.
// Standard = so weit wie beim Oeffnen im Spiel (K_OPEN_TIME bei K_SPEED_STEPS). An der Maschine anpassen.
const long K_HOME_OPEN_STEPS = (long)K_SPEED_STEPS * K_OPEN_TIME / 1000;
// Betriebsart 2: Kralle gibt beim Hochziehen langsam nach.
// Umschalten: Reset-Taster gedrueckt halten und dabei 2x den Start-Taster druecken.
// Nach dem Einschalten ist immer Betriebsart 1 (normal) aktiv.
const unsigned long K_RELAX_DELAY = 300;              // ms nach Beginn des Hochziehens
const uint16_t K_RELAX_SPEED      = 150;              // Schritte/s (langsam)
const long K_RELAX_STEPS          = 3000;             // max. Schritte Richtung auf
const unsigned long RESET_DEBOUNCE   = 50;            // Reset-Taster so lange gedrueckt halten

enum State { Z_PULLUP_INIT, K_HOME_CLOSE, K_HOME_OPEN, XY_HOME_INIT, IDLE, Z_DROP, K_CLOSE, Z_STABILIZE, Z_PULL_UP,
             XY_RETURN_TO_HOME, K_OPEN, FINAL_WAIT, ERROR_STOP };
State state = Z_PULLUP_INIT;
unsigned long stateStart = 0;
bool lastDown = true;                                  // erst nach Loslassen startbar
unsigned long lastDownChange = 0;
unsigned long resetLowSince = 0;                       // seit wann der Reset-Taster gedrueckt ist
bool resetDone = false;                                // pro Tastendruck nur einmal ausloesen
bool relaxMode = false;                                // Betriebsart 2 aktiv
bool modeBtnRaw = false, modeBtnStable = false;        // Start-Taster, entprellt fuer Umschaltung
unsigned long modeBtnChange = 0;
uint8_t modeBtnCount = 0;

unsigned long liftStart = 0;                           // Beginn des Hochziehens
bool relaxStarted = false;
unsigned long kOpenTime = K_OPEN_TIME;                 // Oeffnungszeit fuer diesen Spielzug

// Kralle auf Ausgabeposition oeffnen. Hat sie vorher schon nachgegeben, wird die
// Oeffnungszeit um diese Schritte verkuerzt, damit sie wieder in der Normalposition endet.
void startOpenK() {
  long done = relaxStarted ? labs(stepK.readSteps()) : 0;
  stepK.setSpeedSteps(K_SPEED_STEPS * 10);
  kOpenTime = K_OPEN_TIME - (unsigned long)(done * 1000L / K_SPEED_STEPS);
  stepK.rotate(K_OPEN_DIR);
}

bool low(uint8_t pin) { return digitalRead(pin) == LOW; }

void enter(State s) {
  state = s;
  stateStart = millis();
}

void stopXY() { stepX.rotate(0); stepY.rotate(0); }

// Fehler: alles anhalten, Z und Greifer bleiben bestromt (nichts fällt herunter). Reset nötig.
void fail(const char *msg) {
  stopXY();
  stepZ.rotate(0);
  stepK.rotate(0);
  digitalWrite(Z_EN, LOW);
  LOG("FEHLER: ");
  LOGLN(msg);
  enter(ERROR_STOP);
}

// Joystick-Richtung, gesperrt in Richtung eines ausgelösten Endschalters.
int jog(bool plusBtn, bool minusBtn, bool minHit, bool maxHit) {
  int d = (int)plusBtn - (int)minusBtn;
  if ((d > 0 && maxHit) || (d < 0 && minHit)) return 0;
  return d;
}

// Reset-Taster: true genau einmal pro Druck, wenn er RESET_DEBOUNCE ms gedrueckt ist.
bool resetPressed() {
  if (!low(BTN_RESET)) { resetLowSince = 0; resetDone = false; return false; }
  if (resetLowSince == 0) resetLowSince = millis() | 1;
  if (!resetDone && millis() - resetLowSince >= RESET_DEBOUNCE) { resetDone = true; return true; }
  return false;
}

// Alles zuruecksetzen und wie nach dem Einschalten neu referenzieren:
// Motoren stoppen, Z faehrt hoch, danach X/Y in die Home-Position, dann bereit.
void doReset() {
  stopXY();
  stepZ.rotate(0);
  stepK.rotate(0);
  digitalWrite(Z_EN, LOW);                             // Z halten, Greifer faellt nicht
  digitalWrite(K_EN, HIGH);                            // Greifer stromlos (wie nach dem Einschalten)
  stepK.setSpeedSteps(K_SPEED_STEPS * 10);
  relaxStarted = false;
  lastDown = true;                                     // Start erst nach Loslassen
  lastDownChange = millis();
  LOGLN("RESET -> Z hoch, dann X/Y Home");
  enter(Z_PULLUP_INIT);
}

// Waehrend der Reset-Taster gehalten wird: 2x Start-Taster = Betriebsart umschalten.
void updateMode() {
  bool raw = low(BTN_DOWN);
  if (raw != modeBtnRaw) { modeBtnRaw = raw; modeBtnChange = millis(); }
  bool resetHeld = resetDone && low(BTN_RESET);
  if (!resetHeld) modeBtnCount = 0;
  if (modeBtnRaw != modeBtnStable && millis() - modeBtnChange >= 50) {
    modeBtnStable = modeBtnRaw;
    if (modeBtnStable && resetHeld && ++modeBtnCount >= 2) {
      relaxMode = !relaxMode;
      modeBtnCount = 0;
      digitalWrite(MODE_LED, relaxMode ? HIGH : LOW);
    }
  }
}

void setup() {
  pinMode(MODE_LED, OUTPUT);
  digitalWrite(MODE_LED, LOW);
#if DEBUG_SERIAL
  Serial.begin(115200);
#else
  pinMode(BTN_RESET, INPUT_PULLUP);                    // UART bleibt aus, Pin 1 = Reset-Taster
#endif
  LOGLN("\n=== Greifautomat startet ===");

  pinMode(X_EN, OUTPUT); pinMode(Y_EN, OUTPUT); pinMode(Z_EN, OUTPUT); pinMode(K_EN, OUTPUT);
  digitalWrite(X_EN, LOW);
  digitalWrite(Y_EN, LOW);
  digitalWrite(Z_EN, LOW);
  digitalWrite(K_EN, HIGH);                            // Greifer erst beim Benutzen bestromen

  const uint8_t inputs[] = { BTN_XRIGHT, BTN_XLEFT, BTN_YUP, BTN_YDOWN, BTN_DOWN,
                             X_MIN_ENDSTOP, X_MAX_ENDSTOP, Y_RE_MIN_ENDSTOP, Y_RE_MAX_ENDSTOP,
                             Y_LI_MIN_ENDSTOP, Y_LI_MAX_ENDSTOP, Z_ENDSTOP, K_ENDSTOP };
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);

  stepX.attach(X_STEP, X_DIR);
  stepY.attach(Y_STEP, Y_DIR);
  stepZ.attach(Z_STEP, Z_DIR);
  stepK.attach(K_STEP, K_DIR);
  stepX.setSpeed(X_SPEED);
  stepY.setSpeed(Y_SPEED);
  stepZ.setSpeed(Z_SPEED);
  stepK.setSpeedSteps(K_SPEED_STEPS * 10);

  enter(Z_PULLUP_INIT);
  LOGLN("Z faehrt nach oben...");
}

void loop() {
#if !DEBUG_SERIAL
  if (resetPressed()) { doReset(); return; }           // Reset hat Vorrang, auch aus ERROR_STOP
  updateMode();
#endif

  // X-Endschalter sind Öffner: ausgelöst (oder Kabel ab) = HIGH
  bool xMin = !low(X_MIN_ENDSTOP), xMax = !low(X_MAX_ENDSTOP);
  bool yMin = low(Y_RE_MIN_ENDSTOP) || low(Y_LI_MIN_ENDSTOP);
  bool yMax = low(Y_RE_MAX_ENDSTOP) || low(Y_LI_MAX_ENDSTOP);
  bool zTop = low(Z_ENDSTOP);
  bool kClosed = K_ENDSTOP_NC ? !low(K_ENDSTOP) : low(K_ENDSTOP);
  unsigned long t = millis() - stateStart;

  // Betriebsart 2: kurz nach Beginn des Hochziehens gibt die Kralle langsam nach
  if ((state == Z_PULL_UP || state == XY_RETURN_TO_HOME) && !relaxStarted &&
      millis() - liftStart >= K_RELAX_DELAY && relaxMode) {
    relaxStarted = true;
    stepK.setZero();
    stepK.setSpeedSteps(K_RELAX_SPEED * 10);
    stepK.doSteps((long)K_OPEN_DIR * K_RELAX_STEPS);
  }

  // Start-Taster: Flanke + 200 ms Entprellung
  bool down = low(BTN_DOWN);
  bool startPressed = false;
  if (down != lastDown && millis() - lastDownChange > 200) {
    lastDownChange = millis();
    startPressed = down;
    lastDown = down;
  }

  switch (state) {
    case Z_PULLUP_INIT:
      stepZ.rotate(-1);
      if (zTop) {
        stepZ.rotate(0);
        LOGLN("Z oben -> Kralle schliessen bis Endschalter");
        digitalWrite(K_EN, LOW);
        stepK.rotate(kClosed ? 0 : K_CLOSE_DIR);
        enter(K_HOME_CLOSE);
      }
      else if (t > Z_INIT_TIMEOUT) fail("Z-Endschalter beim Start nicht erreicht");
      break;

    case K_HOME_CLOSE:                                 // Kralle zu bis zum Endschalter
      if (kClosed) {
        stepK.rotate(0);
        LOGLN("Kralle zu -> auf Normalposition oeffnen");
        stepK.doSteps((long)K_OPEN_DIR * K_HOME_OPEN_STEPS);
        enter(K_HOME_OPEN);
      } else if (t > K_HOME_TIMEOUT) fail("Kralle hat Endschalter nicht erreicht");
      break;

    case K_HOME_OPEN:                                  // Kralle faehrt auf Normalposition auf
      if (stepK.moving() == 0) {
        digitalWrite(K_EN, HIGH);
        LOGLN("Kralle in Normalposition -> X/Y Home");
        enter(XY_HOME_INIT);
      } else if (t > K_HOME_TIMEOUT) fail("Kralle hat Normalposition nicht erreicht");
      break;

    case XY_HOME_INIT:                                 // nach Einschalten/Reset: X/Y in Home-Position
      stepX.rotate(xMin ? 0 : -1);
      stepY.rotate(yMax ? 0 : 1);
      if (xMin && yMax) { stopXY(); LOGLN("Home erreicht -> bereit"); enter(IDLE); }
      else if (t > HOME_TIMEOUT) fail("Home-Position beim Start nicht erreicht");
      break;

    case IDLE:
      stepX.rotate(jog(low(BTN_XRIGHT), low(BTN_XLEFT), xMin, xMax));
      stepY.rotate(jog(low(BTN_YUP), low(BTN_YDOWN), yMin, yMax));
      if (startPressed) { stopXY(); LOGLN("Start!"); enter(Z_DROP); }
      break;

    case Z_DROP:
      relaxStarted = false;
      digitalWrite(Z_EN, HIGH);                        // Z frei: Greifer fällt durch Eigengewicht
      if (t >= Z_DROP_TIME) {
        digitalWrite(Z_EN, LOW);
        digitalWrite(K_EN, LOW);
        stepK.rotate(K_CLOSE_DIR);
        enter(K_CLOSE);
      }
      break;

    case K_CLOSE:
      if (kClosed) stepK.rotate(0);                    // ganz zu (kein Preis): nicht gegen den Anschlag druecken
      if (t >= K_CLOSE_TIME) { stepK.rotate(0); enter(Z_STABILIZE); }  // K bleibt bestromt = hält fest
      break;

    case Z_STABILIZE:
      if (t >= Z_STABILIZE_TIME) { stepZ.rotate(-1); liftStart = millis(); enter(Z_PULL_UP); }
      break;

    case Z_PULL_UP:
      if (zTop || t >= Z_PULL_UP_TIME) {
        stepZ.rotate(0);
        LOGLN(zTop ? "Z oben" : "Z: Zeit abgelaufen, Endschalter nicht erreicht");
        enter(XY_RETURN_TO_HOME);
      }
      break;

    case XY_RETURN_TO_HOME:
      stepX.rotate(xMin ? 0 : -1);
      stepY.rotate(yMax ? 0 : 1);
      if (xMin && yMax) {
        stopXY();
        startOpenK();
        enter(K_OPEN);
      } else if (t > HOME_TIMEOUT) fail("Ausgabeposition nicht erreicht");
      break;

    case K_OPEN:
      if (t >= kOpenTime) { stepK.rotate(0); digitalWrite(K_EN, HIGH); enter(FINAL_WAIT); }
      break;

    case FINAL_WAIT:
      if (t >= FINAL_WAIT_TIME) { LOGLN("Fertig -> bereit"); enter(IDLE); }
      break;

    case ERROR_STOP:
      break;                                           // bleibt stehen bis Reset-Taster
  }
}
