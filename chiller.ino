/*
  Chiller - ESP32-C3 Super Mini firmware

  A 4-position switch picks what runs, an external mechanical timer decides
  whether anything may run at all:

    1  Off       nothing runs (not wired: "no other position active" means Off)
    2  Pump      pump
    3  Chiller   compressor + condenser fan
    4  Both      pump + compressor + condenser fan

  When the switch moves, the lights pulse and the buzzer clicks straight
  away. The outputs follow MODE_DELAY_MS later, with a longer beep.

  loop() reads top to bottom: inputs -> mode -> lockouts -> outputs -> network.
  Each output pin is written in exactly one place. The capacitor charge,
  compressor and pump pins are written ONLY in updatePumpAndCompressor(); do not
  add another digitalWrite() on any of them.

  Needs ESP32 Arduino core 3.x.
*/

#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <Secrets.h>   // must define MYSSIDIOT and MYPSKIOT
#include "html.h"

#define DEBUG 1
#if DEBUG
  #define DBG(...) Serial.printf(__VA_ARGS__)
#else
  #define DBG(...)
#endif

// ================================ PINS ===================================
const int PIN_CAP_SENSE  = 0;   // ADC: capacitor voltage
const int PIN_CAP_CHARGE = 1;   // capacitor charge output
const int PIN_RAIL_SENSE = 2;   // ADC: 12V rail current (pump + fan)
const int PIN_SWITCH_3   = 3;   // chiller only, active low
const int PIN_TIMER      = 4;   // mechanical timer contact, active low
const int PIN_FAN        = 5;   // condenser fan
const int PIN_COMPRESSOR = 6;
const int PIN_PUMP       = 7;   // 12V enable, feeds the pump only
const int PIN_BUZZER     = 8;
const int PIN_5V         = 9;   // strapping pin: must be HIGH at reset
const int PIN_SWITCH_4   = 10;  // pump + chiller, active low
const int PIN_SWITCH_2   = 20;  // pump only, active low
const int PIN_LED        = 21;  // red status LEDs, PWM, HIGH = lit

// =============================== TIMING ==================================
const unsigned long DEBOUNCE_MS          = 100;    // switch and timer contact
const unsigned long MODE_DELAY_MS        = 2000;   // switch moved -> outputs follow
const unsigned long TIMER_GRACE_MS       = 120000; // keep a live run going after the timer ends
const unsigned long CHARGE_TIMEOUT_MS    = 5000;   // capacitor must charge within this
const unsigned long DRAINED_STEADY_MS    = 1000;   // must read drained this long, so a glitch cannot start it
const unsigned long DISCHARGE_WARN_MS    = 10000;  // say so if draining takes longer
const unsigned long FAULT_REST_MS        = 5000;   // a fault cannot be cleared sooner
const unsigned long COMPRESSOR_MIN_RUN_MS   = 5000;
const unsigned long COMPRESSOR_OFF_DELAY_MS = 5000; // switching back within this resumes the run
const unsigned long PUMP_RETRY_MS        = 5000;   // rail must be clean this long after an overcurrent

// =========================== LIGHTS AND BUZZER ===========================
const int LED_PWM_BITS = 12;                    // fine steps, so slow breathing looks smooth
const int LED_FULL = 4095;                      // 100% PWM
const int LED_LOW  = LED_FULL * 40 / 100;       // the "off" half of the selected pulse
const unsigned long LED_PULSE_MS = 500;         // selected pulse, time at each level
const unsigned long LED_BLINK_MS = 100;         // fault blink, on time = off time
const int           LED_FAULT_BLINKS = 3;
const unsigned long LED_FAULT_REPEAT_MS = 10000;
// Time for one breath, in and out. Running must be faster than idle.
const int BREATH_MS_MIN = 500;
const int BREATH_MS_MAX = 30000;
const int DEFAULT_IDLE_BREATH_MS = 5000;
const int DEFAULT_RUN_BREATH_MS = 2500;
// tone() takes the lowest free LEDC channel and channels can share a timer in
// pairs, so channel 4 keeps the buzzer from changing the LED PWM.
const uint8_t LED_PWM_CHANNEL = 4;

const unsigned long BEEP_CLICK_MS = 40;            // switch moved
const unsigned long BEEP_SHORT_MS = 120;           // now off, or (twice) cannot run
const unsigned long BEEP_LONG_MS  = 500;           // now on
const unsigned long BEEP_GAP_MS   = 120;
const int BUZZER_HZ_MIN = 100;
const int BUZZER_HZ_MAX = 8000;

// ================================ ADC ====================================
// All comparisons are done in raw counts. Volts are only for the web page and
// are indicative: the C3 ADC is not linear near the rails.
const int   ADC_MAX = 4095;
const float ADC_REF_V = 3.3f;
const int   CAP_MIN_GAP = 200;       // smallest allowed gap between the two cap settings
const int   CAP_LOW_FLOOR = 60;      // a "discharged" level below this might never be seen
const int   DEFAULT_CAP_LOW = 500;   // 0.40 V
const int   DEFAULT_CAP_HIGH = 3000; // 2.42 V
const int   DEFAULT_PUMP_LIMIT = 500; // uncalibrated guess

// ================================ TYPES ==================================
enum Mode : uint8_t { MODE_OFF, MODE_PUMP, MODE_CHILLER, MODE_BOTH };

enum CompressorPhase : uint8_t {
  COMP_IDLE,      // contacts open, not charging
  COMP_CHARGING,  // capacitor charging, contacts still open
  COMP_RUNNING    // contacts closed
};

enum Test : uint8_t {
  TEST_NONE, TEST_PUMP, TEST_FAN, TEST_COMPRESSOR, TEST_CHARGE,
  TEST_BUZZER, TEST_LIGHTS, TEST_5V, TEST_COUNT
};

struct TestInfo {
  const char *name;
  unsigned long durationMs;
  bool needsTimer;
};
// Every test switches itself off, so a closed browser cannot leave one running.
const TestInfo TESTS[TEST_COUNT] = {
  { "",           0,     false },
  { "pump",       10000, true  },
  { "fan",        10000, false },
  { "compressor", 60000, true  },  // includes the time spent charging
  { "charge",     30000, false },  // contacts stay open, so no timer needed
  { "buzzer",     2000,  false },
  { "lights",     5000,  false },
  { "5v",         5000,  false },
};

struct Debounced {
  uint8_t stable = 0;
  uint8_t candidate = 0;
  unsigned long since = 0;
};

enum WifiPhase : uint8_t { WIFI_WAITING, WIFI_CONNECTING, WIFI_UP };

// ================================ STATE ==================================
// Settings, saved in flash
int capLow    = DEFAULT_CAP_LOW;     // at or below: discharged, a start may begin
int capHigh   = DEFAULT_CAP_HIGH;    // at or above: charged, the contacts may close
int pumpLimit = DEFAULT_PUMP_LIMIT;  // rail reading that cuts the pump, 0 = off until reboot
int buzzerHz  = 2000;
int idleBreathMs = DEFAULT_IDLE_BREATH_MS;
int runBreathMs  = DEFAULT_RUN_BREATH_MS;
String wifiSsid, wifiPass;

// Inputs
Debounced switchInput, timerInput;
bool switchMoved = false;            // true for one loop
bool switchFault = false;            // more than one position active
bool timerOn = false;
bool graceActive = false;
unsigned long graceStart = 0;
int capAdc = 0;
int railAdc = 0;
int railPeak = 0;

// Mode
Mode selectedMode = MODE_OFF;        // where the switch is
Mode currentMode = MODE_OFF;         // what is in effect
unsigned long selectedAt = 0;
bool wantPump = false;
bool wantCompressor = false;

// Outputs
bool pumpOn = false;
bool fanOn = false;
bool compressorOn = false;
bool charging = false;               // charge output is on
bool toneOn = false;
int ledDuty = 0;

// Pump and compressor cycle, see updatePumpAndCompressor()
bool cycleActive = false;            // pump or compressor in use, so the capacitor is charging
bool cycleCharged = false;           // the capacitor has been seen charged in this cycle
bool capDrained = false;             // rested: a cycle may start
CompressorPhase compPhase = COMP_IDLE;
unsigned long chargeStart = 0;
unsigned long runStart = 0;
bool stopping = false;               // demand gone, contacts held for the off-delay
unsigned long stopStart = 0;
bool draining = false;               // wanted, but waiting for the capacitor to drain
unsigned long drainStart = 0;
bool capLowSeen = false;             // charge output off and reading at or below capLow
unsigned long capLowSince = 0;
bool drainTiming = false;            // measuring how long the capacitor takes to drain
unsigned long drainTimingStart = 0;
int drainFromAdc = 0;                // reading when charging stopped
unsigned long lastDrainMs = 0;

// Capacitor fault, stops the pump and the compressor: latched until cleared on purpose
bool fault = false;
bool faultClearRequested = false;
unsigned long faultAt = 0;
char faultText[96] = "";             // kept after clearing, so the page can still show it

// Pump overcurrent
bool pumpTripped = false;
unsigned long pumpTripAt = 0;        // last overcurrent sample
bool pumpSitsOut = false;            // tripped: stays off for the rest of this cycle
int pumpTripAdc = 0;                 // reading that caused the last trip
unsigned int pumpTripCount = 0;

// Output test
Test activeTest = TEST_NONE;
unsigned long testStart = 0;

// Beeps
unsigned long beepStart = 0;
unsigned long beepMs = 0;
uint8_t beepCount = 0;

// Network
Preferences prefs;
WebServer server(80);
DNSServer dnsServer;
WifiPhase wifiPhase = WIFI_WAITING;
bool apMode = false;
bool otaReady = false;
bool wifiReconnectRequested = false;
unsigned long wifiAttemptAt = 0;

// ================================ SETUP ==================================
void setup() {
  Serial.begin(115200);

  // Levels are written before the pins become outputs, so nothing glitches on.
  const int offAtBoot[] = { PIN_CAP_CHARGE, PIN_COMPRESSOR, PIN_PUMP, PIN_FAN, PIN_BUZZER, PIN_LED };
  for (int pin : offAtBoot) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  digitalWrite(PIN_5V, HIGH);
  pinMode(PIN_5V, OUTPUT);

  pinMode(PIN_CAP_SENSE, INPUT);
  pinMode(PIN_RAIL_SENSE, INPUT);
  // Active low with pull-ups: an unconnected timer or switch reads as off.
  pinMode(PIN_TIMER, INPUT_PULLUP);
  pinMode(PIN_SWITCH_2, INPUT_PULLUP);
  pinMode(PIN_SWITCH_3, INPUT_PULLUP);
  pinMode(PIN_SWITCH_4, INPUT_PULLUP);
  analogReadResolution(12);

  if (!ledcAttachChannel(PIN_LED, 5000, LED_PWM_BITS, LED_PWM_CHANNEL)) DBG("[LED] PWM attach failed\n");
  ledcWrite(PIN_LED, 0);

  loadSettings();
  startWifi();
  registerRoutes();
}

// ================================= LOOP ==================================
// Nothing in here may wait: this loop is what enforces the lockouts.
void loop() {
  readInputs();
  updateTimerGrace();
  updateMode();
  updateTest();
  updateDemand();

  updateFaultReset();
  updatePumpAndCompressor();
  updateFan();
  digitalWrite(PIN_5V, activeTest == TEST_5V ? LOW : HIGH);

  updateBuzzer();
  updateLights();

  serviceWifi();
  if (apMode) dnsServer.processNextRequest();
  else if (wifiPhase == WIFI_UP) ArduinoOTA.handle();
  server.handleClient();
}

// ================================ INPUTS =================================
int readAdc(int pin) {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  return sum / 8;
}

// Accepts a new value once it has been steady for DEBOUNCE_MS.
bool debounce(Debounced &d, uint8_t raw) {
  if (raw != d.candidate) {
    d.candidate = raw;
    d.since = millis();
  } else if (raw != d.stable && millis() - d.since >= DEBOUNCE_MS) {
    d.stable = raw;
    return true;
  }
  return false;
}

void readInputs() {
  uint8_t raw = (digitalRead(PIN_SWITCH_2) == LOW ? 1 : 0) |
                (digitalRead(PIN_SWITCH_3) == LOW ? 2 : 0) |
                (digitalRead(PIN_SWITCH_4) == LOW ? 4 : 0);
  switchMoved = debounce(switchInput, raw);
  debounce(timerInput, digitalRead(PIN_TIMER) == LOW ? 1 : 0);

  capAdc = readAdc(PIN_CAP_SENSE);
  railAdc = readAdc(PIN_RAIL_SENSE);
  if (railAdc > railPeak) railPeak = railAdc;
}

// ============================ MECHANICAL TIMER ===========================
// Nothing starts while the timer contact is open. If it opens during a run,
// whatever is already running may carry on for TIMER_GRACE_MS so the timer can
// be wound up again; moving the switch restarts that countdown. The grace never
// starts a load that is off (see updateDemand()).
void updateTimerGrace() {
  bool wasOn = timerOn;
  timerOn = timerInput.stable;
  bool anythingOn = pumpOn || compressorOn;

  if (timerOn || !anythingOn) {
    graceActive = false;
  } else if (wasOn) {
    graceActive = true;
    graceStart = millis();
    DBG("[TIMER] ended during a run, grace started\n");
  } else if (graceActive) {
    if (switchMoved) graceStart = millis();
    if (millis() - graceStart >= TIMER_GRACE_MS) graceActive = false;
  }
}

// ================================= MODE ==================================
void updateMode() {
  if (switchMoved) {
    switchFault = false;
    switch (switchInput.stable) {
      case 0: selectedMode = MODE_OFF;     break;
      case 1: selectedMode = MODE_PUMP;    break;
      case 2: selectedMode = MODE_CHILLER; break;
      case 4: selectedMode = MODE_BOTH;    break;
      default:                       // two positions at once: wiring fault
        selectedMode = MODE_OFF;
        switchFault = true;
        break;
    }
    selectedAt = millis();
    beep(1, BEEP_CLICK_MS);
  }

  if (currentMode != selectedMode && millis() - selectedAt >= MODE_DELAY_MS) {
    currentMode = selectedMode;
    if (currentMode == MODE_OFF) faultClearRequested = fault;
    DBG("[MODE] %d\n", currentMode);
  }
}

// Turns mode or test into demand for the pump and the compressor. Demand is
// only a request: updatePumpAndCompressor() applies the lockouts.
void updateDemand() {
  bool pump = currentMode == MODE_PUMP || currentMode == MODE_BOTH || activeTest == TEST_PUMP;
  bool compressor = currentMode == MODE_CHILLER || currentMode == MODE_BOTH || activeTest == TEST_COMPRESSOR;

  wantPump       = pump       && (timerOn || (graceActive && pumpOn));
  wantCompressor = compressor && (timerOn || (graceActive && compressorOn));

  // Beep when a mode takes effect, or when the timer lets a waiting mode start.
  static Mode lastMode = MODE_OFF;
  static bool lastAble = false;
  bool able = currentMode != MODE_OFF && !fault && (wantPump || wantCompressor);
  if (currentMode != lastMode) {
    if (currentMode == MODE_OFF) beep(1, BEEP_SHORT_MS);
    else if (able)               beep(1, BEEP_LONG_MS);
    else                         beep(2, BEEP_SHORT_MS);
  } else if (able && !lastAble) {
    beep(1, BEEP_LONG_MS);
  }
  lastMode = currentMode;
  lastAble = able;
}

// ============================== OUTPUT TESTS =============================
// Why a test cannot run right now, or nullptr if it can.
const char *testBlockedReason(Test t) {
  if (switchFault || selectedMode != MODE_OFF || currentMode != MODE_OFF) return "Turn the switch to Off first";
  if (TESTS[t].needsTimer && !timerOn) return "Wind the timer first";
  if ((t == TEST_PUMP || t == TEST_COMPRESSOR || t == TEST_CHARGE) && fault) return "Clear the fault first";
  if (t == TEST_CHARGE && compPhase != COMP_IDLE && activeTest != TEST_CHARGE) return "Compressor is still stopping";
  if (t == TEST_PUMP && activeTest != TEST_PUMP && !capDrained) return "Capacitor is still draining";
  return nullptr;
}

// Ends the running test when its time is up or a lockout applies.
void updateTest() {
  if (activeTest == TEST_NONE) return;
  if (millis() - testStart >= TESTS[activeTest].durationMs || testBlockedReason(activeTest)) {
    DBG("[TEST] %s ended\n", TESTS[activeTest].name);
    activeTest = TEST_NONE;
  }
}

// =========================== PUMP AND COMPRESSOR =========================
void raiseFault() {
  fault = true;
  faultClearRequested = false;
  faultAt = millis();
  snprintf(faultText, sizeof(faultText), "Capacitor only reached %.2f V of %.2f V in %lu s",
           toVolts(capAdc), toVolts(capHigh), CHARGE_TIMEOUT_MS / 1000);
  DBG("[FAULT] %s\n", faultText);
}

// A fault clears only when asked: by turning the switch to Off or from the web
// page, and never sooner than FAULT_REST_MS after it happened.
void updateFaultReset() {
  if (fault && faultClearRequested && millis() - faultAt >= FAULT_REST_MS) {
    fault = false;
    faultClearRequested = false;
    DBG("[FAULT] cleared\n");
  }
}

// True once the capacitor has read drained without a break for DRAINED_STEADY_MS.
// Also measures how long the drain took, for the web page.
bool updateDrain() {
  bool low = !charging && capAdc <= capLow;
  if (low && !capLowSeen) capLowSince = millis();
  capLowSeen = low;
  bool drained = low && millis() - capLowSince >= DRAINED_STEADY_MS;

  if (charging) {
    drainTiming = capAdc > capLow;
    drainTimingStart = millis();
    drainFromAdc = capAdc;
  } else if (drainTiming && drained) {
    drainTiming = false;
    lastDrainMs = capLowSince - drainTimingStart;
  }
  return drained;
}

// The start lockout, and the only writer of the charge, compressor and pump pins.
//
// The pump and the compressor share one capacitor, so they share one cycle:
//
//   REST   both off, charge output off. A cycle starts only when the capacitor
//          has read discharged (<= capLow) for DRAINED_STEADY_MS.
//   CYCLE  charge output on for as long as the pump or the compressor is in use.
//          The pump runs from the start of the cycle. The compressor contacts
//          close once the capacitor is seen charged (>= capHigh), and are held
//          for the minimum run time and the off-delay. If the capacitor is not
//          charged within CHARGE_TIMEOUT_MS, everything stops with a fault.
//
// Nothing can join a cycle that is already going, because the capacitor is
// charged by then. If the switch asks for something that is not in this cycle,
// the cycle is ended, the capacitor drains, and everything wanted starts together.
//
// The drain is the rest period: every cycle leaves the capacitor charged, and
// there is no other way to start. It also survives a reboot, because the charge
// is in the capacitor and not in memory.
//
// A capacitor that is slow to drain is not a fault. It cannot do any harm while
// everything is off, so the start just waits for it.
void updatePumpAndCompressor() {
  capDrained = updateDrain();
  updatePumpCutoff();

  bool runPump = pumpOn && wantPump && !pumpTripped && !fault;
  bool closeContacts = false;
  bool wait = false;

  if (fault) {
    compPhase = COMP_IDLE;
  } else if (!cycleActive) {
    bool startPump = wantPump && !pumpTripped;
    if (startPump || wantCompressor) {
      if (capDrained) {
        cycleActive = true;
        cycleCharged = false;
        chargeStart = millis();
        runPump = startPump;
        pumpSitsOut = wantPump && pumpTripped;
        if (wantCompressor) compPhase = COMP_CHARGING;
      } else {
        wait = true;
      }
    }
  } else {
    if (capAdc >= capHigh) cycleCharged = true;

    // Something wanted that is not in this cycle: end it and start over.
    bool pumpMissing = wantPump && !pumpOn && !pumpTripped && !pumpSitsOut;
    bool compressorMissing = wantCompressor && compPhase == COMP_IDLE;
    bool startOver = pumpMissing || compressorMissing;
    bool keepCompressor = wantCompressor && !startOver;
    if (startOver) runPump = false;

    if (!cycleCharged && millis() - chargeStart >= CHARGE_TIMEOUT_MS) {
      runPump = false;
      compPhase = COMP_IDLE;
      raiseFault();
    } else if (compPhase == COMP_CHARGING) {
      if (!keepCompressor) {
        compPhase = COMP_IDLE;
      } else if (cycleCharged) {
        compPhase = COMP_RUNNING;
        runStart = millis();
        stopping = false;
        closeContacts = true;
      }
    } else if (compPhase == COMP_RUNNING) {
      if (keepCompressor) {
        stopping = false;
      } else if (!stopping) {
        stopping = true;
        stopStart = millis();
      }
      bool mayStop = stopping &&
                     millis() - runStart >= COMPRESSOR_MIN_RUN_MS &&
                     millis() - stopStart >= COMPRESSOR_OFF_DELAY_MS;
      if (mayStop) compPhase = COMP_IDLE;
      else closeContacts = true;
    }
  }
  if (compPhase != COMP_RUNNING) stopping = false;

  if (wait && !draining) drainStart = millis();
  draining = wait;

  // Charging follows from what is on, so neither load can run without it.
  cycleActive = runPump || compPhase != COMP_IDLE;
  bool chargeCap = cycleActive || (activeTest == TEST_CHARGE && !fault);

  digitalWrite(PIN_CAP_CHARGE, chargeCap ? HIGH : LOW);
  digitalWrite(PIN_COMPRESSOR, closeContacts ? HIGH : LOW);
  digitalWrite(PIN_PUMP, runPump ? HIGH : LOW);
  charging = chargeCap;
  compressorOn = closeContacts;
  pumpOn = runPump;
}

// Too much rail current cuts the pump on the same loop. It is tried again once
// the rail has been clean for PUMP_RETRY_MS and the capacitor has drained. If the
// compressor is running it is not disturbed: the pump sits out that cycle, or
// until the switch asks for the pump again.
void updatePumpCutoff() {
  bool over = pumpLimit > 0 && railAdc > pumpLimit;

  if (over && (pumpOn || pumpTripped)) {
    if (!pumpTripped) {
      pumpTripped = true;
      pumpTripCount++;
      pumpTripAdc = railAdc;
      DBG("[PUMP] overcurrent, adc %d > %d\n", railAdc, pumpLimit);
    }
    if (pumpOn) pumpSitsOut = true;
    pumpTripAt = millis();
  } else if (pumpTripped && millis() - pumpTripAt >= PUMP_RETRY_MS) {
    pumpTripped = false;
  }
  if (!wantPump || !cycleActive) pumpSitsOut = false;
}

// The condenser fan always runs with the compressor. A test can only add to that.
void updateFan() {
  fanOn = compressorOn || activeTest == TEST_FAN;
  digitalWrite(PIN_FAN, fanOn ? HIGH : LOW);
}

// ============================ BUZZER AND LIGHTS ==========================
void beep(uint8_t count, unsigned long ms) {
  beepCount = count;
  beepMs = ms;
  beepStart = millis();
}

void updateBuzzer() {
  bool want = activeTest == TEST_BUZZER;
  if (beepCount > 0) {
    unsigned long elapsed = millis() - beepStart;
    unsigned long period = beepMs + BEEP_GAP_MS;
    if (elapsed >= beepCount * period) beepCount = 0;
    else if (elapsed % period < beepMs) want = true;
  }
  if (want == toneOn) return;
  toneOn = want;
  if (want) {
    tone(PIN_BUZZER, buzzerHz);
  } else {
    noTone(PIN_BUZZER);
    digitalWrite(PIN_BUZZER, LOW);   // never leave DC on the buzzer
  }
}

// Off:                        breathe at the idle pace
// Selected, not running yet:  pulse between 40% and 100%, never dark
// Running:                    breathe at the faster running pace
// Fault or pump cutoff:       a few quick blinks now and then, on top of the above
void updateLights() {
  static float phase = 0;             // position within a breath, 0 to 1, dark at 0
  static unsigned long lastUpdate = 0;
  static bool hadProblem = false;
  static unsigned long problemAt = 0;
  unsigned long now = millis();
  unsigned long elapsed = now - lastUpdate;
  lastUpdate = now;

  bool problem = fault || pumpTripped;
  if (problem && !hadProblem) problemAt = now;
  hadProblem = problem;
  unsigned long blinkTime = (now - problemAt) % LED_FAULT_REPEAT_MS;

  bool running = pumpOn || compressorOn;
  bool changing = selectedMode != currentMode;

  int duty;
  if (activeTest == TEST_LIGHTS) {
    duty = LED_FULL;
  } else if (problem && blinkTime < 2 * LED_BLINK_MS * LED_FAULT_BLINKS) {
    duty = (blinkTime / LED_BLINK_MS) % 2 == 0 ? LED_FULL : 0;
  } else if (selectedMode != MODE_OFF && (changing || !running)) {
    duty = ((now - selectedAt) / LED_PULSE_MS) % 2 == 0 ? LED_FULL : LED_LOW;
    phase = 0.5f;                     // breathing takes over from full brightness
  } else {
    phase += (float)elapsed / (running ? runBreathMs : idleBreathMs);
    phase -= floorf(phase);
    float level = (1.0f - cosf(phase * 2.0f * PI)) / 2.0f;
    duty = (int)(level * level * LED_FULL);   // squared: looks even to the eye
  }
  if (duty == ledDuty) return;
  ledDuty = duty;
  ledcWrite(PIN_LED, duty);
}

// ================================ SETTINGS ===============================
float toVolts(int adc) { return adc * ADC_REF_V / ADC_MAX; }

int toAdc(float volts) {
  if (!(volts > 0)) return 0;
  if (volts > ADC_REF_V) return ADC_MAX;
  return (int)(volts / ADC_REF_V * ADC_MAX + 0.5f);
}

// The gap between the two levels is what stops the contacts closing on a
// capacitor that never drained, so it is checked on every save and every load.
bool capLevelsValid(int low, int high) {
  return low >= CAP_LOW_FLOOR && high <= ADC_MAX && high - low >= CAP_MIN_GAP;
}

bool breathsValid(int idle, int running) {
  return running >= BREATH_MS_MIN && idle <= BREATH_MS_MAX && running < idle;
}

void loadSettings() {
  prefs.begin("chiller", false);
  wifiSsid  = prefs.getString("ssid", MYSSIDIOT);
  wifiPass  = prefs.getString("pass", MYPSKIOT);
  capLow    = prefs.getInt("capdis", DEFAULT_CAP_LOW);
  capHigh   = prefs.getInt("capchg", DEFAULT_CAP_HIGH);
  pumpLimit = prefs.getInt("adcmax", DEFAULT_PUMP_LIMIT);
  buzzerHz  = prefs.getInt("buzzerhz", 2000);
  idleBreathMs = prefs.getInt("breathms", DEFAULT_IDLE_BREATH_MS);
  runBreathMs  = prefs.getInt("runbreathms", DEFAULT_RUN_BREATH_MS);
  prefs.end();

  if (!capLevelsValid(capLow, capHigh)) {
    capLow = DEFAULT_CAP_LOW;
    capHigh = DEFAULT_CAP_HIGH;
  }
  if (pumpLimit <= 0 || pumpLimit > ADC_MAX) pumpLimit = DEFAULT_PUMP_LIMIT;
  if (buzzerHz < BUZZER_HZ_MIN || buzzerHz > BUZZER_HZ_MAX) buzzerHz = 2000;
  if (!breathsValid(idleBreathMs, runBreathMs)) {
    idleBreathMs = DEFAULT_IDLE_BREATH_MS;
    runBreathMs = DEFAULT_RUN_BREATH_MS;
  }
}

void saveInt(const char *key, int value) {
  prefs.begin("chiller", false);
  prefs.putInt(key, value);
  prefs.end();
}

// =============================== WEB SERVER ==============================
void registerRoutes() {
  server.on("/", HTTP_GET, []() { server.send(200, "text/html", apMode ? PAGE_WIFI : PAGE_MAIN); });
  server.on("/control", HTTP_GET, []() { server.send(200, "text/html", PAGE_MAIN); });
  server.on("/wifi", HTTP_GET, []() { server.send(200, "text/html", PAGE_WIFI); });
  server.on("/save", HTTP_POST, handleSaveWifi);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/test", HTTP_POST, handleTest);
  server.on("/api/clearfault", HTTP_POST, []() { faultClearRequested = fault; sendOk(); });
  server.on("/api/capacitor", HTTP_POST, handleSetCapacitor);
  server.on("/api/pumplimit", HTTP_POST, handleSetPumpLimit);
  server.on("/api/peakreset", HTTP_POST, []() { railPeak = 0; pumpTripCount = 0; sendOk(); });
  server.on("/api/buzzer", HTTP_POST, handleSetBuzzer);
  server.on("/api/breath", HTTP_POST, handleSetBreath);
  server.onNotFound([]() {
    if (apMode) server.send(200, "text/html", PAGE_WIFI);   // captive portal probe
    else server.send(404, "text/plain", "Not found");
  });
}

void sendOk() { server.send(200, "text/plain", "ok"); }
void sendError(const char *message) { server.send(400, "text/plain", message); }

unsigned long msLeft(bool active, unsigned long start, unsigned long duration) {
  unsigned long elapsed = millis() - start;
  return active && elapsed < duration ? duration - elapsed : 0;
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_BROWNOUT: return "supply voltage dipped";
    case ESP_RST_SW:       return "software update or restart";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    default:               return "other";
  }
}

const char *yn(bool v) { return v ? "true" : "false"; }

void handleStatus() {
  static char json[1400];
  unsigned long now = millis();
  int n = snprintf(json, sizeof(json),
    "{\"selected\":%d,\"mode\":%d,\"modeMs\":%lu,\"switchFault\":%s,"
    "\"timer\":%s,\"graceMs\":%lu,"
    "\"pump\":%s,\"compressor\":%s,\"fan\":%s,\"charge\":%s,\"buzzer\":%s,\"lights\":%s,"
    "\"wantPump\":%s,\"wantCompressor\":%s,"
    "\"phase\":%d,\"runMs\":%lu,\"stopping\":%s,\"stopMs\":%lu,\"draining\":%s,\"slowDrain\":%s,"
    "\"drainMs\":%lu,\"lastDrainMs\":%lu,\"drainFromV\":%.2f,"
    "\"capV\":%.2f,\"capAdc\":%d,\"capLowV\":%.2f,\"capHighV\":%.2f,"
    "\"fault\":%s,\"faultText\":\"%s\",\"faultClearing\":%s,\"faultAgoMs\":%lu,"
    "\"pumpTripped\":%s,\"pumpSitsOut\":%s,\"pumpRetryMs\":%lu,\"pumpTrips\":%u,\"pumpTripV\":%.2f,"
    "\"pumpLimitV\":%.2f,\"railV\":%.2f,\"railAdc\":%d,\"railPeakV\":%.2f,"
    "\"buzzerHz\":%d,\"idleBreathMs\":%d,\"runBreathMs\":%d,\"uptimeMs\":%lu,\"reset\":\"%s\","
    "\"test\":\"%s\",\"testMs\":%lu,\"blocked\":{",
    selectedMode, currentMode,
    msLeft(currentMode != selectedMode, selectedAt, MODE_DELAY_MS), yn(switchFault),
    yn(timerOn), msLeft(graceActive, graceStart, TIMER_GRACE_MS),
    yn(pumpOn), yn(compressorOn), yn(fanOn), yn(charging), yn(toneOn), yn(ledDuty > 0),
    yn(wantPump), yn(wantCompressor),
    compPhase, compressorOn ? now - runStart : 0UL, yn(stopping),
    max(msLeft(stopping, stopStart, COMPRESSOR_OFF_DELAY_MS), msLeft(stopping, runStart, COMPRESSOR_MIN_RUN_MS)),
    yn(draining), yn(draining && now - drainStart >= DISCHARGE_WARN_MS),
    drainTiming && !charging ? now - drainTimingStart : 0UL, lastDrainMs, toVolts(drainFromAdc),
    toVolts(capAdc), capAdc, toVolts(capLow), toVolts(capHigh),
    yn(fault), faultText, yn(faultClearRequested), faultText[0] ? now - faultAt : 0UL,
    yn(pumpTripped), yn(pumpSitsOut), msLeft(pumpTripped, pumpTripAt, PUMP_RETRY_MS), pumpTripCount, toVolts(pumpTripAdc),
    toVolts(pumpLimit), toVolts(railAdc), railAdc, toVolts(railPeak),
    buzzerHz, idleBreathMs, runBreathMs, now, resetReason(),
    TESTS[activeTest].name, msLeft(activeTest != TEST_NONE, testStart, TESTS[activeTest].durationMs));

  for (int t = TEST_NONE + 1; t < TEST_COUNT; t++) {
    const char *why = testBlockedReason((Test)t);
    n += snprintf(json + n, sizeof(json) - n, "%s\"%s\":\"%s\"",
                  t > 1 ? "," : "", TESTS[t].name, why ? why : "");
  }
  snprintf(json + n, sizeof(json) - n, "}}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// name=pump starts a test, name= (empty) stops whichever is running.
void handleTest() {
  String name = server.arg("name");
  if (name.length() == 0) {
    activeTest = TEST_NONE;
    return sendOk();
  }
  for (int t = TEST_NONE + 1; t < TEST_COUNT; t++) {
    if (name != TESTS[t].name) continue;
    const char *why = testBlockedReason((Test)t);
    if (why) return sendError(why);
    activeTest = (Test)t;
    testStart = millis();
    DBG("[TEST] %s started\n", TESTS[t].name);
    return sendOk();
  }
  sendError("Unknown test");
}

void handleSetCapacitor() {
  float lowV = server.arg("low").toFloat();
  float highV = server.arg("high").toFloat();
  int low = toAdc(lowV);
  int high = toAdc(highV);
  if (highV > ADC_REF_V) return sendError("The highest voltage the sensor can read is 3.30 V");
  if (low < CAP_LOW_FLOOR) return sendError("Discharged level must be at least 0.05 V");
  if (!capLevelsValid(low, high)) return sendError("Charged level must be at least 0.17 V above discharged");
  // Raising the drained level during a run would cut the rest that follows it.
  if (cycleActive) return sendError("Stop the pump and compressor first");
  capLow = low;
  capHigh = high;
  saveInt("capdis", capLow);
  saveInt("capchg", capHigh);
  sendOk();
}

// 0 turns the cutoff off for calibration. It is not saved, so a restart always
// brings the protection back.
void handleSetPumpLimit() {
  String v = server.arg("volts");
  if (v.length() == 0) return sendError("Enter a voltage");
  float volts = v.toFloat();
  if (volts < 0 || volts > ADC_REF_V) return sendError("Enter a value from 0 to 3.30 V");
  pumpLimit = toAdc(volts);
  if (pumpLimit > 0) saveInt("adcmax", pumpLimit);
  sendOk();
}

void handleSetBuzzer() {
  int hz = server.arg("hz").toInt();
  if (hz < BUZZER_HZ_MIN || hz > BUZZER_HZ_MAX) return sendError("Enter a pitch from 100 to 8000 Hz");
  buzzerHz = hz;
  saveInt("buzzerhz", buzzerHz);
  if (toneOn) tone(PIN_BUZZER, buzzerHz);
  sendOk();
}

void handleSetBreath() {
  int idle = (int)(server.arg("idle").toFloat() * 1000 + 0.5f);
  int running = (int)(server.arg("running").toFloat() * 1000 + 0.5f);
  if (running < BREATH_MS_MIN || idle > BREATH_MS_MAX) return sendError("Enter times from 0.5 to 30 seconds");
  if (!breathsValid(idle, running)) return sendError("Running must be faster (fewer seconds) than idle");
  idleBreathMs = idle;
  runBreathMs = running;
  saveInt("breathms", idleBreathMs);
  saveInt("runbreathms", runBreathMs);
  sendOk();
}

// ================================== WIFI =================================
// Polled from loop(), never blocks. If the saved network cannot be reached the
// "chiller" access point comes up, and the saved network keeps being retried.
const char *HOSTNAME = "chiller";
const unsigned long WIFI_TIMEOUT_MS = 10000;
const unsigned long WIFI_RETRY_MS = 3000;

void startWifi() {
  wifiAttemptAt = millis();
  wifiPhase = WIFI_CONNECTING;
  WiFi.mode(apMode ? WIFI_AP_STA : WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // right after begin()
  DBG("[WIFI] connecting\n");
}

void startAccessPoint() {
  apMode = true;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(HOSTNAME);
  dnsServer.start(53, "*", WiFi.softAPIP());
  server.begin();
  DBG("[WIFI] access point up at %s\n", WiFi.softAPIP().toString().c_str());
}

void onWifiConnected() {
  wifiPhase = WIFI_UP;
  wifiAttemptAt = millis();
  if (apMode) {
    dnsServer.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    apMode = false;
  }
  server.begin();
  if (!otaReady) {
    otaReady = true;
    ArduinoOTA.setHostname(HOSTNAME);   // also starts mDNS: chiller.local
    ArduinoOTA.begin();
    MDNS.addService("http", "tcp", 80);
  }
  DBG("[WIFI] connected, http://%s/\n", WiFi.localIP().toString().c_str());
}

void serviceWifi() {
  if (wifiReconnectRequested) {
    wifiReconnectRequested = false;
    startWifi();
    return;
  }
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected) {
    if (wifiPhase != WIFI_UP) onWifiConnected();
  } else if (wifiPhase == WIFI_CONNECTING) {
    if (millis() - wifiAttemptAt >= WIFI_TIMEOUT_MS) {
      wifiPhase = WIFI_WAITING;
      if (!apMode) startAccessPoint();
    }
  } else if (millis() - wifiAttemptAt >= WIFI_RETRY_MS) {
    startWifi();
  }
}

void handleSaveWifi() {
  String ssid = server.arg("ssid");
  if (ssid.length() == 0) return sendError("Enter a network name");
  wifiSsid = ssid;
  wifiPass = server.arg("pass");
  prefs.begin("chiller", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.end();
  server.send(200, "text/html", PAGE_WIFI_SAVED);
  wifiReconnectRequested = true;        // on the next loop, after this reply is sent
}
