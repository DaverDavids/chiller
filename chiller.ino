/*
  Chiller - ESP32-C3 Super Mini firmware

  A 4-position switch picks what runs, an external mechanical timer decides
  whether anything may run at all:

    1  Off       nothing runs (not wired: "no other position active" means Off)
    2  Pump      pump
    3  Chiller   compressor + condenser fan
    4  Both      pump + compressor + condenser fan

  When the switch moves, the lights go to full and the buzzer clicks straight
  away. The outputs follow MODE_DELAY_MS later, with a longer beep.

  loop() reads top to bottom: inputs -> mode -> lockouts -> outputs. WiFi, the
  web page and updates run in networkTask(), at a lower priority, so nothing on
  the network can hold up the lockouts. The two share the state below: anything
  in the network code that touches it must hold a StateLock, and must let go of
  it before sending a reply.

  Each output pin is written in exactly one place. The capacitor charge and
  compressor pins are written ONLY in updateCompressor(); do not add another
  digitalWrite() on either of them.

  Needs ESP32 Arduino core 3.x.
*/

#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_rom_crc.h>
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
const unsigned long LOOP_MS              = 5;      // pause between passes of loop()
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

enum WifiPhase : uint8_t {
  WIFI_WAITING,     // radio quiet until the next attempt
  WIFI_CONNECTING,
  WIFI_UP
};

// ================================ STATE ==================================
// Shared by loop() and networkTask(), see the note at the top.
SemaphoreHandle_t stateMutex;
struct StateLock {
  StateLock()  { xSemaphoreTake(stateMutex, portMAX_DELAY); }
  ~StateLock() { xSemaphoreGive(stateMutex); }
};

// Settings, saved in flash
int capLow    = DEFAULT_CAP_LOW;     // at or below: discharged, a start may begin
int capHigh   = DEFAULT_CAP_HIGH;    // at or above: charged, the contacts may close
int pumpLimit = DEFAULT_PUMP_LIMIT;  // rail reading that cuts the pump, 0 = off until reboot
int buzzerHz  = 2000;
int idleBreathMs = DEFAULT_IDLE_BREATH_MS;
int runBreathMs  = DEFAULT_RUN_BREATH_MS;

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
bool updating = false;               // new firmware is arriving, everything winds down

// Outputs
bool pumpOn = false;
bool fanOn = false;
bool compressorOn = false;
bool charging = false;               // charge output is on
bool toneOn = false;
int ledDuty = 0;

// Compressor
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

// Compressor fault: latched until cleared on purpose
bool fault = false;
bool faultClearRequested = false;
unsigned long faultAt = 0;
char faultText[96] = "";             // kept after clearing, so the page can still show it

// Pump overcurrent
bool pumpTripped = false;
unsigned long pumpTripAt = 0;        // last overcurrent sample
int pumpTripAdc = 0;                 // reading that caused the last trip
unsigned int pumpTripCount = 0;

// Output test
Test activeTest = TEST_NONE;
unsigned long testStart = 0;

// Beeps
unsigned long beepStart = 0;
unsigned long beepMs = 0;
uint8_t beepCount = 0;

// Network: used only by networkTask(), so not covered by StateLock
Preferences prefs;
WebServer server(80);
DNSServer dnsServer;
String wifiSsid, wifiPass;
WifiPhase wifiPhase = WIFI_WAITING;
unsigned long wifiPhaseAt = 0;
unsigned int wifiFailedTries = 0;    // in a row
unsigned int wifiDrops = 0;
bool apMode = false;
bool otaReady = false;
const char *otaResult = "";          // why the last wireless update failed
bool wifiReconnectRequested = false;

// ================================ SETUP ==================================
void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);            // drop debug text rather than wait for a computer
#endif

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

  stateMutex = xSemaphoreCreateMutex();
  vTaskPrioritySet(NULL, 2);           // loop() goes ahead of networkTask()
  if (xTaskCreate(networkTask, "network", 8192, NULL, 1, NULL) != pdPASS) DBG("[WIFI] task failed to start\n");
  enableLoopWDT();                     // restart, with outputs off, if loop() ever hangs
}

// ================================= LOOP ==================================
// Nothing in here may wait: this loop is what enforces the lockouts.
void loop() {
  {
    StateLock lock;
    readInputs();
    updateTimerGrace();
    updateMode();
    updateTest();
    updateDemand();

    updateFaultReset();
    updateCompressor();
    updateFan();
    updatePump();
    digitalWrite(PIN_5V, activeTest == TEST_5V ? LOW : HIGH);

    updateBuzzer();
    updateLights();
  }
  delay(LOOP_MS);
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
// only a request: updatePump() and updateCompressor() apply their own lockouts.
void updateDemand() {
  bool pump = currentMode == MODE_PUMP || currentMode == MODE_BOTH || activeTest == TEST_PUMP;
  bool compressor = currentMode == MODE_CHILLER || currentMode == MODE_BOTH || activeTest == TEST_COMPRESSOR;

  wantPump       = pump       && !updating && (timerOn || (graceActive && pumpOn));
  wantCompressor = compressor && !updating && (timerOn || (graceActive && compressorOn));

  // Beep when a mode takes effect, or when the timer lets a waiting mode start.
  static Mode lastMode = MODE_OFF;
  static bool lastAble = false;
  bool able = currentMode != MODE_OFF && (wantPump || (wantCompressor && !fault));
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
  if ((t == TEST_COMPRESSOR || t == TEST_CHARGE) && fault) return "Clear the fault first";
  if (t == TEST_CHARGE && compPhase != COMP_IDLE && activeTest != TEST_CHARGE) return "Compressor is still stopping";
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

// =============================== COMPRESSOR ==============================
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

// The start lockout, and the only writer of the charge and compressor pins:
//
//   IDLE      leaves only when the capacitor has read discharged (<= capLow)
//             for DRAINED_STEADY_MS with the charge output off
//   CHARGING  closes the contacts only when it is seen charged (>= capHigh),
//             and faults if that takes longer than CHARGE_TIMEOUT_MS
//   RUNNING   holds the contacts for the minimum run time and the off-delay
//
// The drain is the compressor's rest period: every stop leaves the capacitor
// charged, and there is no other way back to CHARGING. It also survives a reboot,
// because the charge is in the capacitor and not in memory.
//
// A capacitor that is slow to drain is not a fault. It cannot do any harm while
// the contacts are open, so the start just waits for it.
void updateCompressor() {
  bool drained = updateDrain();
  bool closeContacts = false;
  bool chargeCap = false;
  bool wait = false;

  if (fault) {
    compPhase = COMP_IDLE;
  } else if (compPhase == COMP_IDLE) {
    if (wantCompressor) {
      if (drained) {
        compPhase = COMP_CHARGING;
        chargeStart = millis();
      } else {
        wait = true;
      }
    } else if (activeTest == TEST_CHARGE) {
      chargeCap = true;              // charge only, the contacts stay open
    }
  } else if (compPhase == COMP_CHARGING) {
    if (!wantCompressor) {
      compPhase = COMP_IDLE;
    } else if (millis() - chargeStart >= CHARGE_TIMEOUT_MS) {
      compPhase = COMP_IDLE;
      raiseFault();
    } else {
      chargeCap = true;
      if (capAdc >= capHigh) {
        compPhase = COMP_RUNNING;
        runStart = millis();
        stopping = false;
        closeContacts = true;
      }
    }
  } else {
    if (wantCompressor) {
      stopping = false;
    } else if (!stopping) {
      stopping = true;
      stopStart = millis();
    }
    bool mayStop = stopping &&
                   millis() - runStart >= COMPRESSOR_MIN_RUN_MS &&
                   millis() - stopStart >= COMPRESSOR_OFF_DELAY_MS;
    if (mayStop) {
      compPhase = COMP_IDLE;
    } else {
      closeContacts = true;
      chargeCap = true;
    }
  }
  if (compPhase != COMP_RUNNING) stopping = false;

  if (wait && !draining) drainStart = millis();
  draining = wait;

  digitalWrite(PIN_COMPRESSOR, closeContacts ? HIGH : LOW);
  digitalWrite(PIN_CAP_CHARGE, chargeCap ? HIGH : LOW);
  compressorOn = closeContacts;
  charging = chargeCap;
}

// The condenser fan always runs with the compressor. A test can only add to that.
void updateFan() {
  fanOn = compressorOn || activeTest == TEST_FAN;
  digitalWrite(PIN_FAN, fanOn ? HIGH : LOW);
}

// ================================== PUMP =================================
// Too much rail current cuts the pump on the same loop. It is tried again once
// the rail has been clean for PUMP_RETRY_MS. The compressor is not affected.
void updatePump() {
  bool over = pumpLimit > 0 && railAdc > pumpLimit;

  if (over && (wantPump || pumpTripped)) {
    if (!pumpTripped) {
      pumpTripped = true;
      pumpTripCount++;
      pumpTripAdc = railAdc;
      DBG("[PUMP] overcurrent, adc %d > %d\n", railAdc, pumpLimit);
    }
    pumpTripAt = millis();
  } else if (pumpTripped && millis() - pumpTripAt >= PUMP_RETRY_MS) {
    pumpTripped = false;
  }

  pumpOn = wantPump && !pumpTripped;
  digitalWrite(PIN_PUMP, pumpOn ? HIGH : LOW);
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

// Switch just moved:          full brightness until the mode takes effect and beeps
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

  int duty;
  if (activeTest == TEST_LIGHTS || selectedMode != currentMode) {
    duty = LED_FULL;
    phase = 0.5f;                     // breathing carries on from full brightness
  } else if (problem && blinkTime < 2 * LED_BLINK_MS * LED_FAULT_BLINKS) {
    duty = (blinkTime / LED_BLINK_MS) % 2 == 0 ? LED_FULL : 0;
  } else if (currentMode != MODE_OFF && !running) {
    // Starts with the low half, so the end of full brightness is easy to see.
    duty = ((now - selectedAt - MODE_DELAY_MS) / LED_PULSE_MS) % 2 == 0 ? LED_LOW : LED_FULL;
    phase = 0.5f;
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

bool saveInt(const char *key, int value) {
  prefs.begin("chiller", false);
  bool ok = prefs.putInt(key, value) > 0;
  prefs.end();
  return ok;
}

// =============================== WEB SERVER ==============================
// All handlers run in networkTask(). They take a StateLock to read or change
// the state and release it before replying, because a reply can take seconds
// when the other end has gone away.
void registerRoutes() {
  server.on("/", HTTP_GET, []() { viaAccessPoint() ? sendWifiPage() : sendMainPage(); });
  server.on("/control", HTTP_GET, sendMainPage);
  server.on("/wifi", HTTP_GET, sendWifiPage);
  server.on("/save", HTTP_POST, handleSaveWifi);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/test", HTTP_POST, handleTest);
  server.on("/api/clearfault", HTTP_POST, handleClearFault);
  server.on("/api/capacitor", HTTP_POST, handleSetCapacitor);
  server.on("/api/pumplimit", HTTP_POST, handleSetPumpLimit);
  server.on("/api/peakreset", HTTP_POST, handlePeakReset);
  server.on("/api/buzzer", HTTP_POST, handleSetBuzzer);
  server.on("/api/breath", HTTP_POST, handleSetBreath);
  server.onNotFound([]() {
    if (viaAccessPoint()) sendWifiPage();   // captive portal probe
    else server.send(404, "text/plain", "Not found");
  });
  const char *headers[] = { "If-None-Match" };
  server.collectHeaders(headers, 1);
  server.enableDelay(false);           // networkTask() does the waiting
}

// True if this request came from a phone on the "chiller" access point.
bool viaAccessPoint() {
  return apMode && server.client().localIP() == WiFi.softAPIP();
}

// Sends a page straight from flash, or just "not changed" if the browser has it.
void sendPage(const char *page, size_t length) {
  char etag[12];
  snprintf(etag, sizeof(etag), "\"%08lx\"", (unsigned long)esp_rom_crc32_le(0, (const uint8_t *)page, length));
  server.sendHeader("ETag", etag);
  server.sendHeader("Cache-Control", "no-cache");   // keep a copy, but ask each time
  if (server.header("If-None-Match") == etag) {
    server.setContentLength(length);
    server.send(304, "text/html", "");
  } else {
    server.send_P(200, "text/html", page, length);
  }
}
void sendMainPage() { sendPage(PAGE_MAIN, sizeof(PAGE_MAIN) - 1); }
void sendWifiPage() { sendPage(PAGE_WIFI, sizeof(PAGE_WIFI) - 1); }

void sendOk() { server.send(200, "text/plain", "ok"); }
void sendError(const char *message) { server.send(400, "text/plain", message); }
void sendSaved(bool saved) {
  if (saved) sendOk();
  else server.send(500, "text/plain", "In use now, but could not be saved for the next restart");
}

// Reads a number from the request. False if it is missing or not a number.
bool numberArg(const char *name, float &value) {
  String text = server.arg(name);
  text.trim();
  char *end;
  value = strtof(text.c_str(), &end);
  return text.length() > 0 && *end == '\0' && isfinite(value);
}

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
  static char json[2048];             // about 1300 in use at most
  int rssi = wifiPhase == WIFI_UP ? WiFi.RSSI() : 0;
  buildStatus(json, sizeof(json), rssi);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void buildStatus(char *json, size_t size, int rssi) {
  StateLock lock;
  unsigned long now = millis();
  size_t n = snprintf(json, size,
    "{\"selected\":%d,\"mode\":%d,\"modeMs\":%lu,\"switchFault\":%s,"
    "\"timer\":%s,\"graceMs\":%lu,"
    "\"pump\":%s,\"compressor\":%s,\"fan\":%s,\"charge\":%s,\"buzzer\":%s,\"lights\":%s,"
    "\"wantPump\":%s,\"wantCompressor\":%s,"
    "\"phase\":%d,\"runMs\":%lu,\"stopping\":%s,\"stopMs\":%lu,\"draining\":%s,\"slowDrain\":%s,"
    "\"drainMs\":%lu,\"lastDrainMs\":%lu,\"drainFromV\":%.2f,"
    "\"capV\":%.2f,\"capAdc\":%d,\"capLowV\":%.2f,\"capHighV\":%.2f,"
    "\"fault\":%s,\"faultText\":\"%s\",\"faultClearing\":%s,\"faultAgoMs\":%lu,"
    "\"pumpTripped\":%s,\"pumpRetryMs\":%lu,\"pumpTrips\":%u,\"pumpTripV\":%.2f,"
    "\"pumpLimitV\":%.2f,\"railV\":%.2f,\"railAdc\":%d,\"railPeakV\":%.2f,"
    "\"buzzerHz\":%d,\"idleBreathMs\":%d,\"runBreathMs\":%d,\"uptimeMs\":%lu,\"reset\":\"%s\","
    "\"updating\":%s,\"rssi\":%d,\"wifiDrops\":%u,\"otaResult\":\"%s\","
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
    yn(pumpTripped), msLeft(pumpTripped, pumpTripAt, PUMP_RETRY_MS), pumpTripCount, toVolts(pumpTripAdc),
    toVolts(pumpLimit), toVolts(railAdc), railAdc, toVolts(railPeak),
    buzzerHz, idleBreathMs, runBreathMs, now, resetReason(),
    yn(updating), rssi, wifiDrops, otaResult,
    TESTS[activeTest].name, msLeft(activeTest != TEST_NONE, testStart, TESTS[activeTest].durationMs));

  for (int t = TEST_NONE + 1; t < TEST_COUNT && n < size; t++) {
    const char *why = testBlockedReason((Test)t);
    n += snprintf(json + n, size - n, "%s\"%s\":\"%s\"",
                  t > 1 ? "," : "", TESTS[t].name, why ? why : "");
  }
  if (n < size) snprintf(json + n, size - n, "}}");
}

// name=pump starts a test, name= (empty) stops whichever is running.
void handleTest() {
  String name = server.arg("name");
  int t = TEST_NONE;
  if (name.length() > 0) {
    t = TEST_NONE + 1;
    while (t < TEST_COUNT && name != TESTS[t].name) t++;
    if (t == TEST_COUNT) return sendError("Unknown test");
  }
  const char *why = startTest((Test)t);
  if (why) sendError(why);
  else sendOk();
}

// Returns why it could not start, or nullptr. TEST_NONE stops the running test.
const char *startTest(Test t) {
  StateLock lock;
  if (t != TEST_NONE) {
    const char *why = testBlockedReason(t);
    if (why) return why;
    testStart = millis();
    DBG("[TEST] %s started\n", TESTS[t].name);
  }
  activeTest = t;
  return nullptr;
}

void handleClearFault() {
  { StateLock lock; faultClearRequested = fault; }
  sendOk();
}

void handlePeakReset() {
  { StateLock lock; railPeak = 0; pumpTripCount = 0; }
  sendOk();
}

void handleSetCapacitor() {
  float lowV, highV;
  if (!numberArg("low", lowV) || !numberArg("high", highV)) return sendError("Enter both voltages");
  int low = toAdc(lowV);
  int high = toAdc(highV);
  if (highV > ADC_REF_V) return sendError("The highest voltage the sensor can read is 3.30 V");
  if (low < CAP_LOW_FLOOR) return sendError("Discharged level must be at least 0.05 V");
  if (!capLevelsValid(low, high)) return sendError("Charged level must be at least 0.17 V above discharged");
  bool idle;
  {
    // Raising the drained level during a run would cut the rest that follows it.
    StateLock lock;
    idle = compPhase == COMP_IDLE;
    if (idle) {
      capLow = low;
      capHigh = high;
    }
  }
  if (!idle) return sendError("Stop the compressor first");
  bool savedLow = saveInt("capdis", low);
  bool savedHigh = saveInt("capchg", high);
  sendSaved(savedLow && savedHigh);
}

// 0 turns the cutoff off for calibration. It is not saved, so a restart always
// brings the protection back.
void handleSetPumpLimit() {
  float volts;
  if (!numberArg("volts", volts)) return sendError("Enter a voltage");
  if (volts < 0 || volts > ADC_REF_V) return sendError("Enter a value from 0 to 3.30 V");
  int limit = toAdc(volts);
  { StateLock lock; pumpLimit = limit; }
  sendSaved(limit == 0 || saveInt("adcmax", limit));
}

void handleSetBuzzer() {
  float hz;
  if (!numberArg("hz", hz) || hz < BUZZER_HZ_MIN || hz > BUZZER_HZ_MAX) return sendError("Enter a pitch from 100 to 8000 Hz");
  {
    StateLock lock;
    buzzerHz = (int)hz;
    if (toneOn) tone(PIN_BUZZER, buzzerHz);
  }
  sendSaved(saveInt("buzzerhz", (int)hz));
}

void handleSetBreath() {
  float idleS, runningS;
  if (!numberArg("idle", idleS) || !numberArg("running", runningS) ||
      runningS * 1000 < BREATH_MS_MIN || idleS * 1000 > BREATH_MS_MAX) return sendError("Enter times from 0.5 to 30 seconds");
  int idle = (int)(idleS * 1000 + 0.5f);
  int running = (int)(runningS * 1000 + 0.5f);
  if (!breathsValid(idle, running)) return sendError("Running must be faster (fewer seconds) than idle");
  {
    StateLock lock;
    idleBreathMs = idle;
    runBreathMs = running;
  }
  bool savedIdle = saveInt("breathms", idle);
  bool savedRunning = saveInt("runbreathms", running);
  sendSaved(savedIdle && savedRunning);
}

// ================================== WIFI =================================
// Never gives up on the saved network. After AP_AFTER_TRIES failed attempts the
// "chiller" access point comes up as well. It goes again once the saved network
// is back and nobody is using it.
const char *HOSTNAME = "chiller";
const unsigned long WIFI_TIMEOUT_MS  = 12000;   // one attempt
const unsigned long WIFI_RETRY_MS    = 2000;    // between attempts
const unsigned int  AP_AFTER_TRIES   = 3;
const unsigned long AP_LINGER_MS     = 300000;  // longest it stays for a phone once WiFi is back
// An attempt makes the radio leave the access point's channel, which drops
// phones off it. So try less often then, and rarely while a phone is on it.
const unsigned long AP_RETRY_MS      = 30000;
const unsigned long AP_BUSY_RETRY_MS = 300000;

void networkTask(void *) {
  WiFi.persistent(false);               // the settings are ours, so do not write them to flash twice
  WiFi.setHostname(HOSTNAME);           // only takes effect before the radio starts
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                 // sleeping between beacons makes the page slow and drops packets
  WiFi.setAutoReconnect(false);         // serviceWifi() does the retrying
  registerRoutes();
  server.begin();                       // listens on the network and the access point alike
  startWifi();

  for (;;) {
    serviceWifi();
    if (wifiPhase == WIFI_UP) ArduinoOTA.handle();
    server.handleClient();
    delay(5);
  }
}

void setWifiPhase(WifiPhase phase) {
  wifiPhase = phase;
  wifiPhaseAt = millis();
}

void startWifi() {
  WiFi.disconnect(false, false, 1000);  // begin() is refused while an older attempt is going
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // right after begin()
  setWifiPhase(WIFI_CONNECTING);
  DBG("[WIFI] connecting\n");
}

void startAccessPoint() {
  apMode = true;
  WiFi.softAP(HOSTNAME);                // adds the access point, the station side stays on
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  dnsServer.start(53, "*", WiFi.softAPIP());
  DBG("[WIFI] access point up at %s\n", WiFi.softAPIP().toString().c_str());
}

void stopAccessPoint() {
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  apMode = false;
  DBG("[WIFI] access point off\n");
}

void onWifiConnected() {
  setWifiPhase(WIFI_UP);
  wifiFailedTries = 0;
  if (!otaReady) {
    otaReady = true;
    startOta();
  }
  DBG("[WIFI] connected, http://%s/\n", WiFi.localIP().toString().c_str());
}

void serviceWifi() {
  if (wifiReconnectRequested) {         // new network details were saved
    wifiReconnectRequested = false;
    wifiFailedTries = 0;
    startWifi();
    return;
  }
  if (WiFi.STA.hasIP()) {
    if (wifiPhase != WIFI_UP) onWifiConnected();
    if (apMode && (WiFi.softAPgetStationNum() == 0 || millis() - wifiPhaseAt >= AP_LINGER_MS)) stopAccessPoint();
    return;
  }
  if (wifiPhase == WIFI_UP) {
    DBG("[WIFI] connection lost\n");
    wifiDrops++;
    startWifi();
    return;
  }

  if (wifiPhase == WIFI_CONNECTING && millis() - wifiPhaseAt >= WIFI_TIMEOUT_MS) {
    WiFi.disconnect();                  // stop searching, so the access point can be used
    setWifiPhase(WIFI_WAITING);
    if (++wifiFailedTries >= AP_AFTER_TRIES && !apMode) startAccessPoint();
  }

  if (wifiPhase == WIFI_WAITING) {
    unsigned long wait = !apMode ? WIFI_RETRY_MS : WiFi.softAPgetStationNum() > 0 ? AP_BUSY_RETRY_MS : AP_RETRY_MS;
    if (millis() - wifiPhaseAt >= wait) startWifi();
  }
}

// Over-the-air updates. The upload ends in a restart, which would cut a running
// compressor dead, so everything is wound down as soon as one starts. If the
// upload fails, whatever the switch asks for starts again by the normal rules.
void setUpdating(bool on) {
  StateLock lock;
  updating = on;
}

bool compressorStopped() {
  StateLock lock;
  return !compressorOn;
}

// Keeps the reason for the web page. The PC only ever says "No response".
void onOtaError(ota_error_t error) {
  setUpdating(false);
  switch (error) {
    case OTA_BEGIN_ERROR:   otaResult = "No room for an update, check the partition scheme"; break;
    case OTA_CONNECT_ERROR: otaResult = "Could not reach the computer, check its firewall";  break;
    case OTA_RECEIVE_ERROR: otaResult = "The upload stopped part way";                       break;
    default:                // also follows a connect error, so do not hide that
      if (!otaResult[0]) otaResult = "The upload was incomplete or damaged";
      break;
  }
  DBG("[OTA] failed: %s\n", otaResult);
}

void startOta() {
  ArduinoOTA.setHostname(HOSTNAME);     // also starts mDNS: chiller.local
  ArduinoOTA.onStart([]() { otaResult = ""; setUpdating(true); });
  ArduinoOTA.onError(onOtaError);
  ArduinoOTA.onEnd([]() { while (!compressorStopped()) delay(50); });   // at most the stop delay
  ArduinoOTA.begin();
  MDNS.addService("http", "tcp", 80);
}

void handleSaveWifi() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  if (ssid.length() == 0 || ssid.length() > 32) return sendError("Enter a network name of up to 32 characters");
  if (pass.length() > 0 && (pass.length() < 8 || pass.length() > 63)) return sendError("The password must have 8 to 63 characters, or be empty for an open network");
  wifiSsid = ssid;
  wifiPass = pass;
  prefs.begin("chiller", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.end();
  server.send_P(200, "text/html", PAGE_WIFI_SAVED);
  wifiReconnectRequested = true;        // on the next pass, after this reply is sent
}
