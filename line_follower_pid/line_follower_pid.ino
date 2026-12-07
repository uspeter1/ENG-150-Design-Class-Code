/*
  PID line follower with track memory - Arduino Nano + L298N + 5 digital line sensors
  Serial Monitor: 9600 baud, line ending = "Newline".

  Pins (same as the debug sketch):
    ENA D9 (PWM)   IN1 D2   IN2 D3     -> Motor A (left)
    ENB D10 (PWM)  IN3 D4   IN4 D5     -> Motor B (right)
    Sensors: A0 (leftmost) ... A4 (rightmost), center = A2

  Bluetooth (HC-05), so USB and Bluetooth can both stay connected:
    HC-05 TXD -> D8 (software receive; NOT D0, which stays free for USB and uploads)
    HC-05 RXD <- D1 through the voltage divider (the car's replies go to USB and Bluetooth)
    Commands are taken from both USB and Bluetooth - just don't type on both at the same instant.

  Run switch: one switch/button between D7 and GND (no resistor).
    Every flip (either direction) toggles: if the car is stopped it starts a
    countdown ("delay", default 5 s - time to unplug the USB cable), then runs;
    a flip during the countdown cancels it; a flip while moving stops the car.
    The onboard LED (D13) blinks fast during the countdown and stays on while
    the car runs. The position at power-up does nothing by itself. "go" starts
    immediately and ignores the switch, including an armed "autotrim" or
    "straight" run (the switch still works too, for standalone use with no
    computer or phone at all); "stop" always stops.

  Brown-out resume: a switch countdown writes a "running" tag to EEPROM. If the power
    sags so far that the Nano resets mid-run (a BROWN-OUT, not a power-off), the car
    continues at once (max 3 times per run). "log" shows the last reset cause and how
    many brown-outs happened since "log clear".

  Run log (for runs with the USB cable unplugged):
    Every run longer than 1 s is summarized and written to EEPROM when it ends:
    duration, why it stopped, average / worst error, wobble rate, line-lost
    count, and a coarse error trace. After re-plugging, type "log" to read it.
    The Nano RESETS when the Serial Monitor opens; the log survives that, but
    RAM settings do not, so use "save" for anything you want to keep.
    The Nano must be powered by the battery too (not only by USB), or it will
    switch off when you unplug the cable.

  Running with no laptop (USB can't stay plugged in while the car moves):
    1. On the laptop: set kp/ki/kd/speed/trim/etc. and type "save".
    2. Choose what the car does at power-up with "bootmode":
         bootmode off     plain PID (default)
         bootmode learn   train on the first run (the map is saved automatically)
         bootmode mem     run from the saved map
    3. Unplug USB, power the car from its battery, flip the switch.

  The car starts STOPPED. Type "go" to run, "stop" to halt.
  Track memory is OFF at power-up, and the off-center slowdown is 0, so the
  car behaves as a plain PID follower until you turn those features on.

  ---- Basic commands (case-insensitive) ----
    go | stop                 start / stop
    delay <0-30>              seconds between closing the switch and moving
    log | log clear           show / erase the last run's summary
    bootmode off|learn|mem    what the car does at power-up (see above); "save" keeps it
    kp <f> | ki <f> | kd <f>  PID gains, e.g.  kp 0.05
    speed <0-255>             driving speed (also the "corner speed" for memory)
    autotrim [max sec]        balance the wheels automatically: type it, put the car
                              on a STRAIGHT, then type go (or start with the switch).
                              The car drives until it senses a curve (or max sec, default 6),
                              ignores the first and last 0.5 s, then updates and
                              SAVES the trim. Details are in "log". Run it twice.
    trim <-30..30>            motor balance in %. If the car drifts LEFT on a
                              straight, use a positive number; if it drifts
                              RIGHT, use a negative one. Set it before tuning PID.
    slow <0-1>                off-center slowdown: 0 = off, 0.3 = lose up to 30%
                              of speed when the line is at the edge of the sensors
    rev on|off                allow a wheel to run backwards in sharp turns
    invert                    flip line polarity
    tele on|off               stream telemetry (mask err corr L R [seg])
    sensors | status          one sensor reading / all settings
    save | load               store / recall settings in EEPROM
    drive <L> <R> [ms]        spin the wheels directly (motor test, max 2000 ms)
    straight [sec]            no-sensor straight test at speed + trim (then go)
    lost <ms> [grace ms]      stop after the line is lost this long
    split|patch|curve on|off, steer inner|both, diamond on|off|after <n>|<ms>
                              line-reading / steering options (on after a reset)

  ---- Track memory commands ----
    bars <n>                  number of bars (full-width marks) per lap (default 5)
    laps <n>                  number of training laps (default 3)
    fast <0-255>              straight-line speed used when running from memory
    look <n>                  how many bins ahead the car looks for corners
    learn [n]                 arm training (optionally set laps), then type "go"
    memrun                    run from the stored map (then "go")
    mem off                   turn memory off
    map                       print the map (0 = straight ... 9 = tight corner)
    savemap | loadmap         store / recall the map in EEPROM

  ---- How track memory works ----
  The track is a loop with bars across it. Bars are the checkpoints: each time
  the car sees one it knows exactly where it is, and the next bar is the next
  segment. Between checkpoints the track is cut into "bins" of fixed distance.
  There is no encoder, so distance is estimated by adding up (average wheel
  PWM x time). That is roughly proportional to distance and, unlike plain
  time, stays valid when the car later runs at a different speed.
  For each bin we store how far off-center the line was on average (a measure
  of how tight the corner is), averaged over the training laps.

  Training: place the car BEFORE the first bar, type "learn", then "go".
    The first bar it crosses is "bar 0" (start of lap 1). It then drives the
    requested laps at "speed", recording the map. When training ends it
    carries straight on, now driving from memory.
  From memory: slow ("speed") on tight corners, up to "fast" on straights,
    looking "look" bins ahead so it brakes BEFORE the corner. It speeds up
    gradually but slows down instantly.
  Always start the car from the same spot (before the same first bar).
  If it ever overshoots a segment without seeing the expected bar, it drops
  back to "speed" until it sees the next bar.

  ---- Control law (every 5 ms) ----
    error = weighted average position of sensors on the line  (-2000 .. +2000)
    corr  = Kp*error + Ki*integral(error) + Kd*d(error)/dt
    left  = speed + corr        right = speed - corr
  error > 0 means the line is to the RIGHT, so the car steers right.
  Line lost: pivot toward the last-seen side, stop after LOST_TIMEOUT_MS.
  Bar / wide mark (>= BAR_MIN_COUNT sensors on): go straight, PID untouched.
*/

#include <EEPROM.h>
#include <SoftwareSerial.h>

// Bluetooth commands arrive on D8 (receive only). The TX pin SoftwareSerial asks for is
// never used for sending - replies go out on the hardware TX (D1) - but it must be a spare pin.
const uint8_t BT_RX_PIN = 8, BT_TX_UNUSED = 12;
SoftwareSerial btIn(BT_RX_PIN, BT_TX_UNUSED);
// One line buffer per source, so a half-typed USB line and a Bluetooth line never mix.
struct LineIn { char buf[40]; uint8_t len; };

// ---------------- Pins ----------------
const uint8_t ENA = 9,  IN1 = 2, IN2 = 3;
const uint8_t ENB = 10, IN3 = 4, IN4 = 5;
const uint8_t SWITCH_PIN = 7;                    // run switch: D7 <-> GND, closed = run
const unsigned long SWITCH_DEBOUNCE_MS = 50;

// ---------------- Serial / Bluetooth ----------------
// The Bluetooth module plugs into the Nano's hardware serial pins:
//   module TXD -> Nano D0 (RX)      module RXD -> Nano D1 (TX), via a voltage divider
//   module VCC -> 5V    module GND -> GND    (RST not connected)
// USB and Bluetooth share this one port, so use the same speed for both.
// If Bluetooth text looks like garbage, the module is probably at 115200:
// change this to 115200, re-upload, and set your terminal to 115200.
// Unplug the module's TXD wire while uploading over USB.
const long SERIAL_BAUD = 9600;

const uint8_t NUM_SENSORS = 5;
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A0, A1, A2, A3, A4};
const int SENSOR_WEIGHT[NUM_SENSORS]   = {-2000, -1000, 0, 1000, 2000};

// ---------------- Tunable constants ----------------
const unsigned long LOOP_US         = 5000;   // control period (200 Hz)
const uint8_t       BAR_MIN_COUNT   = 4;      // this many sensors on = bar/crossing
const unsigned long BAR_DEBOUNCE_MS = 150;    // ignore a second bar within this time
const unsigned long LIFTED_MS       = 600;    // all sensors black this long = picked up -> stop
unsigned long allBlackSinceMs = 0;
unsigned long lostStopMs = 1500;              // stop if line lost this long ('lost <ms>')
unsigned long lostGraceMs = 150;              // shorter dropouts are not logged as 'line lost' ('lost <ms> <grace>')
const float         I_TERM_LIMIT    = 60.0;   // max PWM contributed by integral
const float         D_ALPHA         = 0.3;    // derivative low-pass (0..1, lower = smoother)
const int           ZN_DEADBAND     = 250;    // |error| beyond this counts as a side

// Track memory constants
const uint8_t MAX_SEG        = 12;     // max bars per lap
const uint8_t MAX_BINS       = 200;    // max bins in the whole map
const float   BIN_WIDTH      = 30.0;   // distance per bin (avg PWM x seconds)
const float   CURV_FULL      = 100.0;  // map value treated as a "full corner" (~|error| 800)
const float   ACCEL_PER_S    = 300.0;  // how fast memory speed may rise (PWM per second)
const uint16_t MAP_MAGIC     = 0x7A91;
const int      MAP_ADDR      = 64;     // EEPROM address of the map

// ---------------- Settings (saved in EEPROM) ----------------
struct Settings {
  uint16_t magic;
  float kp, ki, kd;
  uint8_t base;
  bool lineIsLow;
  bool allowRev;
  uint8_t fast;
  float slowK;
  uint8_t look;
  uint8_t trainLaps;
  uint8_t lapBars;
  int8_t trim;          // motor balance in %, + = car veers right, - = veers left
  uint8_t autoStart;    // unused (was auto-start); kept so saved settings keep their layout
  uint8_t bootMode;     // at power-up: 0 = plain PID, 1 = run from saved map, 2 = train
  uint8_t startDelay;   // seconds between closing the run switch and moving
};
const uint16_t SETTINGS_MAGIC = 0xA522;

// Placeholder starting values - these WILL need tuning.
Settings cfg = {SETTINGS_MAGIC, 0.04, 0.0, 0.001, 120, true, true, 180, 0.0, 3, 3, 5, 0, 0, 0, 5};

// ---------------- Motors ----------------
struct Motor { uint8_t en, a, b; };
const Motor leftM  = {ENA, IN1, IN2};
const Motor rightM = {ENB, IN3, IN4};

// gain: motor balance factor (see "trim" and trimGains()): the faster wheel is scaled down.
void driveMotor(const Motor &m, int pwm, float gain = 1.0f) {
  if (!cfg.allowRev && pwm < 0) pwm = 0;
  pwm = (int)(pwm * gain);
  pwm = constrain(pwm, -255, 255);
  if (pwm == 0) {                       // coast
    digitalWrite(m.a, LOW);
    digitalWrite(m.b, LOW);
    analogWrite(m.en, 0);
    return;
  }
  bool fwd = pwm > 0;                   // same direction convention as debug sketch
  digitalWrite(m.a, fwd ? HIGH : LOW);
  digitalWrite(m.b, fwd ? LOW : HIGH);
  analogWrite(m.en, abs(pwm));
}

// Trim as a pair of wheel gains. Only the FASTER wheel is slowed (both gains <= 1), so trim
// works the same at speed 255 as lower down: boosting the other wheel above 255 is impossible,
// which used to leave only half the trim in effect at full speed. The ratio between the wheels
// is the same as before (1 + t/200 : 1 - t/200), so autotrim's formula still fits.
void trimGains(float &gl, float &gr) {
  gl = 1.0f + cfg.trim / 200.0f;
  gr = 1.0f - cfg.trim / 200.0f;
  float m = (gl > gr) ? gl : gr;
  gl /= m; gr /= m;
}

void stopMotors() {
  driveMotor(leftM, 0);
  driveMotor(rightM, 0);
}

// ---------------- Sensors ----------------
// Returns bitmask, bit i set = sensor i sees the line.
uint8_t readSensorMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    bool level  = digitalRead(SENSOR_PINS[i]);
    bool onLine = cfg.lineIsLow ? !level : level;
    if (onLine) mask |= (1 << i);
  }
  return mask;
}

void printMask(uint8_t mask) {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) Serial.print((mask & (1 << i)) ? '#' : '.');
}

// ---------------- Track memory ----------------
enum MemMode : uint8_t { MEM_OFF, MEM_TRAIN, MEM_RUN };
MemMode memMode = MEM_OFF;

struct TrackMap {
  uint16_t magic;
  uint8_t nSeg;
  uint8_t totalBins;
  uint8_t segStart[MAX_SEG + 1];   // first bin of each segment; [nSeg] = totalBins
  uint8_t bins[MAX_BINS];          // 0..255 curvature per bin
};
TrackMap track;
bool mapValid = false;

// Progress through the lap
bool  barSeen = false;             // first bar of this run seen yet?
bool  inBar = false;               // currently on a bar (for edge detection)
uint8_t seg = 0;                   // current segment (0 = after bar 0)
uint8_t lapNum = 0;                // 1-based lap counter
float segDist = 0;                 // distance since last bar
uint8_t binIdx = 0;                // current bin within segment
float binSum = 0; uint16_t binN = 0;   // curvature accumulator for current bin
uint8_t allocBins = 0;             // bins written so far (lap 1 only)
float memSpeed = 0;                // ramped speed when running from memory
unsigned long lastBarMs = 0, lapStartMs = 0;

// Messages to print from loop() (never print inside the control step)
bool lapEvent = false; uint8_t pendingLap = 0; unsigned long pendingLapMs = 0;
bool trainDone = false, overflowMsg = false;

uint8_t segLen(uint8_t s) { return track.segStart[s + 1] - track.segStart[s]; }

void resetMemoryProgress() {
  barSeen = false; inBar = false;
  seg = 0; lapNum = 0; segDist = 0; binIdx = 0; binSum = 0; binN = 0;
  allocBins = 0; memSpeed = cfg.base; lastBarMs = 0;
  if (memMode == MEM_TRAIN) { memset(&track, 0, sizeof(track)); mapValid = false; }
}

// Store the finished bin of the current segment.
void commitBin() {
  uint8_t c = 0;
  if (binN > 0) c = (uint8_t)constrain((binSum / binN) * 255.0f / 2000.0f, 0.0f, 255.0f);

  if (lapNum == 1) {                       // lap 1 defines the layout
    if (allocBins < MAX_BINS) track.bins[allocBins++] = c;
    else { memMode = MEM_OFF; overflowMsg = true; }
  } else if (binN > 0) {                   // later laps: running average
    uint8_t len = segLen(seg);
    if (len > 0) {
      uint8_t b = (binIdx < len) ? binIdx : len - 1;
      uint8_t g = track.segStart[seg] + b;
      int v = track.bins[g];
      v += ((int)c - v) / (int)lapNum;
      track.bins[g] = (uint8_t)v;
    }
  }
  binSum = 0; binN = 0;
}

// Called every control step while the line is being followed.
void memAccumulate(float absErr, float speedPwm, float dt) {
  if (memMode == MEM_OFF || !barSeen) return;
  if (speedPwm > 0) segDist += speedPwm * dt;
  if (memMode == MEM_TRAIN) {
    binSum += absErr; binN++;
    float t = segDist / BIN_WIDTH;
    uint8_t target = (t > 250.0f) ? 250 : (uint8_t)t;
    while (binIdx < target && memMode == MEM_TRAIN) { commitBin(); binIdx++; }
  }
}

// Called once per bar crossing.
void onBarEvent() {
  if (memMode == MEM_OFF) return;
  unsigned long now = millis();

  if (!barSeen) {                          // first bar = bar 0 = start of lap 1
    barSeen = true;
    seg = 0; lapNum = 1; segDist = 0; binIdx = 0; binSum = 0; binN = 0;
    lapStartMs = now;
    if (memMode == MEM_TRAIN) { allocBins = 0; track.segStart[0] = 0; }
    return;
  }

  if (memMode == MEM_TRAIN) commitBin();   // flush the partial last bin
  seg++;
  segDist = 0; binIdx = 0; binSum = 0; binN = 0;

  if (seg >= cfg.lapBars) {                // lap complete
    seg = 0;
    pendingLap = lapNum; pendingLapMs = now - lapStartMs; lapEvent = true;
    lapStartMs = now;

    if (memMode == MEM_TRAIN) {
      if (lapNum == 1) {
        track.segStart[cfg.lapBars] = allocBins;
        track.nSeg = cfg.lapBars;
        track.totalBins = allocBins;
      }
      if (lapNum >= cfg.trainLaps) {       // training finished -> run from memory
        mapValid = (allocBins > 0);
        memMode = mapValid ? MEM_RUN : MEM_OFF;
        trainDone = true;
        memSpeed = cfg.base;
      }
    }
    lapNum++;
  }
  if (memMode == MEM_TRAIN && lapNum == 1) track.segStart[seg] = allocBins;
}

// Speed the map says we should be doing right now (before ramping).
float memTargetSpeed() {
  if (!barSeen || !mapValid || track.totalBins == 0) return cfg.base;
  uint8_t len = segLen(seg);
  float t = segDist / BIN_WIDTH;
  int b = (t > 250.0f) ? 250 : (int)t;
  if (b >= (int)len + 3) return cfg.base;  // missed a bar? out of sync -> stay safe
  if (len > 0 && b >= (int)len) b = len - 1;
  int g = track.segStart[seg] + b;

  uint8_t worst = 0;
  for (int i = 0; i <= (int)cfg.look; i++) {
    uint8_t v = track.bins[(g + i) % track.totalBins];
    if (v > worst) worst = v;
  }
  float f = constrain(worst / CURV_FULL, 0.0f, 1.0f);
  return cfg.base + ((float)cfg.fast - cfg.base) * (1.0f - f);
}

// Speed to use as the "straight ahead" speed this step.
float currentBaseSpeed(float dt) {
  if (memMode != MEM_RUN) return cfg.base;
  float tgt = memTargetSpeed();
  if (tgt <= memSpeed) memSpeed = tgt;                          // slow down instantly
  else memSpeed = (memSpeed + ACCEL_PER_S * dt < tgt) ? memSpeed + ACCEL_PER_S * dt : tgt;
  return memSpeed;
}

void saveMap() { track.magic = MAP_MAGIC; EEPROM.put(MAP_ADDR, track); }

bool loadMap() {
  TrackMap t;
  EEPROM.get(MAP_ADDR, t);
  if (t.magic != MAP_MAGIC || t.nSeg == 0 || t.nSeg > MAX_SEG || t.totalBins == 0) return false;
  track = t;
  cfg.lapBars = t.nSeg;
  mapValid = true;
  return true;
}

void printMap() {
  if (!mapValid) { Serial.println(F("No map. Use: learn, then go.")); return; }
  Serial.print(F("Map: ")); Serial.print(track.nSeg); Serial.print(F(" segments, "));
  Serial.print(track.totalBins); Serial.println(F(" bins (0 straight .. 9 tight)"));
  for (uint8_t s = 0; s < track.nSeg; s++) {
    Serial.print(F(" seg ")); Serial.print(s); Serial.print(F(": "));
    for (uint8_t b = track.segStart[s]; b < track.segStart[s + 1]; b++) {
      uint8_t d = track.bins[b] / 26;
      Serial.print((char)('0' + (d > 9 ? 9 : d)));
    }
    Serial.println();
  }
}

// ---------------- Controller state ----------------
bool running = false;
bool telemetry = false;
bool mapDirty = false;             // a new map was trained and is not saved yet
bool countingDown = false;         // run switch closed, waiting out the start delay
unsigned long countdownMs = 0;
uint8_t stopWhy = 0;               // 1 stop cmd, 2 switch, 3 line lost, 4 autotrim, 5 map overflow
bool switchRun = false;            // current run was started by the switch

float integral = 0, prevError = 0, dFilt = 0, lastError = 0;
bool  havePrev = false;
bool  lost = false;
unsigned long lostSinceMs = 0;

// Telemetry snapshot
uint8_t dbgMask = 0;
int dbgErr = 0, dbgCorr = 0, dbgL = 0, dbgR = 0;

// Oscillation measurement for Ziegler-Nichols
int8_t zSide = 0;                 // last side of center: -1 / +1
unsigned long zLastCrossMs = 0;
float zPeriodMs = 0;              // smoothed full period, 0 = no measurement yet

// ---------------- Curve memory ----------------
// All curves on this track are U shapes, so a car that is turning one way keeps turning
// that way. curveDir remembers it (-1 left, +1 right, 0 = straight) from a smoothed error.
// If the line is lost, the car turns that way, and after it sees the line again it may NOT
// steer the other way until the line is back near the center (or RECOVER_MAX_MS passes).
// 'curve on|off' (default on, RAM only).
bool curveMem = true;
int8_t curveDir = 0;                 // direction of the curve being followed
float errEma = 0;                    // smoothed error
int8_t recDir = 0;                   // recovery in progress: forced turn direction
unsigned long recSinceMs = 0;
const float         CURVE_ON_ERR   = 600;   // smoothed |error| above this = in a curve
const float         CURVE_OFF_ERR  = 250;   // below this = straight again
const float         CURVE_EMA_S    = 0.15f; // smoothing time constant, seconds
const float         RECOVER_EXIT   = 400;   // |error| below this ends recovery
const unsigned long RECOVER_MAX_MS = 1200;

// ---------------- Diamond (go straight through) ----------------
// On a straight, if the line suddenly splits (two separate groups of sensors) or widens (3 on),
// the track is entering the diamond: the car drives straight, with no steering, until it sees
// one normal narrow line again (and for at least DIAMOND_MIN_MS). Losing the line inside the
// diamond is ignored too. Gives up after DIAMOND_MAX_MS. Not used inside a curve.
// 'diamond on|off' (default on, RAM only).
bool diamondOn = false;   // old mode: drive straight through ('diamond on')
// Diamond, left mode ('diamond left', the default): two separate lines that appear while the car
// is CENTERED are followed on the LEFT line at once. If they last diamondConfirmMs it is the
// diamond, and for DIA_ZONE_MS the car then steers on the LEFT line whenever it sees two (in and
// out), even off-center. A crossing line splits the sensors only for a moment, and one met in a curve (line
// already off-center) never counts.
bool diamondLeft = true;
uint8_t diamondConfirmMs = 30;                  // 'diamond confirm <ms>'
const unsigned long DIA_ZONE_MS = 2000;
unsigned long diaSplitSinceMs = 0, diaZoneStartMs = 0, diaHintMs = 0;
bool diaSplitCentered = false;
uint8_t diaHintMask = 0;
bool diamondActive = false;
unsigned long diamondStartMs = 0, diamondCleanMs = 0, diamondZeroMs = 0;
const unsigned long DIAMOND_MIN_MS   = 300;
const unsigned long DIAMOND_CLEAN_MS = 100;   // a clean single line must last this long to end it
const unsigned long DIAMOND_MAX_MS   = 1500;
uint8_t diamondAfter = 0;                        // diamond only after this cross bar of the lap (0 = anywhere)
uint16_t barsRun = 0;                            // cross bars crossed since the run started
uint8_t diamondsRun = 0, diamondFirstMask = 0;   // for the run log
uint16_t diamondDoneAt = 0;                      // barsRun value when a diamond last finished (once per bar)
unsigned long diamondStraightMs = 400;           // car must have been driving straight this long first ('diamond <ms>')
unsigned long straightSinceMs = 0;
float strEma = 0;                                // smoothed error, for 'driving straight' detection

void resetController() {
  integral = 0; prevError = 0; dFilt = 0; lastError = 0;
  curveDir = 0; errEma = 0; recDir = 0; diamondActive = false; diamondCleanMs = 0; straightSinceMs = 0; strEma = 0; barsRun = 0; diamondDoneAt = 0; diamondZeroMs = 0; diaSplitSinceMs = 0; diaZoneStartMs = 0; diaHintMs = 0; diamondsRun = 0; diamondFirstMask = 0; recSinceMs = 0;
  havePrev = false; lost = false;
  zSide = 0; zLastCrossMs = 0; zPeriodMs = 0;
  resetMemoryProgress();
}

void measureOscillation(float error) {
  int8_t side = 0;
  if (error > ZN_DEADBAND) side = 1;
  else if (error < -ZN_DEADBAND) side = -1;
  if (side == 0) return;
  unsigned long now = millis();
  if (zSide != 0 && side != zSide) {
    unsigned long half = now - zLastCrossMs;
    if (zLastCrossMs != 0 && half > 20 && half < 3000) {
      float full = 2.0 * half;
      zPeriodMs = (zPeriodMs == 0) ? full : (0.8 * zPeriodMs + 0.2 * full);
    }
    zLastCrossMs = now;
  } else if (zSide == 0) {
    zLastCrossMs = now;
  }
  zSide = side;
}

// ---- Auto-trim ("autotrim"): the car follows a straight line, we average the
// steering the PID needed to stay on it, and fold that into the motor trim.
// It stops by itself when it senses a curve, and the first and last 0.5 s are
// left out of the average (start-up wobble and the curve's approach). ----
const unsigned long AT_SKIP_MS       = 500;   // ignore the first 0.5 s
const uint8_t       AT_BUCKET_STEPS  = 10;    // 10 control steps = 50 ms per bucket
const uint8_t       AT_TAIL_BUCKETS  = 10;    // last 10 buckets = 0.5 s are never used
const uint16_t      AT_MIN_BUCKETS   = 20;    // need at least 1 s of clean straight
const float         AT_CURVE_ERR     = 1400;  // average |error| this big, twice in a row = a curve
const unsigned long AT_DEFAULT_MAX_MS = 6000;

bool autoTrimArmed = false;                   // 'autotrim' typed: the next run is a trim run
bool autoTrimActive = false;
unsigned long atStartMs = 0, atMaxMs = AT_DEFAULT_MAX_MS;
float atSum = 0, atAvg = 0;
uint16_t atN = 0;                             // buckets in the average
int8_t atOldTrim = 0;
uint8_t atResult = 0;                         // 0 none, 1 too little data, 2 done, 3 aborted
uint8_t atFinishReq = 0;                      // 1 curve seen, 2 time limit
uint8_t atEndReason = 0;
MemMode atSavedMem = MEM_OFF;
float atSavedSlow = 0;
float atBucketCorr = 0, atBucketErr = 0, atTail[AT_TAIL_BUCKETS];
uint8_t atBucketN = 0, atTailFill = 0, atTailHead = 0, atCurveRun = 0;

void beginAutoTrim() {                        // called as a trim run starts
  autoTrimArmed = false;
  atSavedMem = memMode; atSavedSlow = cfg.slowK;
  memMode = MEM_OFF; cfg.slowK = 0;           // plain, constant-speed PID for the test
  atSum = 0; atN = 0; atResult = 0; atFinishReq = 0; atEndReason = 0;
  atBucketCorr = 0; atBucketErr = 0; atBucketN = 0;
  atTailFill = 0; atTailHead = 0; atCurveRun = 0;
  atStartMs = millis();
  autoTrimActive = true;
}

void restoreAfterAutoTrim() {
  autoTrimActive = false;
  memMode = atSavedMem;
  cfg.slowK = atSavedSlow;
}

void finishAutoTrim() {
  stopWhy = 4;
  running = false;
  stopMotors();
  restoreAfterAutoTrim();
  atEndReason = atFinishReq;
  if (atN < AT_MIN_BUCKETS) { atResult = 1; return; }
  atAvg = atSum / atN;
  atOldTrim = cfg.trim;
  // trim shifts the wheels by about speed*trim/100 PWM; PID steering is 2*corr
  int nt = cfg.trim + (int)lround(200.0f * atAvg / cfg.base);
  cfg.trim = (int8_t)constrain(nt, -30, 30);
  atResult = 2;
}

// One call per normal-PID control step during a trim run.
void autoTrimSample(float corr, float error) {
  if (millis() - atStartMs < AT_SKIP_MS) return;
  atBucketCorr += corr; atBucketErr += fabs(error);
  if (++atBucketN < AT_BUCKET_STEPS) return;
  float c = atBucketCorr / atBucketN, e = atBucketErr / atBucketN;
  atBucketCorr = 0; atBucketErr = 0; atBucketN = 0;

  if (e >= AT_CURVE_ERR) { if (++atCurveRun >= 2) { atFinishReq = 1; return; } }
  else atCurveRun = 0;

  // Newest bucket goes into the 0.5 s tail; the one it pushes out joins the average.
  if (atTailFill == AT_TAIL_BUCKETS) { atSum += atTail[atTailHead]; atN++; }
  else atTailFill++;
  atTail[atTailHead] = c;
  atTailHead = (atTailHead + 1) % AT_TAIL_BUCKETS;
}

// ---------------- Split line (top of a curve) ----------------
// On a curve the line can pass under the sensor bar twice, so sensors at opposite ends
// fire together (like 10001). Averaging them would say "centered". Instead the car keeps
// following the group of sensors that is nearest to where the line was a moment ago,
// and ignores the other group. 'split off' turns this off (it is back on after a reset).
bool splitFollow = true;
bool innerOnly = true;               // steering: slow the inside wheel only (true) or speed one / slow the other (false)

bool maskSplit(uint8_t mask) {
  uint8_t groups = 0; bool prev = false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    bool on = mask & (1 << i);
    if (on && !prev) groups++;
    prev = on;
  }
  return groups > 1;
}

// The leftmost group of neighbouring lit sensors.
uint8_t leftGroup(uint8_t mask) {
  uint8_t g = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { if (mask & (1 << i)) g |= (1 << i); else if (g) break; }
  return g;
}

// Returns only the group of neighbouring sensors whose average position is closest to ref.
uint8_t pickGroup(uint8_t mask, float ref) {
  uint8_t best = 0; float bestD = 1e9;
  uint8_t i = 0;
  while (i < NUM_SENSORS) {
    if (!(mask & (1 << i))) { i++; continue; }
    uint8_t g = 0; long sum = 0; uint8_t n = 0;
    while (i < NUM_SENSORS && (mask & (1 << i))) { g |= (1 << i); sum += SENSOR_WEIGHT[i]; n++; i++; }
    float d = fabs((float)sum / n - ref);
    if (d < bestD) { bestD = d; best = g; }
  }
  return best;
}

// ---------------- Wide patch -> narrow window ----------------
// The line covers 1 to 2 sensors. When 3 sensors in a row are on (but not a 4+ bar) there is
// extra black next to the line (a side line or branch). The car then uses only the 2 neighbouring
// sensors that are nearest to where the line was a moment ago, so the extra black is ignored
// and steering stays continuous. 'patch on|off' (default on, RAM only).
bool patchWindow = true;

// Narrows a contiguous mask of 3 to the 2 adjacent sensors nearest ref.
uint8_t narrowMask(uint8_t m, float ref) {
  uint8_t best = m; float bestD = 1e9;
  for (uint8_t i = 0; i + 1 < NUM_SENSORS; i++) {
    uint8_t pair = (3 << i);
    if ((m & pair) != pair) continue;
    float mean = (SENSOR_WEIGHT[i] + SENSOR_WEIGHT[i + 1]) / 2.0f;
    float d = fabs(mean - ref);
    if (d < bestD) { bestD = d; best = pair; }
  }
  return best;
}

// Manual drive ('drive L R [ms]'): runs the wheels for a short time, then stops by itself.
bool jogActive = false;
bool straightArmed = false;          // 'straight' typed: the next switch start is a no-sensor straight test
unsigned long straightMs = 2000;
unsigned long jogEndMs = 0;

void controlStep(float dt) {
  uint8_t mask = readSensorMask();
  dbgMask = mask;

  if (!running) { if (!jogActive) stopMotors(); return; }
  if (autoTrimActive && (atFinishReq || millis() - atStartMs > atMaxMs)) {
    if (!atFinishReq) atFinishReq = 2;
    finishAutoTrim();
    return;
  }

  uint8_t useMask = mask;
  if (splitFollow && maskSplit(mask)) { useMask = pickGroup(mask, lastError); }
  uint8_t count = 0;
  long total = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (useMask & (1 << i)) { count++; total += SENSOR_WEIGHT[i]; }
  }

  // Bar detection (rising edge, debounced)
  bool nowBar = (count >= BAR_MIN_COUNT) && (useMask & (1 << (NUM_SENSORS / 2)));   // a cross bar always covers the middle sensor
  if (nowBar && !inBar && millis() - lastBarMs > BAR_DEBOUNCE_MS) {
    lastBarMs = millis();
    if (!diamondActive) barsRun++;
    onBarEvent();
  }
  inBar = nowBar;
  if (!nowBar) allBlackSinceMs = 0;

  if (patchWindow && !nowBar && count == 3) {
    useMask = narrowMask(useMask, lastError);
    count = 0; total = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (useMask & (1 << i)) { count++; total += SENSOR_WEIGHT[i]; }
    }
  }

  int L, R;
  float corr = 0, error = 0;

  bool inDiamond = false;
  if (diamondLeft) {
    unsigned long nowMs = millis();
    bool split = maskSplit(mask);
    bool inZone = diaZoneStartMs != 0 && nowMs - diaZoneStartMs < DIA_ZONE_MS;
    if (split) { if (diaSplitSinceMs == 0) { diaSplitSinceMs = nowMs; diaSplitCentered = fabs(lastError) <= 500; } }
    else diaSplitSinceMs = 0;
    // Hint: a centered split, or the line suddenly 3 sensors wide while centered (the V opening).
    uint8_t rc = 0; for (uint8_t i = 0; i < NUM_SENSORS; i++) if (mask & (1 << i)) rc++;
    bool widen = !split && rc >= 3 && rc < BAR_MIN_COUNT && fabs(lastError) <= 500;
    if ((split && diaSplitCentered) || widen) { diaHintMs = nowMs; diaHintMask = mask; }
    // The diamond: a centered split that lasts, OR a hint followed by losing the line within 0.3 s.
    bool lostAfterHint = rc == 0 && diaHintMs != 0 && nowMs - diaHintMs <= 300;
    if (!inZone && ((split && diaSplitCentered && nowMs - diaSplitSinceMs >= diamondConfirmMs) || lostAfterHint)) {
      diaZoneStartMs = nowMs; inZone = true; diaHintMs = 0;
      if (diamondsRun < 255) diamondsRun++;
      if (diamondsRun == 1) diamondFirstMask = split ? mask : diaHintMask;
    }
    if (inZone) { recDir = 0; curveDir = 0; }   // diamond memory: curve memory must not steer here
    if (split && (inZone || diaSplitCentered)) {
      // In the diamond, or two lines that appeared while centered: steer on the LEFT line at once.
      // (Driving straight while waiting to confirm carried the car past the branch at full speed.
      // A crossing line on a straight is crossed in a moment, so following its left part is harmless.)
      useMask = leftGroup(mask);
      count = 0; total = 0;
      for (uint8_t i = 0; i < NUM_SENSORS; i++) if (useMask & (1 << i)) { count++; total += SENSOR_WEIGHT[i]; }
      nowBar = false;
    }                                         // two lines in a curve: normal steering on the nearest line
  }
  if (diamondOn) {
    uint8_t rawCount = 0; long rawSum = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) if (mask & (1 << i)) { rawCount++; rawSum += SENSOR_WEIGHT[i]; }
    bool odd = maskSplit(mask) || (rawCount >= 3 && rawCount < BAR_MIN_COUNT);
    unsigned long nowMs = millis();
    if (!diamondActive) {
      bool armed;
      if (diamondAfter > 0) {                // only right after the n-th cross bar of the lap
        armed = false;
        if (barsRun >= diamondAfter) {
          uint16_t pos = cfg.lapBars ? ((barsRun - 1) % cfg.lapBars) + 1 : barsRun;
          armed = (pos == diamondAfter) && diamondDoneAt != barsRun;
        }
      } else {
        armed = true;                        // anywhere: the signature below decides
      }
      // After the bar the NEXT split, sharp corner (the line jumps 1.5 sensors or more in one step)
      // or dropout of 60 ms is taken to be the diamond.
      if (rawCount == 0) { if (diamondZeroMs == 0) diamondZeroMs = nowMs; } else diamondZeroMs = 0;
      bool jump = rawCount > 0 && fabs((float)rawSum / rawCount - lastError) >= 1500;
      bool gone = diamondZeroMs != 0 && nowMs - diamondZeroMs >= 60;
      // Diamond signature: the car was roughly centered, then a GAP opens inside the lit sensors
      // with sensors still on both sides of it (the two lines pulling apart). The gap does not have
      // to be the exact middle sensor, because the car is never perfectly centered. A cross bar has
      // no gap, and the far-ends-only reading at the top of a curve happens with the line well off
      // to one side (|error| above 1000), so it is not taken for the diamond.
      bool sig = maskSplit(mask) && fabs(lastError) <= 1000;
      // Early signature: on a long steady straight, the line widening into 3 sensors in a row (the
      // first moment the V opens). diamondStraightMs = 0 turns this off.
      bool early = diamondStraightMs > 0 && rawCount >= 3 && rawCount < BAR_MIN_COUNT && !maskSplit(mask)
                   && curveDir == 0 && straightSinceMs != 0 && nowMs - straightSinceMs >= diamondStraightMs;
      bool trig = sig || early || (diamondAfter > 0 && (odd || jump || gone));
      if (trig && armed) { if (diamondsRun < 255) diamondsRun++; if (diamondsRun == 1) diamondFirstMask = mask; diamondActive = true; diamondStartMs = nowMs; diamondCleanMs = 0; diamondZeroMs = 0; }
    } else {
      // the way out is one narrow line back near the CENTER (a lone side line does not count)
      bool clean = !odd && rawCount >= 1 && rawCount <= 2 && labs(rawSum / rawCount) <= 500;
      if (clean) { if (diamondCleanMs == 0) diamondCleanMs = nowMs; } else diamondCleanMs = 0;
      bool ended = (nowMs - diamondStartMs >= DIAMOND_MIN_MS && diamondCleanMs != 0 && nowMs - diamondCleanMs >= DIAMOND_CLEAN_MS)
                   || (nowMs - diamondStartMs > DIAMOND_MAX_MS);
      if (ended) { diamondActive = false; diamondDoneAt = barsRun; straightSinceMs = 0; }
    }
    inDiamond = diamondActive;
  }

  if (inDiamond) {
    // ---- Diamond: straight ahead, no steering, line loss ignored ----
    lost = false;
    havePrev = false;
    float s = currentBaseSpeed(dt);
    L = R = (int)s;
    memAccumulate(0, s, dt);
  } else if (count == 0) {
    // ---- Line lost: pivot toward where it was last seen ----
    if (!lost) {
      straightSinceMs = 0;
      lost = true; lostSinceMs = millis();
      if (curveMem) recDir = curveDir ? curveDir : ((lastError >= 0) ? 1 : -1);
    }
    if (millis() - lostSinceMs > lostStopMs) {
      stopWhy = 3;
      running = false;
      stopMotors();
      Serial.println(F("Line lost - STOPPED"));
      return;
    }
    // Spin (full power) toward the side the line was LAST SEEN on. Curve memory used to be able to
    // override this and spin the car the wrong way, which made re-finding the line slow.
    int s = (lastError >= 0) ? 1 : -1;
    L =  s * cfg.base;
    R = -s * cfg.base;
    error = lastError;
    havePrev = false;
    integral = 0;
  } else if (nowBar) {
    // ---- Bar / crossing: go straight, leave PID memory alone ----
    // A real bar passes in well under 0.1 s; all black for LIFTED_MS means the car was picked up.
    if (allBlackSinceMs == 0) allBlackSinceMs = millis();
    else if (millis() - allBlackSinceMs > LIFTED_MS) {
      stopWhy = 6;
      running = false;
      stopMotors();
      Serial.println(F("Picked up - STOPPED"));
      return;
    }
    lost = false;
    havePrev = false;          // avoid a derivative kick when we leave the bar
    float s = currentBaseSpeed(dt);
    L = R = (int)s;
    memAccumulate(0, s, dt);
  } else {
    // ---- Normal PID ----
    lost = false;
    error = (float)total / count;
    {
      float a = dt / 0.15f; if (a > 1) a = 1;
      strEma += a * (error - strEma);
      if (fabs(strEma) < 250) { if (straightSinceMs == 0) straightSinceMs = millis(); }
      else straightSinceMs = 0;
    }

    if (curveMem) {
      // Overshoot guard: in a curve, the line suddenly showing up on the OPPOSITE side (a jump of
      // 2 sensors or more in one step) is a different line (the car ran past the curve), not
      // the curve. Treat it like a loss: keep turning the curve's way until the line is centered.
      if (curveDir != 0 && !recDir && lastError * curveDir >= 1000 && error * curveDir < 0
          && fabs(error - lastError) >= 2000) {
        recDir = curveDir; recSinceMs = 0;
      }
      float a = dt / CURVE_EMA_S; if (a > 1) a = 1;
      errEma += a * (error - errEma);
      if (fabs(errEma) > CURVE_ON_ERR) curveDir = (errEma > 0) ? 1 : -1;
      else if (fabs(errEma) < CURVE_OFF_ERR) curveDir = 0;
      if (recDir) {
        if (recSinceMs == 0) recSinceMs = millis();
        bool centered = fabs(error) < RECOVER_EXIT;
        if (centered || millis() - recSinceMs > RECOVER_MAX_MS) { recDir = 0; recSinceMs = 0; }
      }
    }

    integral += error * dt;
    float iTerm = cfg.ki * integral;
    if (iTerm >  I_TERM_LIMIT) { iTerm =  I_TERM_LIMIT; integral = iTerm / cfg.ki; }
    if (iTerm < -I_TERM_LIMIT) { iTerm = -I_TERM_LIMIT; integral = iTerm / cfg.ki; }

    float dRaw = havePrev ? (error - prevError) / dt : 0;
    dFilt += D_ALPHA * (dRaw - dFilt);

    corr = cfg.kp * error + iTerm + cfg.kd * dFilt;
    corr = constrain(corr, -255.0f, 255.0f);
    if (curveMem && recDir && corr * recDir < 0) corr = -corr;   // never steer against the curve while recovering

    prevError = error;
    havePrev = true;
    lastError = error;
    measureOscillation(error);
    if (autoTrimActive) autoTrimSample(corr, error);

    // Speed: from memory (or base), reduced when the line is off-center
    float s = currentBaseSpeed(dt);
    float f = 1.0f - cfg.slowK * fabs(error) / 2000.0f;
    f = constrain(f, 0.3f, 1.0f);
    s *= f;

    if (innerOnly) {
      // Slow the inside wheel by the full difference; the outside wheel stays at speed.
      if (corr >= 0) { L = (int)s;              R = (int)(s - 2 * corr); }
      else           { L = (int)(s + 2 * corr); R = (int)s; }
      // The inside wheel cannot go below 0 (reverse is off): give the rest of the turn to the
      // outside wheel, so a hard curve still gets the full steering instead of being capped.
      if (!cfg.allowRev) {
        if (R < 0) { L = constrain(L - R, 0, 255); R = 0; }
        if (L < 0) { R = constrain(R - L, 0, 255); L = 0; }
      }
    } else {
      L = (int)(s + corr);
      R = (int)(s - corr);
    }
    memAccumulate(fabs(error), s, dt);
  }

  float gl, gr; trimGains(gl, gr);
  driveMotor(leftM,  L, gl);
  driveMotor(rightM, R, gr);

  dbgErr = (int)error; dbgCorr = (int)corr;
  dbgL = constrain(L, cfg.allowRev ? -255 : 0, 255);
  dbgR = constrain(R, cfg.allowRev ? -255 : 0, 255);
}

// ---------------- Run log ----------------
// The USB cable has to come off while the car moves, so each run is summarized
// while it happens and written to EEPROM when it ends. "log" prints it later.
const int      LOG_ADDR  = 512;            // well clear of the settings (0) and the map (64..)
const uint8_t  TRACE_N   = 120;
const uint16_t LOG_MAGIC = 0x4C48;

struct RunLog {
  uint16_t magic;
  uint32_t durMs;
  uint8_t  why;                            // see stopWhy
  uint16_t avgAbsErr, maxAbsErr;           // 0..2000 (2000 = line at the outer sensor)
  uint16_t crossings;                      // times the car swung across the line
  uint16_t periodMs;                       // measured wobble period, 0 = none
  uint8_t  lostEvents, bars;
  uint8_t  diamonds, diaMask;              // diamond straight-throughs, and the sensors that started the first one
  int16_t  avgCorr;                        // mean steering; + = it kept steering right
  float    kp, ki, kd, slowK;              // settings used for this run
  uint8_t  base;
  uint8_t  memStart, fast, look;           // track-memory mode (0 off, 1 train, 2 run) and settings the run STARTED with
  int8_t   trim;                           // trim the run STARTED with
  uint8_t  trimOk;                         // 0 normal run, 1 trim run done, 2 too short, 3 aborted
  int8_t   trimFrom, trimTo;
  int16_t  trimAvg10;                      // average steering x10 over the clean straight
  uint16_t trimWindowMs;
  uint8_t  trimEnd;                        // 1 curve, 2 time limit
  uint16_t traceStepMs;
  uint8_t  traceN;
  int8_t   trace[TRACE_N];                 // worst error in each step, divided by 16
};
static_assert(MAP_ADDR + sizeof(TrackMap) <= LOG_ADDR, "map overlaps the run log");
static_assert(LOG_ADDR + sizeof(RunLog) <= 1024, "run log does not fit in EEPROM");

// ---------------- Resume after a brown-out ----------------
// A switch countdown writes a "running" tag to EEPROM (written then, never while driving).
// Every normal end of the run, or a cancelled countdown, clears it. If the Nano resets with
// the tag still set AND the chip says the reset was a BROWN-OUT (power sagged, not switched
// off), the run continues at once. Power-on, the reset button, or opening the USB port
// never resume. At most RESUME_MAX resumes per run, so a sagging battery can't loop forever.
const int     RESUME_ADDR = 1000;      // [0] tag, [1] brown-out count, [2] last reset cause (MCUSR)
const uint8_t RESUME_TAG  = 0xA0;      // tag = RESUME_TAG + resumes so far; 0 = not running
const uint8_t RESUME_MAX  = 3;
static_assert(LOG_ADDR + sizeof(RunLog) <= RESUME_ADDR, "run log overlaps the resume tag");
uint8_t resetCause = 0;                // MCUSR at power-up
void printResetInfo();
void setRunTag(bool on) { EEPROM.update(RESUME_ADDR, on ? RESUME_TAG : 0); }

RunLog lg;
unsigned long lgStartMs = 0, lgNextMs = 0, lgStepMs = 100;
uint32_t lgSumAbs = 0, lgSteps = 0;
int32_t  lgSumCorr = 0;
int      lgPeak = 0;
int8_t   lgSide = 0;
bool     lgPrevLost = false, lgPrevBar = false;

void startRunLog() {
  memset(&lg, 0, sizeof(lg));
  lgStartMs = millis(); lgStepMs = 100; lgNextMs = lgStartMs + lgStepMs;
  lgSumAbs = 0; lgSteps = 0; lgSumCorr = 0; lgPeak = 0; lgSide = 0;
  lgPrevLost = false; lgPrevBar = false;
  stopWhy = 0;
  lg.kp = cfg.kp; lg.ki = cfg.ki; lg.kd = cfg.kd; lg.slowK = cfg.slowK;   // settings the run STARTS with
  lg.base = cfg.base; lg.trim = cfg.trim;
  lg.memStart = (uint8_t)memMode; lg.fast = cfg.fast; lg.look = cfg.look;
  lg.diamonds = 0; lg.diaMask = 0;
}

void pushTrace() {
  if (lg.traceN == TRACE_N) {              // full: halve the resolution, keep the bigger swing of each pair
    for (uint8_t i = 0; i < TRACE_N / 2; i++) {
      int8_t a = lg.trace[2 * i], b = lg.trace[2 * i + 1];
      lg.trace[i] = (abs(a) >= abs(b)) ? a : b;
    }
    lg.traceN = TRACE_N / 2;
    lgStepMs *= 2;
  }
  lg.trace[lg.traceN++] = (int8_t)constrain(lgPeak / 16, -127, 127);
  lgPeak = 0;
}

void logSample() {                         // called once per control step while running
  int e = dbgErr;
  int a = abs(e);
  lgSumAbs += a; lgSumCorr += dbgCorr; lgSteps++;
  if (a > (int)lg.maxAbsErr) lg.maxAbsErr = a;
  int8_t side = (e > ZN_DEADBAND) ? 1 : ((e < -ZN_DEADBAND) ? -1 : 0);
  if (side != 0) {
    if (lgSide != 0 && side != lgSide) lg.crossings++;
    lgSide = side;
  }
  // a dropout only counts as 'line lost' once it has lasted lostGraceMs (sensor flicker does not)
  lg.diamonds = diamondsRun; lg.diaMask = diamondFirstMask;
  if (lost && !lgPrevLost && millis() - lostSinceMs >= lostGraceMs && lg.lostEvents < 255) { lg.lostEvents++; lgPrevLost = true; }
  if (!lost) lgPrevLost = false;
  if (inBar && !lgPrevBar && lg.bars < 255) lg.bars++;
  lgPrevBar = inBar;
  if (a > abs(lgPeak)) lgPeak = e;
  if (millis() >= lgNextMs) { pushTrace(); lgNextMs += lgStepMs; }
}

void endRunLog() {
  unsigned long dur = millis() - lgStartMs;
  if (dur < 1000 || lgSteps == 0) { Serial.println(F("(run under 1 s - not logged)")); return; }
  if (lgPeak != 0) pushTrace();            // the partial last step
  lg.magic = LOG_MAGIC;
  lg.durMs = dur;
  lg.why = stopWhy;
  lg.avgAbsErr = (uint16_t)(lgSumAbs / lgSteps);
  lg.avgCorr = (int16_t)(lgSumCorr / (int32_t)lgSteps);
  lg.periodMs = (uint16_t)constrain(zPeriodMs, 0, 65535);
  if (atResult == 2) {
    lg.trimOk = 1; lg.trimFrom = atOldTrim; lg.trimTo = cfg.trim;
    lg.trimAvg10 = (int16_t)lround(atAvg * 10); lg.trimWindowMs = atN * 50; lg.trimEnd = atEndReason;
  } else if (atResult == 1) {
    lg.trimOk = 2; lg.trimWindowMs = atN * 50; lg.trimEnd = atEndReason;
  } else if (autoTrimActive) {
    lg.trimOk = 3;
  }
  lg.traceStepMs = (uint16_t)lgStepMs;
  EEPROM.put(LOG_ADDR, lg);
  Serial.print(F("Run logged (")); Serial.print(dur / 1000.0, 1);
  Serial.println(F(" s). Re-plug the laptop and type 'log'."));
}

// Detects start / end of a run, whatever started it, and feeds the log.
void runLogTick() {
  static bool was = false;
  if (running && !was) startRunLog();
  if (!running && was) { endRunLog(); setRunTag(false); }   // the run ended normally: no resume
  was = running;
  if (running) logSample();
}

void printRunLog() {
  RunLog r;
  EEPROM.get(LOG_ADDR, r);
  if (r.magic != LOG_MAGIC) { Serial.println(F("No run logged yet.")); return; }
  Serial.print(F("LAST RUN: ")); Serial.print(r.durMs / 1000.0, 1); Serial.print(F(" s, ended by "));
  switch (r.why) {
    case 1: Serial.println(F("stop command")); break;
    case 2: Serial.println(F("switch opened")); break;
    case 3: Serial.println(F("line lost")); break;
    case 4: Serial.println(F("autotrim finishing")); break;
    case 5: Serial.println(F("map overflow")); break;
    case 6: Serial.println(F("picked up")); break;
    default: Serial.println(F("unknown (power off / reset?)")); break;
  }
  Serial.print(F("settings: kp ")); Serial.print(r.kp, 4);
  Serial.print(F("  ki ")); Serial.print(r.ki, 4);
  Serial.print(F("  kd ")); Serial.print(r.kd, 4);
  Serial.print(F("  speed ")); Serial.print(r.base);
  Serial.print(F("  trim ")); Serial.print(r.trim);
  Serial.print(F("  slow ")); Serial.println(r.slowK, 2);
  if (r.diamonds) {
    Serial.print(F("diamond: ")); Serial.print(r.diamonds); Serial.print(F("  first sensors "));
    for (uint8_t i = 0; i < NUM_SENSORS; i++) Serial.print((r.diaMask & (1 << i)) ? '#' : '.');
    Serial.println();
  }
  if (r.memStart) {
    Serial.print(F("memory: ")); Serial.print(r.memStart == 1 ? F("TRAIN") : F("RUN"));
    Serial.print(F("  fast ")); Serial.print(r.fast);
    Serial.print(F("  look ")); Serial.println(r.look);
  }
  if (r.trimOk) {
    Serial.print(F("TRIM RUN: "));
    if (r.trimOk == 1) {
      Serial.print(r.trimWindowMs / 1000.0, 1); Serial.print(F(" s of straight used, ended by "));
      Serial.print(r.trimEnd == 1 ? F("a curve") : F("the time limit"));
      Serial.print(F(". Average steering ")); Serial.print(r.trimAvg10 / 10.0, 1);
      Serial.print(F(". Trim ")); Serial.print(r.trimFrom); Serial.print(F(" -> ")); Serial.print(r.trimTo);
      Serial.println(F(" (saved)."));
    } else if (r.trimOk == 2) {
      Serial.println(F("not enough clean straight (need about 2 s). Trim unchanged."));
    } else {
      Serial.println(F("aborted (line lost or stopped). Trim unchanged."));
    }
  }
  Serial.print(F("error (0 = centered, 2000 = outermost sensor): average ")); Serial.print(r.avgAbsErr);
  Serial.print(F("  worst ")); Serial.println(r.maxAbsErr);
  Serial.print(F("swings across the line: ")); Serial.print(r.crossings);
  Serial.print(F(" (")); Serial.print(r.crossings * 1000.0 / r.durMs, 1); Serial.print(F(" per second)"));
  Serial.print(F("  line lost: ")); Serial.print(r.lostEvents);
  Serial.print(F("  bars seen: ")); Serial.println(r.bars);
  Serial.print(F("average steering: ")); Serial.print(r.avgCorr);
  Serial.println(F("  (near 0 on a straight when trim is right; + = kept steering right)"));
  if (r.periodMs) { Serial.print(F("wobble period: ")); Serial.print(r.periodMs / 1000.0, 2); Serial.println(F(" s")); }
  Serial.print(F("trace, worst error every ")); Serial.print(r.traceStepMs);
  Serial.println(F(" ms (+ = line was right of center):"));
  for (uint8_t i = 0; i < r.traceN; i++) {
    Serial.print((int)r.trace[i] * 16);
    Serial.print((i % 15 == 14 || i == r.traceN - 1) ? '\n' : ' ');
  }
}

// ---------------- Serial console ----------------
void printStatus() {
  Serial.print(F("running=")); Serial.print(running ? F("YES") : F("no"));
  Serial.print(F("  switch=")); Serial.println(digitalRead(SWITCH_PIN) == LOW ? F("CLOSED") : F("open"));
  Serial.print(F("kp="));    Serial.print(cfg.kp, 4);
  Serial.print(F("  ki="));    Serial.print(cfg.ki, 4);
  Serial.print(F("  kd="));    Serial.println(cfg.kd, 4);
  Serial.print(F("speed="));   Serial.print(cfg.base);
  Serial.print(F("  slow="));  Serial.print(cfg.slowK, 2);
  Serial.print(F("  trim="));  Serial.print(cfg.trim);
  Serial.print(F("  reverse=")); Serial.print(cfg.allowRev ? F("on") : F("off"));
  Serial.print(F("  line="));  Serial.println(cfg.lineIsLow ? F("LOW") : F("HIGH"));
  Serial.print(F("memory="));
  Serial.print(memMode == MEM_OFF ? F("OFF") : (memMode == MEM_TRAIN ? F("TRAIN") : F("RUN")));
  Serial.print(F("  map="));   Serial.print(mapValid ? F("yes") : F("none"));
  Serial.print(F("  fast="));  Serial.print(cfg.fast);
  Serial.print(F("  look="));  Serial.print(cfg.look);
  Serial.print(F("  laps="));  Serial.print(cfg.trainLaps);
  Serial.print(F("  bars="));  Serial.println(cfg.lapBars);
  Serial.print(F("bootmode="));
  Serial.print(cfg.bootMode == 1 ? F("mem") : (cfg.bootMode == 2 ? F("learn") : F("off")));
  Serial.print(F("  delay=")); Serial.print(cfg.startDelay); Serial.println(F(" s"));
}

// Reads up to maxN whitespace-separated integers (replaces sscanf, which costs ~1.5 KB of flash).
uint8_t parseInts(const char *t, long *v, uint8_t maxN) {
  uint8_t n = 0;
  while (n < maxN) {
    while (*t == ' ') t++;
    bool neg = (*t == '-'); if (neg) t++;
    if (*t < '0' || *t > '9') break;
    long x = 0;
    while (*t >= '0' && *t <= '9') { x = x * 10 + (*t - '0'); t++; }
    v[n++] = neg ? -x : x;
  }
  return n;
}

void saveSettings() { cfg.magic = SETTINGS_MAGIC; EEPROM.put(0, cfg); }

bool loadSettings() {
  Settings tmp;
  EEPROM.get(0, tmp);
  if (tmp.magic != SETTINGS_MAGIC) return false;
  cfg = tmp;
  if (cfg.startDelay > 30) cfg.startDelay = 5;   // older saves have no value here
  if (cfg.bootMode > 2) cfg.bootMode = 0;
  return true;
}

bool parseFloatArg(const char *arg, float &out) {
  if (!arg) return false;
  while (*arg == ' ') arg++;
  if (!*arg) return false;
  char c = arg[0];
  if (!(isDigit(c) || c == '.' || c == '-')) return false;
  out = atof(arg);
  return true;
}

bool busy() {                              // true (and says so) while the car is running
  if (running) Serial.println(F("Stop first."));
  return running;
}

void handleCommand(char *line) {
  // trim + lowercase
  while (*line == ' ') line++;
  for (char *p = line; *p; p++) *p = tolower(*p);
  int n = strlen(line);
  while (n > 0 && line[n - 1] == ' ') line[--n] = 0;
  if (n == 0) return;

  char *arg = strchr(line, ' ');
  if (arg) { *arg++ = 0; while (*arg == ' ') arg++; } else arg = (char *)"";
  const char *cmd = line;
  float f;

  if (!strcmp(cmd, "go")) {
    switchRun = false;
    countingDown = false;
    beginArmedRun(F("GO"));
  } else if (!strcmp(cmd, "split")) {
    if (!strcmp(arg, "on")) splitFollow = true;
    else if (!strcmp(arg, "off")) splitFollow = false;
    else { Serial.println(F("Usage: split on|off")); return; }
    Serial.print(F("split ")); Serial.println(splitFollow ? F("ON") : F("OFF"));
  } else if (!strcmp(cmd, "steer")) {
    if (!strcmp(arg, "inner")) innerOnly = true;
    else if (!strcmp(arg, "both")) innerOnly = false;
    else { Serial.println(F("Usage: steer inner|both")); return; }
    Serial.print(F("steer ")); Serial.println(innerOnly ? F("inner") : F("both"));
  } else if (!strcmp(cmd, "curve")) {
    if (!strcmp(arg, "on")) curveMem = true;
    else if (!strcmp(arg, "off")) { curveMem = false; recDir = 0; curveDir = 0; }
    else { Serial.println(F("Usage: curve on|off")); return; }
    Serial.print(F("curve ")); Serial.println(curveMem ? F("ON") : F("OFF"));
  } else if (!strcmp(cmd, "patch")) {
    if (!strcmp(arg, "on")) patchWindow = true;
    else if (!strcmp(arg, "off")) patchWindow = false;
    else { Serial.println(F("Usage: patch on|off")); return; }
    Serial.print(F("patch ")); Serial.println(patchWindow ? F("ON") : F("OFF"));
  } else if (!strcmp(cmd, "diamond")) {
    if (!strcmp(arg, "on")) { diamondOn = true; diamondLeft = false; }
    else if (!strcmp(arg, "left")) { diamondLeft = true; diamondOn = false; diamondActive = false; }
    else if (!strcmp(arg, "off")) { diamondOn = false; diamondLeft = false; diamondActive = false; }
    else if (!strncmp(arg, "confirm", 7) && parseFloatArg(arg + 7, f) && f >= 5 && f <= 250) diamondConfirmMs = (uint8_t)f;
    else if (!strncmp(arg, "after", 5) && parseFloatArg(arg + 5, f) && f >= 0 && f <= 20) diamondAfter = (uint8_t)f;
    else if (parseFloatArg(arg, f) && f >= 0 && f <= 2000) diamondStraightMs = (unsigned long)f;
    else { Serial.println(F("Usage: diamond left|on|off|confirm <ms>|after <n>|<ms>")); return; }
    Serial.print(F("diamond "));
    if (diamondLeft) { Serial.print(F("LEFT confirm ms ")); Serial.println(diamondConfirmMs); return; }
    Serial.print(diamondOn ? F("ON") : F("OFF"));
    if (diamondAfter) { Serial.print(F(" after bar ")); Serial.println(diamondAfter); }
    else { Serial.print(F(" early ms ")); Serial.println(diamondStraightMs); }
  } else if (!strcmp(cmd, "drive")) {
    long dv[3] = { 0, 0, 400 };
    uint8_t n = parseInts(arg, dv, 3);
    int l = (int)dv[0], r = (int)dv[1]; unsigned int ms = (unsigned int)constrain(dv[2], 0, 60000);
    if (n < 2) { Serial.println(F("Usage: drive <L> <R> [ms]")); return; }
    if (busy()) return;
    l = constrain(l, -255, 255); r = constrain(r, -255, 255);
    ms = constrain(ms, 50, 2000);
    bool keep = cfg.allowRev; cfg.allowRev = true;
    driveMotor(leftM, l); driveMotor(rightM, r);
    cfg.allowRev = keep;
    jogActive = true; jogEndMs = millis() + ms;
    Serial.print(F("DRIVE L=")); Serial.print(l); Serial.print(F(" R=")); Serial.print(r);
    Serial.print(F(" for ")); Serial.print(ms); Serial.println(F(" ms"));
  } else if (!strcmp(cmd, "lost")) {
    long lv[2] = { 0, 0 };
    uint8_t n = parseInts(arg, lv, 2);
    unsigned int a = (unsigned int)constrain(lv[0], 0, 60000), b = (unsigned int)constrain(lv[1], 0, 60000);
    if (n < 1 || a < 200 || a > 5000 || (n >= 2 && b > 1000)) { Serial.println(F("Usage: lost <200-5000> [0-1000]")); return; }
    lostStopMs = a; if (n >= 2) lostGraceMs = b;
    Serial.print(F("lost stop ms ")); Serial.print(lostStopMs);
    Serial.print(F(", grace ms ")); Serial.println(lostGraceMs);
  } else if (!strcmp(cmd, "straight")) {
    if (busy()) return;
    float secs = 2.0f;
    if (*arg && (!parseFloatArg(arg, secs) || secs < 0.5f || secs > 5.0f)) { Serial.println(F("Usage: straight [0.5-5]")); return; }
    straightMs = (unsigned long)(secs * 1000);
    straightArmed = true;
    Serial.print(F("Straight test ARMED: ")); Serial.print(secs, 1);
    Serial.println(F(" s, no sensors. go or switch."));
  } else if (!strcmp(cmd, "stop")) {
    switchRun = false;
    countingDown = false;
    autoTrimArmed = false;
    straightArmed = false;
    stopWhy = 1;
    running = false;
    jogActive = false;
    stopMotors();
    Serial.println(F("STOPPED"));
  } else if (!strcmp(cmd, "kp") || !strcmp(cmd, "ki") || !strcmp(cmd, "kd")) {
    if (!parseFloatArg(arg, f) || f < 0) { Serial.println(F("Usage: kp|ki|kd <n>")); return; }
    if (cmd[1] == 'p') cfg.kp = f;
    else if (cmd[1] == 'i') { cfg.ki = f; integral = 0; }
    else cfg.kd = f;
    zPeriodMs = 0;                       // gains changed: restart oscillation measurement
    printStatus();
  } else if (!strcmp(cmd, "speed") || !strcmp(cmd, "base")) {
    if (!parseFloatArg(arg, f) || f < 0 || f > 255) { Serial.println(F("Usage: speed <0-255>")); return; }
    cfg.base = (uint8_t)f;
    printStatus();
  } else if (!strcmp(cmd, "autotrim")) {
    if (busy()) return;
    float secs = AT_DEFAULT_MAX_MS / 1000.0f;
    if (*arg && (!parseFloatArg(arg, secs) || secs < 2 || secs > 15)) { Serial.println(F("Usage: autotrim [2-15]")); return; }
    atMaxMs = (unsigned long)(secs * 1000);
    autoTrimArmed = true;
    Serial.print(F("Trim run ARMED (max ")); Serial.print(secs, 0);
    Serial.println(F(" s). On a straight: go or switch."));
  } else if (!strcmp(cmd, "delay")) {
    if (!parseFloatArg(arg, f) || f < 0 || f > 30) { Serial.println(F("Usage: delay <0-30>")); return; }
    cfg.startDelay = (uint8_t)f;
    printStatus();
  } else if (!strcmp(cmd, "log")) {
    if (busy()) return;
    if (!strcmp(arg, "clear")) { uint16_t z = 0; EEPROM.put(LOG_ADDR, z); EEPROM.update(RESUME_ADDR + 1, 0); Serial.println(F("Run log cleared.")); }
    else { printRunLog(); printResetInfo(); }
  } else if (!strcmp(cmd, "bootmode")) {
    if (!strcmp(arg, "off")) cfg.bootMode = 0;
    else if (!strcmp(arg, "mem")) cfg.bootMode = 1;
    else if (!strcmp(arg, "learn")) cfg.bootMode = 2;
    else { Serial.println(F("Usage: bootmode off|learn|mem")); return; }
    printStatus();
  } else if (!strcmp(cmd, "trim")) {
    if (!parseFloatArg(arg, f) || f < -30 || f > 30) { Serial.println(F("Usage: trim <-30..30>")); return; }
    cfg.trim = (int8_t)f;
    printStatus();
  } else if (!strcmp(cmd, "fast")) {
    if (!parseFloatArg(arg, f) || f < 0 || f > 255) { Serial.println(F("Usage: fast <0-255>")); return; }
    cfg.fast = (uint8_t)f;
    printStatus();
  } else if (!strcmp(cmd, "slow")) {
    if (!parseFloatArg(arg, f) || f < 0 || f > 1) { Serial.println(F("Usage: slow <0-1>")); return; }
    cfg.slowK = f;
    printStatus();
  } else if (!strcmp(cmd, "look")) {
    if (!parseFloatArg(arg, f) || f < 0 || f > 10) { Serial.println(F("Usage: look <0-10>")); return; }
    cfg.look = (uint8_t)f;
    printStatus();
  } else if (!strcmp(cmd, "laps")) {
    if (!parseFloatArg(arg, f) || f < 1 || f > 20) { Serial.println(F("Usage: laps <1-20>")); return; }
    cfg.trainLaps = (uint8_t)f;
    printStatus();
  } else if (!strcmp(cmd, "bars")) {
    if (!parseFloatArg(arg, f) || f < 1 || f > MAX_SEG) { Serial.print(F("Usage: bars <1-")); Serial.print(MAX_SEG); Serial.println('>'); return; }
    cfg.lapBars = (uint8_t)f;
    mapValid = false;                    // an old map no longer matches
    printStatus();
  } else if (!strcmp(cmd, "learn")) {
    if (*arg) {
      if (!parseFloatArg(arg, f) || f < 1 || f > 20) { Serial.println(F("Usage: learn [laps 1-20]")); return; }
      cfg.trainLaps = (uint8_t)f;
    }
    memMode = MEM_TRAIN;
    mapValid = false;
    Serial.print(F("Training armed: ")); Serial.print(cfg.trainLaps);
    Serial.println(F(" laps. Start before the first bar, then go."));
  } else if (!strcmp(cmd, "memrun")) {
    if (!mapValid) { Serial.println(F("No map: learn or loadmap first.")); return; }
    memMode = MEM_RUN;
    Serial.println(F("Memory run armed: same start spot, then go."));
  } else if (!strcmp(cmd, "mem")) {
    if (!strcmp(arg, "off")) { memMode = MEM_OFF; Serial.println(F("Memory OFF")); }
    else Serial.println(F("Usage: mem off"));
  } else if (!strcmp(cmd, "map")) {
    printMap();
  } else if (!strcmp(cmd, "savemap")) {
    if (!mapValid) { Serial.println(F("No map to save.")); return; }
    saveMap();
    Serial.println(F("Map saved to EEPROM"));
  } else if (!strcmp(cmd, "loadmap")) {
    Serial.println(loadMap() ? F("Map loaded from EEPROM") : F("No saved map"));
  } else if (!strcmp(cmd, "rev")) {
    if (!strcmp(arg, "on")) cfg.allowRev = true;
    else if (!strcmp(arg, "off")) cfg.allowRev = false;
    else { Serial.println(F("Usage: rev on|off")); return; }
    printStatus();
  } else if (!strcmp(cmd, "invert")) {
    cfg.lineIsLow = !cfg.lineIsLow;
    printStatus();
  } else if (!strcmp(cmd, "tele")) {
    telemetry = !strcmp(arg, "on");
    if (telemetry) Serial.println(F("mask  err corr L R [seg]"));
    else Serial.println(F("Telemetry off"));
  } else if (!strcmp(cmd, "sensors")) {
    printMask(readSensorMask());
    Serial.println();
  } else if (!strcmp(cmd, "status")) {
    printStatus();
  } else if (!strcmp(cmd, "save")) {
    saveSettings();
    Serial.println(F("Settings saved to EEPROM"));
  } else if (!strcmp(cmd, "load")) {
    Serial.println(loadSettings() ? F("Loaded from EEPROM") : F("No saved settings"));
    printStatus();
  } else {
    Serial.print(F("Unknown: ")); Serial.println(cmd);
  }
}

LineIn usbLine = {{0}, 0}, btLine = {{0}, 0};

void feedChar(LineIn &in, char c) {
  if (c == '\n' || c == '\r') {
    if (in.len == 0) return;                 // ignore the \n of a \r\n pair
    in.buf[in.len] = 0;
    in.len = 0;
    handleCommand(in.buf);
  } else if (in.len < sizeof(in.buf) - 1) {
    in.buf[in.len++] = c;
  }
}

void pollSerial() {
  while (Serial.available() > 0) feedChar(usbLine, (char)Serial.read());
  while (btIn.available() > 0)   feedChar(btLine,  (char)btIn.read());
}

// Starts a normal run, or whichever special run is armed (the 'straight' test,
// or an autotrim) - shared by the 'go' command and the switch, so both start a
// run exactly the same way. normalMsg is only printed for a normal/autotrim
// start; the straight test always reports its own line.
void beginArmedRun(const __FlashStringHelper *normalMsg) {
  if (straightArmed) {                       // 'straight' test: wheels only, sensors ignored
    straightArmed = false;
    float gl, gr; trimGains(gl, gr);
    driveMotor(leftM,  cfg.base, gl);
    driveMotor(rightM, cfg.base, gr);
    jogActive = true; jogEndMs = millis() + straightMs;
    Serial.println(F("STRAIGHT TEST GO"));
    return;
  }
  if (autoTrimArmed) beginAutoTrim();
  resetController();
  running = true;
  Serial.println(normalMsg);
}

// ---------------- Run switch ----------------
// Debounced toggle: every flip, in either direction, does the next thing. Stopped:
// start the countdown (cfg.startDelay seconds, time to unplug the USB cable), then
// the car runs. Counting down: cancel. Running: stop (any run, however it started).
// Only a change counts: the position at power-up does nothing by itself.
// Still fully supported for standalone use, but 'go' (e.g. from the phone or
// the workbench over Bluetooth) does the exact same thing and needs no switch.
void startSwitchRun() {
  countingDown = false;
  switchRun = true;
  beginArmedRun(F("SWITCH GO"));
}

void pollSwitch() {
  static bool raw = false, stable = false;      // true = closed (pin pulled LOW)
  static bool first = true;
  static unsigned long changedMs = 0;
  bool r = (digitalRead(SWITCH_PIN) == LOW);
  if (first) { first = false; raw = stable = r; }   // power-up position is not a "close"
  if (r != raw) { raw = r; changedMs = millis(); }
  if (stable != raw && millis() - changedMs >= SWITCH_DEBOUNCE_MS) {
    stable = raw;
    // Toggle: ANY flip (either direction) stops the car if it is moving, cancels a
    // countdown, or otherwise starts the countdown.
    if (running) {                              // stops any run, however it started
      stopWhy = 2;
      running = false;
      switchRun = false;
      stopMotors();
      Serial.println(F("SWITCH - STOPPED"));
    } else if (countingDown) {
      countingDown = false;
      setRunTag(false);
      Serial.println(F("Countdown cancelled."));
    } else if (cfg.startDelay == 0) {
      setRunTag(true);
      startSwitchRun();
    } else {
      setRunTag(true);                          // written now, during the countdown, not while driving
      countingDown = true;
      countdownMs = millis();
      Serial.print(F("SWITCH - starting in ")); Serial.print(cfg.startDelay);
      Serial.println(F(" s. Unplug USB now. (Flip again to cancel.)"));
    }
  }
  if (countingDown && millis() - countdownMs >= (unsigned long)cfg.startDelay * 1000UL) startSwitchRun();
  if (!running) switchRun = false;              // the run ended some other way

  // LED: fast blink = counting down, steady = running, off = stopped
  if (countingDown) digitalWrite(LED_BUILTIN, (millis() / 100) % 2);
  else digitalWrite(LED_BUILTIN, running ? HIGH : LOW);
}

// ---------------- Arduino entry points ----------------
void setup() {
  resetCause = MCUSR; MCUSR = 0;             // why the chip reset (read before anything else)
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) pinMode(SENSOR_PINS[i], INPUT);
  stopMotors();

  Serial.begin(SERIAL_BAUD);
  btIn.begin(SERIAL_BAUD);                   // HC-05 data mode, same 9600 baud
  bool loaded = loadSettings();
  bool mapLoaded = loadMap();
  Serial.println(F("PID line follower ready. Car is STOPPED - type 'go' to run."));
  if (loaded) Serial.println(F("(settings loaded from EEPROM)"));
  if (mapLoaded) Serial.println(F("(map saved)"));
  { uint16_t m; EEPROM.get(LOG_ADDR, m); if (m == LOG_MAGIC) Serial.println(F("(run log saved)")); }
  printStatus();

  if (cfg.bootMode == 1 && mapValid) {
    memMode = MEM_RUN;
    Serial.println(F("Boot mode: run from the saved map."));
  } else if (cfg.bootMode == 2) {
    memMode = MEM_TRAIN;
    mapValid = false;
    Serial.println(F("Boot mode: train on the first run (map saved automatically)."));
  } else if (cfg.bootMode == 1) {
    Serial.println(F("Boot mode wants a saved map but there is none - plain PID."));
  }

  // Resume after a brown-out (see RESUME_ADDR)
  bool brownout = (resetCause & _BV(BORF)) && !(resetCause & _BV(PORF));
  EEPROM.update(RESUME_ADDR + 2, resetCause);
  if (brownout) { uint8_t n = EEPROM.read(RESUME_ADDR + 1); if (n < 255) EEPROM.update(RESUME_ADDR + 1, n + 1); }
  uint8_t tag = EEPROM.read(RESUME_ADDR);
  if (tag >= RESUME_TAG && tag < RESUME_TAG + RESUME_MAX && brownout) {
    EEPROM.update(RESUME_ADDR, tag + 1);
    Serial.println(F("BROWN-OUT during a run - resuming"));
    startSwitchRun();                        // no countdown: it was already running
  } else if (tag != 0) {
    setRunTag(false);
    if (brownout) Serial.println(F("BROWN-OUT - too many resumes, staying stopped"));
  }
}

void printResetInfo() {
  uint8_t c = EEPROM.read(RESUME_ADDR + 2);
  Serial.print(F("last reset: "));
  if (c & _BV(BORF) && !(c & _BV(PORF))) Serial.print(F("BROWN-OUT"));
  else if (c & _BV(PORF)) Serial.print(F("power-on"));
  else if (c & _BV(EXTRF)) Serial.print(F("reset pin/USB"));
  else if (c & _BV(WDRF)) Serial.print(F("watchdog"));
  else Serial.print(F("unknown"));
  Serial.print(F(" (MCUSR ")); Serial.print(c, HEX);
  Serial.print(F(")  brown-outs: ")); Serial.println(EEPROM.read(RESUME_ADDR + 1));
}

void loop() {
  static unsigned long lastUs = 0, lastTeleMs = 0;

  pollSerial();
  pollSwitch();

  unsigned long nowUs = micros();
  if (nowUs - lastUs >= LOOP_US) {
    float dt = (nowUs - lastUs) / 1000000.0;
    lastUs = nowUs;
    controlStep(dt);
    runLogTick();
  }
  if (jogActive && (running || (long)(millis() - jogEndMs) >= 0)) { jogActive = false; stopMotors(); }

  // Trim run aborted (line lost, 'stop' typed, switch opened)
  if (autoTrimActive && !running) {
    restoreAfterAutoTrim();
    atResult = 3;
  }
  if (atResult) {
    if (atResult == 1) Serial.println(F("Trim run: not enough clean straight (need about 2 s). Trim unchanged."));
    else if (atResult == 3) Serial.println(F("Trim run aborted - trim unchanged."));
    else {
      Serial.print(F("Trim run: ")); Serial.print(atN * 0.05f, 1); Serial.print(F(" s of straight, ended by "));
      Serial.println(atEndReason == 1 ? F("a curve") : F("the time limit"));
      Serial.print(F("average steering needed = ")); Serial.print(atAvg, 1);
      Serial.print(F("   trim ")); Serial.print(atOldTrim);
      Serial.print(F(" -> ")); Serial.println(cfg.trim);
      saveSettings();
      Serial.println(F("Trim saved. Run 'autotrim' again until the average is within about +/-2."));
    }
    // A trim run that ended by itself (not by stop / switch / line lost, which already said
    // so) still ends the run: say STOPPED so the dashboard knows, AFTER the log was written.
    if (atResult != 3) Serial.println(F("STOPPED"));
    atResult = 0;
  }

  // Messages are printed here, never inside controlStep
  if (lapEvent) {
    lapEvent = false;
    Serial.print(F("Lap ")); Serial.print(pendingLap);
    Serial.print(F(": ")); Serial.print(pendingLapMs / 1000.0, 2); Serial.println(F(" s"));
  }
  if (trainDone) {
    trainDone = false;
    Serial.print(F("Training done: ")); Serial.print(track.totalBins);
    Serial.println(F(" bins. Now running from memory ('map' to view)."));
    mapDirty = true;
  }
  // Save the new map once the car has stopped (writing EEPROM takes a moment).
  if (mapDirty && !running) {
    mapDirty = false;
    if (mapValid) { saveMap(); Serial.println(F("Map saved to EEPROM.")); }
  }
  if (overflowMsg) {
    overflowMsg = false;
    stopWhy = 5;
    running = false;
    stopMotors();
    Serial.println(F("Map too big for memory - STOPPED. Raise BIN_WIDTH in the sketch."));
  }

  if (telemetry && running) {
    unsigned long nowMs = millis();
    if (nowMs - lastTeleMs >= 100) {
      lastTeleMs = nowMs;
      printMask(dbgMask);
      Serial.print(' '); Serial.print(dbgErr);
      Serial.print(' '); Serial.print(dbgCorr);
      Serial.print(' '); Serial.print(dbgL);
      Serial.print(' '); Serial.print(dbgR);
      if (memMode != MEM_OFF) { Serial.print(' '); Serial.print(seg); }
      Serial.println();
    }
  }
}
