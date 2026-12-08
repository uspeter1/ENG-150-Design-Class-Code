/*
  Serial-console motor + line-sensor test for Arduino Nano + L298N
  Open Serial Monitor at 9600 baud, line ending = "Newline" (or "Both NL & CR").

  Pins (taken from the original line-follower sketch):
    ENA D9 (PWM)   IN1 D2   IN2 D3     -> Motor A (left)
    ENB D10 (PWM)  IN3 D4   IN4 D5     -> Motor B (right)
    Sensors: A0 (leftmost) ... A4 (rightmost), center = A2

  Motor commands (case-insensitive):
    enable | disable     enable/disable BOTH motors
    left on|off          enable/disable left motor only
    right on|off         enable/disable right motor only
    fwd | back           set direction for both motors
    lfwd | lback         set direction for left motor
    rfwd | rback         set direction for right motor
    speed <0-255>        set PWM speed for both motors
    lspeed <0-255>       left motor speed
    rspeed <0-255>       right motor speed
    stop                 disable both motors and zero the speed
    status               show enable state, direction, speed

  Sensor commands:
    sensors              print one snapshot of the 5 sensors
    watch                toggle live sensor view (prints whenever it changes)
    watch on | watch off
    invert               flip line polarity (use if line shows as the gaps)

  Motors start DISABLED. A motor only spins when it is enabled AND speed > 0.

  Sensor display:  [#] = sensor sees the line,  [ ] = sensor sees background
*/

// ---- Pin assignments ----
const uint8_t ENA = 9;
const uint8_t IN1 = 2;
const uint8_t IN2 = 3;
const uint8_t ENB = 10;
const uint8_t IN3 = 4;
const uint8_t IN4 = 5;

const uint8_t SENSOR_PINS[5] = {A0, A1, A2, A3, A4};
const int SENSOR_WEIGHT[5] = {-2000, -1000, 0, 1000, 2000};

// Same polarity default as the line-follower sketch (line reads LOW).
bool lineIsLow = true;

// ---- Motor state ----
struct Motor {
  uint8_t enPin;
  uint8_t inA;
  uint8_t inB;
  bool enabled;
  bool forward;
  uint8_t speed;
};

Motor left  = {ENA, IN1, IN2, false, true, 150};
Motor right = {ENB, IN3, IN4, false, true, 150};

// ---- Sensor watch state ----
bool watching = false;
uint8_t lastMask = 0xFF;          // impossible value so the first row always prints
unsigned long lastWatchMs = 0;

// ---- Apply a motor's state to the hardware ----
void applyMotor(const Motor &m) {
  if (!m.enabled || m.speed == 0) {
    // Coast: both inputs low, PWM off
    digitalWrite(m.inA, LOW);
    digitalWrite(m.inB, LOW);
    analogWrite(m.enPin, 0);
    return;
  }
  digitalWrite(m.inA, m.forward ? HIGH : LOW);
  digitalWrite(m.inB, m.forward ? LOW : HIGH);
  analogWrite(m.enPin, m.speed);
}

void applyAll() {
  applyMotor(left);
  applyMotor(right);
}

// ---- Output helpers ----
void printMotor(const char *name, const Motor &m) {
  Serial.print(name);
  Serial.print(": ");
  Serial.print(m.enabled ? "ENABLED " : "disabled ");
  Serial.print(m.forward ? "fwd  " : "back ");
  Serial.print("speed=");
  Serial.println(m.speed);
}

void printStatus() {
  printMotor("Left ", left);
  printMotor("Right", right);
}

void printHelp() {
  Serial.println(F("Motor commands:"));
  Serial.println(F("  enable | disable            (both motors)"));
  Serial.println(F("  left on|off | right on|off  (one motor)"));
  Serial.println(F("  fwd | back | lfwd | lback | rfwd | rback"));
  Serial.println(F("  speed <0-255> | lspeed <0-255> | rspeed <0-255>"));
  Serial.println(F("  stop | status | help"));
  Serial.println(F("Sensor commands:"));
  Serial.println(F("  sensors | watch [on|off] | invert"));
}

// ---- Sensors ----
// Returns a bitmask: bit i set = sensor i is on the line.
uint8_t readSensorMask() {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 5; i++) {
    bool level = digitalRead(SENSOR_PINS[i]);
    bool onLine = lineIsLow ? !level : level;
    if (onLine) mask |= (1 << i);
  }
  return mask;
}

void printSensorHeader() {
  Serial.println(F("   A0    A1    A2    A3    A4"));
  Serial.println(F(" LEFT   .     CTR    .   RIGHT"));
}

void printSensorRow(uint8_t mask) {
  // Row of boxes
  Serial.print(F(" "));
  for (uint8_t i = 0; i < 5; i++) {
    Serial.print((mask & (1 << i)) ? F("[#]   ") : F("[ ]   "));
  }

  // Where is the line relative to center?
  long total = 0;
  int count = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (mask & (1 << i)) {
      total += SENSOR_WEIGHT[i];
      count++;
    }
  }

  if (count == 0) {
    Serial.println(F(" NO LINE"));
    return;
  }

  int error = total / count;
  if (error < -250)      Serial.print(F(" line LEFT   "));
  else if (error > 250)  Serial.print(F(" line RIGHT  "));
  else                   Serial.print(F(" CENTERED    "));
  Serial.print(F("(error "));
  Serial.print(error);
  Serial.println(F(")"));
}

void printRawPins() {
  Serial.print(F(" raw pin levels: "));
  for (uint8_t i = 0; i < 5; i++) {
    Serial.print(digitalRead(SENSOR_PINS[i]));
    Serial.print(' ');
  }
  Serial.print(F("  (line polarity: line = "));
  Serial.print(lineIsLow ? F("LOW") : F("HIGH"));
  Serial.println(F(")"));
}

void printSensorSnapshot() {
  printSensorHeader();
  printSensorRow(readSensorMask());
  printRawPins();
}

void updateWatch() {
  if (!watching) return;
  unsigned long now = millis();
  if (now - lastWatchMs < 100) return;   // refresh at most 10x per second
  lastWatchMs = now;

  uint8_t mask = readSensorMask();
  if (mask != lastMask) {
    printSensorRow(mask);
    lastMask = mask;
  }
}

// ---- Command parsing ----
bool parseSpeed(const String &arg, uint8_t &out) {
  if (arg.length() == 0) return false;
  for (uint16_t i = 0; i < arg.length(); i++) {
    if (!isDigit(arg[i])) return false;
  }
  long v = arg.toInt();
  if (v < 0 || v > 255) return false;
  out = (uint8_t)v;
  return true;
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  // Split into command + argument
  String cmd = line;
  String arg = "";
  int sp = line.indexOf(' ');
  if (sp > 0) {
    cmd = line.substring(0, sp);
    arg = line.substring(sp + 1);
    arg.trim();
  }

  uint8_t v;

  if (cmd == "help" || cmd == "?") {
    printHelp();
    return;
  } else if (cmd == "sensors") {
    printSensorSnapshot();
    return;
  } else if (cmd == "watch") {
    if (arg == "on")       watching = true;
    else if (arg == "off") watching = false;
    else                   watching = !watching;

    if (watching) {
      Serial.println(F("Live sensor view ON (type 'watch' to stop)."));
      printSensorHeader();
      lastMask = 0xFF;   // force the first row to print
    } else {
      Serial.println(F("Live sensor view OFF."));
    }
    return;
  } else if (cmd == "invert") {
    lineIsLow = !lineIsLow;
    Serial.print(F("Line polarity: line = "));
    Serial.println(lineIsLow ? F("LOW") : F("HIGH"));
    lastMask = 0xFF;
    return;
  } else if (cmd == "status") {
    // printed below
  } else if (cmd == "enable") {
    left.enabled = right.enabled = true;
  } else if (cmd == "disable") {
    left.enabled = right.enabled = false;
  } else if (cmd == "stop") {
    left.enabled = right.enabled = false;
    left.speed = right.speed = 0;
  } else if (cmd == "left" || cmd == "right") {
    Motor &m = (cmd == "left") ? left : right;
    if (arg == "on")       m.enabled = true;
    else if (arg == "off") m.enabled = false;
    else { Serial.println(F("Usage: left|right on|off")); return; }
  } else if (cmd == "fwd")   { left.forward = right.forward = true;  }
  else if (cmd == "back")    { left.forward = right.forward = false; }
  else if (cmd == "lfwd")    { left.forward = true;  }
  else if (cmd == "lback")   { left.forward = false; }
  else if (cmd == "rfwd")    { right.forward = true;  }
  else if (cmd == "rback")   { right.forward = false; }
  else if (cmd == "speed" || cmd == "lspeed" || cmd == "rspeed") {
    if (!parseSpeed(arg, v)) {
      Serial.println(F("Speed must be a whole number 0-255"));
      return;
    }
    if (cmd == "speed")       left.speed = right.speed = v;
    else if (cmd == "lspeed") left.speed = v;
    else                      right.speed = v;
  } else {
    Serial.print(F("Unknown command: "));
    Serial.println(cmd);
    Serial.println(F("Type 'help' for the list."));
    return;
  }

  applyAll();
  printStatus();
}

// ---- Arduino entry points ----
String inputBuffer = "";

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  for (uint8_t i = 0; i < 5; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  applyAll();  // motors start disabled/stopped

  Serial.begin(9600);
  Serial.println(F("Motor + sensor console ready. Motors are DISABLED."));
  printHelp();
  printStatus();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      handleCommand(inputBuffer);
      inputBuffer = "";
    } else if (inputBuffer.length() < 40) {
      inputBuffer += c;
    }
  }

  updateWatch();
}