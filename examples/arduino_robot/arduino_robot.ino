// A robot with two driven wheels for Robo-Sim, together with serial_robot.py.
//
// You need an Arduino (Uno, Nano, Mega or similar), two motors with encoders,
// and a motor driver with one PWM and two direction inputs per motor, such as
// an L298N or TB6612. Set the values below to match your robot.
//
// Over USB, 115200 baud:
//   from the computer: "d LEFT RIGHT"  the speed of each wheel, in mm/s
//   to the computer:   "w LEFT RIGHT"  how far each wheel has rolled, in mm
//                      "b 1" or "b 0"  whether the bumper switch is pressed
//
// The motors stop when no speed came for half a second.

const float WHEEL_DIAMETER = 65.0;   // mm
const float TICKS_PER_TURN = 330.0;  // of the encoder's channel A, rising edges
const float FULL_SPEED = 500.0;      // mm/s of a wheel at full power
// A switch from this pin to GND that closes when the robot bumps into
// something. -1 if it has none.
const int BUMPER = -1;

struct Wheel {
  int pwm, forward, backward;  // pins of the motor driver
  int a, b;                    // pins of the encoder; a must allow interrupts
  volatile long ticks;
  float target;                // mm/s
  float correction;            // power that the speed control has learned
  long before;
};

// On the Uno and Nano, only the pins 2 and 3 allow interrupts.
Wheel left  = {5, 7, 8, 2, 4, 0, 0, 0, 0};
Wheel right = {6, 9, 10, 3, 11, 0, 0, 0, 0};

// If a wheel counts backwards, swap its pins a and b, or its motor's wires.
void leftTick()  { left.ticks  += digitalRead(left.b)  ? -1 : 1; }
void rightTick() { right.ticks += digitalRead(right.b) ? 1 : -1; }

const float MM_PER_TICK = 3.14159265 * WHEEL_DIAMETER / TICKS_PER_TURN;
const unsigned long STEP = 20;  // ms

char line[32];
byte length = 0;
unsigned long lastCommand = 0, lastStep = 0;

void prepare(Wheel &w) {
  pinMode(w.pwm, OUTPUT);
  pinMode(w.forward, OUTPUT);
  pinMode(w.backward, OUTPUT);
  pinMode(w.a, INPUT_PULLUP);
  pinMode(w.b, INPUT_PULLUP);
}

long ticksOf(Wheel &w) {
  noInterrupts();
  long ticks = w.ticks;
  interrupts();
  return ticks;
}

void control(Wheel &w, float seconds) {
  long now = ticksOf(w);
  float speed = (now - w.before) * MM_PER_TICK / seconds;
  w.before = now;
  float power = 0;
  if (w.target == 0) {
    w.correction = 0;
  } else {
    float error = (w.target - speed) / FULL_SPEED;
    w.correction = constrain(w.correction + 2.0 * error * seconds, -0.5, 0.5);
    power = w.target / FULL_SPEED + 0.5 * error + w.correction;
  }
  digitalWrite(w.forward, power > 0 ? HIGH : LOW);
  digitalWrite(w.backward, power < 0 ? HIGH : LOW);
  analogWrite(w.pwm, (int)(constrain(fabs(power), 0.0, 1.0) * 255));
}

void obey() {
  char *rest;
  if (line[0] != 'd') return;
  float l = strtol(line + 1, &rest, 10);
  float r = strtol(rest, NULL, 10);
  left.target = constrain(l, -FULL_SPEED, FULL_SPEED);
  right.target = constrain(r, -FULL_SPEED, FULL_SPEED);
  lastCommand = millis();
}

void setup() {
  Serial.begin(115200);
  prepare(left);
  prepare(right);
  attachInterrupt(digitalPinToInterrupt(left.a), leftTick, RISING);
  attachInterrupt(digitalPinToInterrupt(right.a), rightTick, RISING);
  if (BUMPER >= 0) pinMode(BUMPER, INPUT_PULLUP);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[length] = 0;
      obey();
      length = 0;
    } else if (length < sizeof(line) - 1) {
      line[length++] = c;
    }
  }
  unsigned long now = millis();
  if (now - lastCommand > 500) left.target = right.target = 0;
  if (now - lastStep < STEP) return;
  float seconds = (now - lastStep) / 1000.0;
  lastStep = now;
  control(left, seconds);
  control(right, seconds);
  Serial.print("w ");
  Serial.print(ticksOf(left) * MM_PER_TICK, 1);
  Serial.print(" ");
  Serial.println(ticksOf(right) * MM_PER_TICK, 1);
  if (BUMPER >= 0) {
    Serial.print("b ");
    Serial.println(digitalRead(BUMPER) == LOW ? 1 : 0);
  }
}
