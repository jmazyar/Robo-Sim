#include "Arduino.h"
#include "arduino_robot.ino"

// The motors are 15 % weaker than the sketch believes, and slow to react.
struct Motor {
  Wheel &w;
  int turned_back;  // what channel b shows when the wheel rolls backwards
  double speed = 0, rolled = 0;
  long ticks = 0;
  void run(double dt) {
    double power = pins[w.pwm] / 255.0 * (pins[w.forward] - pins[w.backward]);
    speed += (power * 0.85 * FULL_SPEED - speed) * dt / 0.05;
    rolled += speed * dt;
    for (long now = floor(rolled / MM_PER_TICK); ticks != now;) {
      bool back = now < ticks;
      ticks += back ? -1 : 1;
      pins[w.b] = back ? turned_back : !turned_back;
      on_rise[w.a]();
    }
  }
};

int main() {
  setup();
  Motor l{left, 1}, r{right, 0};
  for (unsigned long last = millis();;) {
    loop();
    unsigned long now = millis();
    l.run((now - last) / 1000.0);
    r.run((now - last) / 1000.0);
    last = now;
    usleep(500);
  }
}
