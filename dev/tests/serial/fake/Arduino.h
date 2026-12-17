// Just enough of an Arduino, with two motors and encoders, to run the sketch
// on a PC. Standard input and output are the serial port.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <unistd.h>

typedef unsigned char byte;
enum { LOW, HIGH, INPUT_PULLUP, OUTPUT, RISING };
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : (x) > (hi) ? (hi) : (x))
#define digitalPinToInterrupt(pin) (pin)

static int pins[20];
static void (*on_rise[20])();

inline unsigned long millis() {
  static const auto start = std::chrono::steady_clock::now();
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now() - start).count();
}
inline void pinMode(int, int) {}
inline int digitalRead(int pin) { return pins[pin]; }
inline void digitalWrite(int pin, int v) { pins[pin] = v; }
inline void analogWrite(int pin, int v) { pins[pin] = v; }
inline void attachInterrupt(int pin, void (*f)(), int) { on_rise[pin] = f; }
inline void noInterrupts() {}
inline void interrupts() {}

struct FakeSerial {
  void begin(long) {}
  bool available() {
    pollfd p = {0, POLLIN, 0};
    return poll(&p, 1, 0) > 0 && (p.revents & POLLIN);
  }
  int read() {
    char c;
    if (::read(0, &c, 1) != 1) exit(0);
    return c;
  }
  void print(const char *s) { printf("%s", s); }
  void print(double v, int digits) { printf("%.*f", digits, v); }
  void println(double v, int digits) { printf("%.*f\r\n", digits, v); fflush(stdout); }
  void println(int v) { printf("%d\r\n", v); fflush(stdout); }
} Serial;
