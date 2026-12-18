// Host-side FAKE of the vex:: API so the real JAR + AI code can run in unit
// tests on a laptop. Devices read from global variables the test sets.
// Threads never run. Signatures follow api.vex.com for the parts this
// project uses, including overloads that can make a call ambiguous
// (e.g. Brain.Screen.printAt's bool overload), so ambiguity errors show up
// here the same way they would in the real build.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <vector>

namespace vex {
enum directionType { fwd, reverse, undefined_dir };
enum voltageUnits { volt, voltageUnits_mV };
enum rotationUnits { deg, rev, raw };
enum velocityUnits { pct, rpm, dps };
enum percentUnits { percent };
enum brakeType { coast, brake, hold };
enum distanceUnits { mm, inches, cm };
enum turnType { left, right };
enum gearSetting { ratio36_1, ratio18_1, ratio6_1 };
enum timeUnits { sec, msec };
enum fontType { mono12, mono15, mono20, mono30, prop20 };
enum controllerType { primary, partner };
enum class linkType { manager, worker, raw };
enum currentUnits { amp };
enum temperatureUnits { celsius, fahrenheit };
// Like the real SDK, PORTn are NOT compile-time constants (no static_assert,
// case labels or array sizes with them). Defined in the test file.
extern const int32_t PORT1, PORT2, PORT3, PORT4, PORT5, PORT6, PORT7, PORT8,
  PORT9, PORT10, PORT11, PORT12, PORT13, PORT14, PORT15, PORT16, PORT17,
  PORT18, PORT19, PORT20, PORT21, PORT22;

class color { public: color() {} color(int) {} color(int, int, int) {} };
static const color black, white, red, green, blue, yellow, orange, purple, cyan, transparent;

// ---- fake world, set by tests (defined in the test file) ----
extern uint32_t g_now_ms;
extern double g_motor_deg[22];
extern double g_motor_vel[22];    // velocity() returns this, whatever the units
extern double g_motor_volt[22];   // last voltage commanded (+ = fwd, 0 after stop)
extern double g_motor_amp[22];
extern double g_dist_mm[22];      // distance sensor reading
extern bool   g_unplugged[22];    // installed() is false for these ports
extern double g_gyro_rot;
extern double g_gps_x_mm, g_gps_y_mm, g_gps_h;
extern int g_gps_q;
extern std::vector<uint8_t> g_link_tx;

inline void wait(double t, timeUnits u) { g_now_ms += (uint32_t)(u == sec ? t * 1000 : t); }

class timer {
  uint32_t start_;
 public:
  timer() : start_(g_now_ms) {}
  uint32_t time() { return g_now_ms - start_; }
  double time(timeUnits u) { return u == sec ? time() / 1000.0 : time(); }
  void clear() { start_ = g_now_ms; }
  static uint32_t system() { return g_now_ms; }
};
class mutex { public: void lock() {} void unlock() {} bool try_lock() { return true; } };
class thread {
 public:
  static const int32_t threadPriorityLow = 1;
  static const int32_t threadPriorityNormal = 7;
  static const int32_t threadPriorityHigh = 15;
  thread() {}
  thread(int (*)(void)) {}
  thread(void (*)(void)) {}
  thread(int (*)(void *), void *) {}
  void setPriority(int32_t) {}
  void interrupt() {}
};
namespace this_thread { inline void sleep_for(uint32_t t) { g_now_ms += t; } inline void yield() {} }
class task { public: task() {} task(int (*)(void)) {} void stop() {} static void sleep(uint32_t t) { g_now_ms += t; } };
class device {
 protected:
  int32_t port_;
 public:
  device() : port_(0) {}
  device(int32_t p) : port_(p) {}
  bool installed() { return !g_unplugged[port_]; }
};
class triport { public: class port { public: port() {} }; triport(int32_t) {} port Port[8]; };

class motor : public device {
 public:
  int port;
  motor(int32_t p) : device(p), port(p) {}
  motor(int32_t p, bool) : device(p), port(p) {}
  motor(int32_t p, gearSetting) : device(p), port(p) {}
  motor(int32_t p, gearSetting, bool) : device(p), port(p) {}
  void spin(directionType d) { (void)d; }
  void spin(directionType d, double v, voltageUnits) { g_motor_volt[port] = d == fwd ? v : -v; }
  void spin(directionType, double, velocityUnits) {}
  void stop() { g_motor_volt[port] = 0; }
  void stop(brakeType) { g_motor_volt[port] = 0; }
  void setStopping(brakeType) {}
  bool isSpinning() { return g_motor_vel[port] != 0; }
  double position(rotationUnits) { return g_motor_deg[port]; }
  double velocity(velocityUnits) { return g_motor_vel[port]; }
  double current(currentUnits = amp) { return g_motor_amp[port]; }
  double current(percentUnits) { return g_motor_amp[port] * 40.0; }
  double temperature(percentUnits = percent) { return 0; }
  double temperature(temperatureUnits) { return 25; }
};
class motor_group {
  int port_;
  int count_;
 public:
  motor_group() : port_(0), count_(0) {}
  template <typename... Args> motor_group(motor &m1, Args &...) : port_(m1.port), count_(1 + sizeof...(Args)) {}
  void spin(directionType d, double v, voltageUnits) { g_motor_volt[port_] = d == fwd ? v : -v; }
  void stop() { g_motor_volt[port_] = 0; }
  void stop(brakeType) { g_motor_volt[port_] = 0; }
  void setStopping(brakeType) {}
  int32_t count() { return count_; }
  double position(rotationUnits) { return g_motor_deg[port_]; }
  double velocity(velocityUnits) { return g_motor_vel[port_]; }
  double current(currentUnits = amp) { return g_motor_amp[port_]; }
  double current(percentUnits) { return g_motor_amp[port_] * 40.0; }
};
class inertial : public device {
  double off_;
 public:
  inertial(int32_t p) : device(p), off_(0) {}
  void calibrate() {}
  bool isCalibrating() { return false; }
  double rotation() { return g_gyro_rot + off_; }
  void setRotation(double v, rotationUnits) { off_ = v - g_gyro_rot; }
};
class rotation : public device { public: rotation(int32_t p, bool = false) : device(p) {} double position(rotationUnits) { return 0; } };
class encoder { public: encoder(triport::port &) {} double position(rotationUnits) { return 0; } };
class distance : public device {
 public:
  distance(int32_t p) : device(p) {}
  double objectDistance(distanceUnits u) { return u == inches ? g_dist_mm[port_] / 25.4 : g_dist_mm[port_]; }
  bool isObjectDetected() { return g_dist_mm[port_] < 2000; }
};
class gps : public device {
 public:
  gps(int32_t p, double, double, distanceUnits, double, turnType = right) : device(p) {}
  void calibrate() {}
  bool isCalibrating() { return false; }
  double xPosition(distanceUnits = mm) { return g_gps_x_mm; }
  double yPosition(distanceUnits = mm) { return g_gps_y_mm; }
  double heading() { return g_gps_h; }
  int32_t quality() { return g_gps_q; }
};
class serial_link : public device {
 public:
  serial_link(int32_t p, const char *, linkType, bool = false) : device(p) {}
  int32_t send(uint8_t *b, int32_t n) { g_link_tx.insert(g_link_tx.end(), b, b + n); return n; }
  int32_t receive(uint8_t *, int32_t, int32_t = 500) { return 0; }
  bool isLinked() { return true; }
 protected:
  uint32_t crc32(uint8_t *p, uint32_t n, uint32_t acc) {
    for (uint32_t j = 0; j < n; j++) {
      acc ^= (uint32_t)p[j] << 24;
      for (int k = 0; k < 8; k++) acc = (acc & 0x80000000u) ? (acc << 1) ^ 0x04C11DB7u : (acc << 1);
    }
    return acc;
  }
};
class vision { public: class signature {}; class code {}; };
class brain {
 public:
  class lcd { public:
    void clearScreen() {}
    void clearScreen(const color &) {}
    void clearLine(int32_t) {}
    void setCursor(int32_t, int32_t) {}
    void print(const char *, ...) {}
    void print(char *, ...) {}
    void printAt(int32_t, int32_t, const char *, ...) {}
    void printAt(int32_t, int32_t, bool, const char *, ...) {}  // the real SDK has this too
    void setFont(fontType) {}
    void setPenColor(const color &) {}
    void setFillColor(const color &) {}
    void drawRectangle(int, int, int, int) {}
    void drawRectangle(int, int, int, int, const color &) {}
    bool pressing() { return false; } int32_t xPosition() { return 0; } int32_t yPosition() { return 0; } };
  class battery { public: uint32_t capacity() { return 100; } };
  class sdcard { public:
    bool isInserted() { return false; }
    int32_t savefile(const char *, uint8_t *, int32_t) { return 0; }
    int32_t appendfile(const char *, uint8_t *, int32_t) { return 0; }
    int32_t loadfile(const char *, uint8_t *, int32_t) { return 0; } };
  lcd Screen; battery Battery; sdcard SDcard;
};
class controller {
 public:
  class axis { public: int32_t value() { return 0; } int32_t position() { return 0; } };
  class button { public: bool pressing() { return false; } };
  class lcd { public:
    void print(const char *, ...) {}
    void print(char *, ...) {}
    void setCursor(int32_t, int32_t) {}
    void clearLine(int) {}
    void clearLine() {}
    void clearScreen() {}
    void newLine() {} };
  controller() {} controller(controllerType) {}
  axis Axis1, Axis2, Axis3, Axis4;
  button ButtonA, ButtonB, ButtonX, ButtonY, ButtonUp, ButtonDown, ButtonLeft, ButtonRight,
      ButtonL1, ButtonL2, ButtonR1, ButtonR2;
  lcd Screen;
  void rumble(const char *) {}
};
class competition { public:
  void autonomous(void (*)(void)) {} void drivercontrol(void (*)(void)) {}
  bool isEnabled() { return true; } bool isAutonomous() { return false; } bool isDriverControl() { return true; }
  bool isFieldControl() { return false; } bool isCompetitionSwitch() { return false; } };
}  // namespace vex
