#pragma once
/*---------------------------------------------------------------------------*/
/*  Intake                                                                   */
/*                                                                           */
/*  The one place that drives the intake motors. Driver control and the AI   */
/*  both use it. Commands set a mode; a background thread (100 Hz) runs the  */
/*  automatic parts:                                                         */
/*                                                                           */
/*    in() / out()  run until told otherwise           (driver: R1 / R2)     */
/*    grab()        run in until an object is inside, then hold it   (L1)    */
/*    hold()        keep a held object in place                              */
/*    stop()        stop                                                     */
/*                                                                           */
/*  "Object inside" comes from the intake distance sensor (robot-config.h).  */
/*  Without one, grab() treats "the intake stalled" as "got it".             */
/*                                                                           */
/*  Anti-jam: if the intake stalls while running in and the sensor sees      */
/*  nothing inside, it backs out briefly and tries again (up to max_unjams   */
/*  times). Needs the sensor; without one a stall could be a held object.    */
/*                                                                           */
/*  Tune the numbers in the constructor (src/intake.cpp) on the real robot.  */
/*---------------------------------------------------------------------------*/

class Intake {
 public:
  enum Mode { OFF = 0, IN, OUT, GRAB, HOLD, UNJAM };

  Intake();
  void init();  // starts the background thread; safe to call more than once

  // ---- commands (any task) ----
  void in(float volts = 12.0f);
  void out(float volts = 12.0f);
  void grab();
  void hold();
  void stop();

  // ---- state ----
  Mode mode() const { return (Mode)mode_; }
  const char *mode_name() const;
  bool  has_object();      // sensor sees an object inside right now
  bool  sensor_ok();       // sensor configured AND plugged in
  float sensor_mm();       // raw reading, -1 if no sensor
  bool  stalled() const { return stalled_; }
  uint32_t grabs() const { return grab_count_; }  // +1 each time grab() gets something
  uint32_t drops() const { return drop_count_; }  // +1 each time a held object is lost

  // Called by the background thread. Unit tests call it directly.
  void update();

  // ---- tuning ----
  float    hold_volts;   // power used to keep an object in; 0 = motor brake-hold
  float    detect_mm;    // sensor reading below this = object inside
  uint32_t detect_ms;    // ...for at least this long (filters flicker)
  uint32_t lost_ms;      // HOLD: sensor empty this long = we dropped it
  float    stall_pct;    // speed (% of max) below this while powered = stalled
  uint32_t stall_ms;     // ...for at least this long
  uint32_t spinup_ms;    // ignore "stalls" this long after starting
  bool     anti_jam;
  uint32_t unjam_ms;     // how long to back out
  float    unjam_volts;
  int      max_unjams;   // give up and stop after this many tries in a row

 private:
  void command(int m, float volts);   // from outside: ignores repeats
  void set_mode(int m, float volts);  // internal: always switches
  void apply();

  volatile int   mode_;
  volatile float volts_;
  int      resume_mode_;   // what UNJAM goes back to
  float    resume_volts_;
  bool     started_;
  bool     stalled_;
  uint32_t mode_since_;
  bool     slow_, seen_, unseen_;
  uint32_t slow_since_, seen_since_, unseen_since_;
  int      unjam_count_;
  volatile uint32_t grab_count_, drop_count_;
};

extern Intake intake;
