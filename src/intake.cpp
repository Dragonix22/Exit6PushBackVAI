#include "vex.h"

using namespace vex;

Intake intake;

Intake::Intake()
    : hold_volts(0.0f),    // TODO tune: try 1.5-3 V if objects slip out
      detect_mm(60.0f),    // TODO measure: sensor reading with an object inside
      detect_ms(40),
      lost_ms(300),
      stall_pct(5.0f),
      stall_ms(250),
      spinup_ms(300),
      anti_jam(true),
      unjam_ms(200),
      unjam_volts(8.0f),
      max_unjams(3),
      mode_(OFF), volts_(0.0f), resume_mode_(OFF), resume_volts_(0.0f),
      started_(false), stalled_(false), mode_since_(0), slow_(false), seen_(false),
      unseen_(false), slow_since_(0), seen_since_(0), unseen_since_(0), unjam_count_(0),
      grab_count_(0), drop_count_(0) {}

static int intake_task() {
  while (true) {
    intake.update();
    this_thread::sleep_for(10);
  }
  return 0;
}

void Intake::init() {
  if (started_) return;
  started_ = true;
  IntakeMotors.stop(brakeType::coast);
  thread t(intake_task);
}

const char *Intake::mode_name() const {
  switch (mode_) {
    case OFF:   return "OFF";
    case IN:    return "IN";
    case OUT:   return "OUT";
    case GRAB:  return "GRAB";
    case HOLD:  return "HOLD";
    case UNJAM: return "UNJAM";
  }
  return "?";
}

/*-------------------------------- sensor -----------------------------------*/
bool Intake::sensor_ok() {
#if INTAKE_HAS_SENSOR
  return IntakeSensor.installed();
#else
  return false;
#endif
}

float Intake::sensor_mm() {
#if INTAKE_HAS_SENSOR
  if (!IntakeSensor.installed()) return -1.0f;
  return (float)IntakeSensor.objectDistance(mm);
#else
  return -1.0f;
#endif
}

bool Intake::has_object() {
  float d = sensor_mm();
  return d >= 0.0f && d < detect_mm;
}

/*------------------------------- commands ----------------------------------*/
// Commands from driver control / the AI go through command(); the intake's
// own automatic changes (grab -> hold, un-jam, give up) use set_mode().
void Intake::command(int m, float volts) {
  // Repeating the same command (e.g. driver holding R1) changes nothing, so
  // stall timing and anti-jam keep working.
  if (mode_ == m && volts_ == volts) return;
  // While un-jamming on the way back to this same command, let it finish.
  if (mode_ == UNJAM && resume_mode_ == m) return;
  set_mode(m, volts);
}

void Intake::set_mode(int m, float volts) {
  mode_ = m;
  volts_ = volts;
  mode_since_ = ai::now_ms();
  slow_ = false;
  stalled_ = false;
  if (m == IN || m == GRAB) unjam_count_ = 0;
  apply();
}

void Intake::in(float volts)  { command(IN, volts); }
void Intake::out(float volts) { command(OUT, volts); }
void Intake::grab()           { command(GRAB, 12.0f); }
void Intake::hold()           { command(HOLD, hold_volts); }
void Intake::stop()           { command(OFF, 0.0f); }

void Intake::apply() {
  switch (mode_) {
    case IN:
    case GRAB:
      IntakeMotors.spin(fwd, volts_, volt);
      break;
    case OUT:
    case UNJAM:
      IntakeMotors.spin(reverse, volts_, volt);
      break;
    case HOLD:
      if (volts_ > 0.0f) IntakeMotors.spin(fwd, volts_, volt);
      else IntakeMotors.stop(brakeType::hold);
      break;
    default:
      IntakeMotors.stop(brakeType::coast);
      break;
  }
}

/*-------------------------------- update -----------------------------------*/
void Intake::update() {
  uint32_t now = ai::now_ms();
  int m = mode_;

  // Sensor, with a little filtering both ways.
  bool raw = has_object();
  if (raw) {
    if (!seen_) { seen_ = true; seen_since_ = now; }
    unseen_ = false;
  } else {
    if (!unseen_) { unseen_ = true; unseen_since_ = now; }
    seen_ = false;
  }
  bool object = seen_ && now - seen_since_ >= detect_ms;
  bool empty_long = unseen_ && now - unseen_since_ >= lost_ms;

  // Stall: powered, past spin-up, but barely turning.
  bool powered = (m == IN || m == GRAB || m == OUT) && volts_ > 3.0f;
  float speed = fabsf((float)IntakeMotors.velocity(velocityUnits::pct));
  if (powered && now - mode_since_ > spinup_ms && speed < stall_pct) {
    if (!slow_) { slow_ = true; slow_since_ = now; }
    stalled_ = now - slow_since_ >= stall_ms;
  } else {
    slow_ = false;
    stalled_ = false;
  }

  bool use_sensor = sensor_ok();

  switch (m) {
    case GRAB: {
      bool got = use_sensor ? object : stalled_;
      if (got) {
        grab_count_++;
        ai::log::event("INTAKE grabbed (%s)", use_sensor ? "sensor" : "stall");
        set_mode(HOLD, hold_volts);
      } else if (use_sensor && stalled_ && anti_jam) {
        resume_mode_ = GRAB;
        resume_volts_ = volts_;
        set_mode(UNJAM, unjam_volts);
      }
      break;
    }
    case IN:
      if (use_sensor && anti_jam && stalled_ && !raw) {
        resume_mode_ = IN;
        resume_volts_ = volts_;
        set_mode(UNJAM, unjam_volts);
      }
      break;
    case UNJAM:
      if (now - mode_since_ >= unjam_ms) {
        unjam_count_++;
        int count = unjam_count_;
        int back = resume_mode_;
        float bv = resume_volts_;
        resume_mode_ = OFF;
        if (count >= max_unjams) {
          ai::log::event("INTAKE jammed %d times, stopping", count);
          set_mode(OFF, 0.0f);
        } else {
          set_mode(back, bv);
          unjam_count_ = count;  // set_mode resets it for IN/GRAB
        }
      }
      break;
    case HOLD:
      if (use_sensor && empty_long) {
        drop_count_++;
        ai::log::event("INTAKE lost the held object");
        set_mode(OFF, 0.0f);
      }
      break;
    default:
      break;
  }
}
