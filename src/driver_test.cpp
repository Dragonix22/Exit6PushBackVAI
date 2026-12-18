#include "vex.h"
#include <stdarg.h>

using namespace vex;
using namespace ai::field;

namespace driver_test {

/*----------------------------- result line ---------------------------------*/
// Shown on the bottom row of the controller screen and written to the log.
static char s_result[24] = "A=run  L/R=pick";

static void result(const char *fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vsnprintf(s_result, sizeof(s_result), fmt, args);
  va_end(args);
  ai::log::event("TEST %s", s_result);
}

static const char *class_short(int cls) {
  switch (cls) {
    case RED_BLUE_PIN:    return "R/B pin";
    case BLUE_YELLOW_PIN: return "B/Y pin";
    case RED_YELLOW_PIN:  return "R/Y pin";
    case YELLOW_PIN:      return "Y/Y pin";
    case CUP:             return "cup";
  }
  return "?";
}

static float wrap360(float a) {
  while (a < 0) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

static bool need_gps() {
  if (!ai::pose.seeded()) {
    result("No GPS fix, press Y");
    return true;
  }
  return false;
}

/*-------------------------------- tests ------------------------------------*/
// Each test runs in its own thread, and B stops it. Use ai:: moves (go_to,
// turn_to, drive, ...) so B can interrupt them, and keep tests short.

static void t_grab() {
  ai::mech::intake_begin();
  if (ai::mech::intake_finish(4000)) {
    ai::mech::set_held(NO_CLASS);
    result("Grabbed (%s)", intake.sensor_ok() ? "sensor" : "stall");
  } else {
    result("Nothing (%s)", intake.mode_name());
  }
}

static void t_release() {
  ai::mech::release_all();
  result("Released");
}

static void t_get_object() {
  ai::refresh_alliance();
  ai::Pose p = ai::pose.get();
  const ai::Track *tr = ai::world.nearest_pickable(NO_CLASS, p.x, p.y, 0.3f);
  if (!tr) {
    result("No object seen");
    return;
  }
  ai::Task t;
  memset(&t, 0, sizeof(t));
  t.type = ai::T_GET_OBJECT;
  t.target = tr->id;
  t.x = tr->x;
  t.y = tr->y;
  int cls = tr->cls;
  ai::TaskResult r = ai::run_task(t);
  result("%s: %s", class_short(cls), ai::task_result_name(r));
}

static void t_score_held() {
  if (need_gps()) return;
  ai::refresh_alliance();
  // Something grabbed by hand (L1) counts as held too.
  if (!ai::mech::holding() && intake.mode() == Intake::HOLD) ai::mech::set_held(NO_CLASS);
  if (!ai::mech::holding()) {
    result("Not holding anything");
    return;
  }
  // Nearest goal we're allowed to use.
  ai::Pose p = ai::pose.get();
  int best = -1;
  float best_d = 1e9f;
  for (int g = 0; g < NUM_GOALS; g++) {
    if (!goal_usable_by(g, ai::world.us)) continue;
    float d = hypotf(GOALS[g].x - p.x, GOALS[g].y - p.y);
    if (d < best_d) {
      best_d = d;
      best = g;
    }
  }
  ai::Task t;
  memset(&t, 0, sizeof(t));
  t.type = ai::T_SCORE_HELD;
  t.target = best;
  t.x = GOALS[best].x;
  t.y = GOALS[best].y;
  ai::TaskResult r = ai::run_task(t);
  result("Goal %d: %s", GOALS[best].april_tag, ai::task_result_name(r));
}

static void t_planner_step() {
  if (need_gps()) return;
  ai::refresh_alliance();
  ai::Task t = ai::planner.choose(60.0f);  // as if 60 s were left
  if (t.type == ai::T_PARK || t.type == ai::T_NONE) {
    result("Planner: %s", ai::task_name(t.type));
    return;
  }
  ai::TaskResult r = ai::run_task(t);
  result("%s %s", ai::task_name(t.type), ai::task_result_name(r));
}

static void t_toggle() {
  if (need_gps()) return;
  ai::refresh_alliance();
  ai::Pose p = ai::pose.get();
  int best = 0;
  for (int q = 1; q < NUM_QUADRANTS; q++) {
    if (hypotf(TOGGLES[q].x - p.x, TOGGLES[q].y - p.y) <
        hypotf(TOGGLES[best].x - p.x, TOGGLES[best].y - p.y))
      best = q;
  }
  ai::Task t;
  memset(&t, 0, sizeof(t));
  t.type = ai::T_SET_TOGGLE;
  t.target = best;
  t.x = TOGGLES[best].x;
  t.y = TOGGLES[best].y;
  ai::TaskResult r = ai::run_task(t);
  result("Toggle Q%d: %s", best, ai::task_result_name(r));
}

static void t_park() {
  if (need_gps()) return;
  ai::refresh_alliance();
  float x, y;
  ai::planner.park_point(x, y);
  ai::MoveResult r = ai::go_to(x, y);
  result("Park: %s", ai::move_result_name(r));
}

static void t_face_center() {
  if (need_gps()) return;
  ai::MoveResult r = ai::turn_toward(0, 0);
  result("Face ctr: %s", ai::move_result_name(r));
}

static void t_drive_24() {
  ai::Pose a = ai::pose.get();
  ai::MoveResult r = ai::drive(24.0f);
  ai::Pose b = ai::pose.get();
  result("%.1fin %s", hypotf(b.x - a.x, b.y - a.y), ai::move_result_name(r));
}

static void t_turn_90() {
  ai::Pose a = ai::pose.get();
  ai::MoveResult r = ai::turn_to(wrap360(a.heading + 90.0f));
  ai::Pose b = ai::pose.get();
  float turned = wrap360(b.heading - a.heading);
  result("%.1fdeg %s", turned, ai::move_result_name(r));
}

struct TestEntry {
  const char *name;  // 16 characters max (controller screen)
  void (*fn)(void);
};

static const TestEntry TESTS[] = {
  {"Grab (intake)",    t_grab},
  {"Release",          t_release},
  {"Get nearest obj",  t_get_object},
  {"Score held",       t_score_held},
  {"Planner: 1 task",  t_planner_step},
  {"Nearest toggle",   t_toggle},
  {"Drive to park",    t_park},
  {"Face center",      t_face_center},
  {"Drive 24 in",      t_drive_24},
  {"Turn 90",          t_turn_90},
};
static const int NUM_TESTS = sizeof(TESTS) / sizeof(TESTS[0]);

/*-------------------------------- runner -----------------------------------*/
static int s_sel = 0;
static int s_run = 0;
static volatile bool s_running = false;
static vex::thread *s_thread = 0;

bool busy() { return s_running; }

static int runner() {
  TESTS[s_run].fn();
  chassis.drive_stop(brake);
  s_running = false;
  return 0;
}

static void start_test() {
  if (s_running || ai::test_match_running()) return;
  if (s_thread) {
    delete s_thread;
    s_thread = 0;
  }
  ai::block_motion(false);
  ai::set_deadline(0);
  s_run = s_sel;
  snprintf(s_result, sizeof(s_result), "Running...");
  ai::log::event("TEST start %s", TESTS[s_run].name);
  s_running = true;
  s_thread = new vex::thread(runner);
}

static void stop_all() {
  ai::block_motion(true);  // the test can't start another move
  ai::mech::cancel();      // or keep waiting on the intake
  chassis.drive_stop(brake);
  if (ai::test_match_running()) ai::emergency_stop();
  if (s_running) {
    timer t;
    while (s_running && t.time() < 600) wait(10, msec);
    if (s_running) {  // still stuck somewhere: kill it
      s_thread->interrupt();
      s_running = false;
      chassis.drive_stop(brake);
    }
    result("Stopped");
  }
  intake.stop();
  ai::block_motion(false);
}

/*------------------------------ controller screen --------------------------*/
// 3 rows x 19 columns. The controller link is slow, so only one changed row
// is sent per update, at most every 60 ms.
static char s_shown[3][20];
static int  s_row = 0;

static void pad19(char *buf) {
  int n = strlen(buf);
  while (n < 19) buf[n++] = ' ';
  buf[19] = 0;
}

static void make_rows(char rows[3][20], int page) {
  if (ai::test_match_running()) {
    snprintf(rows[0], 20, "TEST MATCH  B=stop");
  } else {
    snprintf(rows[0], 20, "%c%s", s_running ? '*' : '>', TESTS[s_sel].name);
  }

  if (page == 0) {
    ai::Pose p = ai::pose.get();
    snprintf(rows[1], 20, "X%5.1f Y%5.1f H%3.0f", p.x, p.y, p.heading);
  } else if (page == 1) {
    float d = intake.sensor_mm();
    if (d >= 0.0f) {
      snprintf(rows[1], 20, "IN:%-5s %s %3.0fmm", intake.mode_name(),
               intake.has_object() ? "obj" : "---", d > 999.0f ? 999.0f : d);
    } else {
      snprintf(rows[1], 20, "IN:%-5s no sensor", intake.mode_name());
    }
  } else {
    snprintf(rows[1], 20, "J:%s L:%s G%d %s", ai::jetson_ok() ? "ok" : "--",
             ai::team_link.linked() ? "up" : "--", ai::pose.gps_quality(),
             ai::pose.seeded() ? "fix" : "NO");
  }

  snprintf(rows[2], 20, "%s", s_result);
  for (int i = 0; i < 3; i++) pad19(rows[i]);
}

static void update_screen(int page) {
  char rows[3][20];
  make_rows(rows, page);
  // Send the next row that changed (round robin).
  for (int k = 0; k < 3; k++) {
    int r = (s_row + k) % 3;
    if (strcmp(rows[r], s_shown[r]) != 0) {
      Controller1.Screen.setCursor(r + 1, 1);
      Controller1.Screen.print("%s", rows[r]);
      strcpy(s_shown[r], rows[r]);
      s_row = (r + 1) % 3;
      return;
    }
  }
}

/*--------------------------------- loop ------------------------------------*/
void run() {
  intake.init();
  memset(s_shown, 0, sizeof(s_shown));
  Controller1.Screen.clearScreen();

  bool prevA = false, prevB = false, prevY = false, prevL1 = false;
  bool prevLeft = false, prevRight = false, prevUp = false, prevDown = false;
  bool was_running = false;
  int manual = 0;  // 0 none, 1 in (R1), 2 out (R2)
  int page = 0;
  int tick = 0;

  while (true) {
    bool A = Controller1.ButtonA.pressing();
    bool B = Controller1.ButtonB.pressing();
    bool Y = Controller1.ButtonY.pressing();
    bool L1 = Controller1.ButtonL1.pressing();
    bool R1 = Controller1.ButtonR1.pressing();
    bool R2 = Controller1.ButtonR2.pressing();
    bool Left = Controller1.ButtonLeft.pressing();
    bool Right = Controller1.ButtonRight.pressing();
    bool Up = Controller1.ButtonUp.pressing();
    bool Down = Controller1.ButtonDown.pressing();

    // B always works, whatever else is going on.
    if (B && !prevB) {
      stop_all();
      manual = 0;
    }

    if (!s_running && !ai::test_match_running()) {
      chassis.control_arcade();

      // Intake: R1/R2 while held. Only send a command when it changes, so
      // the intake's own jam and grab logic isn't reset every loop.
      int want = R1 ? 1 : (R2 ? 2 : 0);
      if (want != manual) {
        if (want == 1) intake.in();
        else if (want == 2) intake.out();
        else if (intake.mode() != Intake::GRAB && intake.mode() != Intake::HOLD) {
          // Let go of R1/R2: keep an object if the sensor sees one.
          if (intake.has_object()) intake.hold();
          else intake.stop();
        }
        manual = want;
      }
      if (L1 && !prevL1) {
        Intake::Mode m = intake.mode();
        if (m == Intake::GRAB || m == Intake::HOLD) intake.stop();
        else intake.grab();
      }

      if (Left && !prevLeft) s_sel = (s_sel + NUM_TESTS - 1) % NUM_TESTS;
      if (Right && !prevRight) s_sel = (s_sel + 1) % NUM_TESTS;
      if (A && !prevA) start_test();
      if (Y && !prevY) {
        if (ai::pose.seed_from_gps(500)) {
          ai::Pose p = ai::pose.get();
          result("GPS %.0f,%.0f %s", p.x, p.y,
                 ai::refresh_alliance() == RED ? "RED" : "BLUE");
        } else {
          result("No GPS fix (q%d)", ai::pose.gps_quality());
        }
      }
    }

    if (Up && !prevUp) page = (page + 2) % 3;
    if (Down && !prevDown) page = (page + 1) % 3;

    // Buzz when a test finishes.
    if (was_running && !s_running) Controller1.rumble(".");
    was_running = s_running;

    if (++tick % 3 == 0) update_screen(page);

    prevA = A; prevB = B; prevY = Y; prevL1 = L1;
    prevLeft = Left; prevRight = Right; prevUp = Up; prevDown = Down;
    wait(20, msec);
  }
}

}  // namespace driver_test
