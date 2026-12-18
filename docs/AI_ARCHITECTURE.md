# VEX AI (Override) code: how it fits into JAR

This branch adds the VEX AI layer to the JAR template. JAR still does all the
driving (PID, odometry, `drive_to_point`). The AI layer decides *where* to drive
and *what* to do, and talks to the Jetson and the other robot.

The Jetson side is VEX's official code from
[VEX-Robotics/VAIC_26_27](https://github.com/VEX-Robotics/VAIC_26_27)
(`JetsonExample/override.py`, unchanged). Its model detects five classes:
RedBluePin, BlueYellowPin, RedYellowPin, YellowPin, Cup.

## Data flow

```
Jetson (override.py) --USB serial ~15 Hz--> ai::jetson ----+
GPS sensor ------------------------------> PoseEstimator  |
                                              |           v
                                         JAR odom <-- WorldModel <--> TeamLink <--VEXlink--> other robot
                                              |           |
                                              v           v
                                   motion (abortable) <-- Planner -> Task -> actions -> mech -> Intake
```

One background task (`ai_task` in `src/ai/ai_main.cpp`, 50 Hz) runs pose
fusion, the motion supervisor, Jetson requests, the world model, VEXlink and
logging. Isolation routines and AI behaviors run in the competition task and
block; the background task can interrupt their moves.

## Files

| File | What it does |
|---|---|
| `include/robot-id.h` | **Set before downloading:** which robot (24" = `ROBOT_BIG`, VEXlink manager; 18" = `ROBOT_SMALL`, worker) and the VEXlink name |
| `include/robot-config.h`, `src/robot-config.cpp` | Devices. GPS and VEXlink radio ports, GPS offsets |
| `src/main.cpp` | Isolation selector, period routing, status screen, test match button |
| `src/autons.cpp` | JAR tests + Isolation routine templates (`iso_score_preload`, `iso_midfield`) |
| `include/intake.h`, `src/intake.cpp` | Intake: in/out/grab/hold, distance-sensor detection, anti-jam. Used by driver control and the AI |
| `include/driver_test.h`, `src/driver_test.cpp` | Driver control for testing (off-field only): drive, intake buttons, test menu on the controller |
| `include/ai/field.h` | Field frame, VEX AI goal/toggle/loader positions, quadrants, point values |
| `src/ai/pose.cpp` | GPS + odom complementary filter that corrects JAR's odom in place |
| `src/ai/world_model.cpp` | Object tracks with confidence, toggle and goal beliefs, partner info, score estimate |
| `src/ai/team_link.cpp` | VEXlink protocol (STATE 10 Hz, FIELD ~3 Hz, EVENTs sent 3x) |
| `src/ai/motion.cpp` | JAR moves that stop on deadline or when stuck |
| `src/ai/strategy.cpp` | Planner: best expected margin per second; endgame parking |
| `src/ai/actions.cpp` | Behaviors for each task, and `ai::mech` (intake is real; scoring is simulated) |
| `src/ai/logger.cpp` | CSV logs on the Brain's SD card (`ai_000.csv`, ...) |
| `src/ai/ai_jetson.cpp` | VEX's Jetson serial class, unchanged |
| `tests/host/` | Unit tests that run this code on a laptop (`sh tests/host/run_tests.sh`) |

Changes inside JAR are small and marked "Added for VEX AI": a `motion_abort`
check in every motion loop, `set_coordinates()` no longer starts a second odom
task, and `correct_position()` for GPS fusion.

## Rules the code enforces

- **SG12:** no Placing on the Midfield Goal in Endgame (last 10 s). The planner
  won't pick it if the placement would land within `ENDGAME_S + sg12_margin_s`
  (11.5 s) of the end, and `do_score_held` re-checks the clock before placing.
- **SG9:** never interacts with the opposing alliance's goal (`goal_usable_by`).
- **Toggles:** robots always back off after flipping (a touched toggle doesn't count).

## Conventions

- **Frame:** field-centered inches, +Y and heading 0 along the GPS field
  code's +Y, heading clockwise. Same as JAR, so once odom is seeded from the GPS,
  `chassis.drive_to_point(x, y)` takes field coordinates.
- **Red side** is the left + bottom quadrants (`x + y < 0`). Alliance is
  detected from the GPS at the start of Isolation (or forced on the screen).
- **Use `ai::go_to`, `ai::turn_to`, `ai::approach`, ...** in Isolation routines
  and behaviors, not `chassis.*` directly. Only the `ai::` versions respect the
  end-of-period deadline and stuck detection.
- **No `printf`.** USB belongs to the Jetson, and `printf` output goes to it.
  Use `ai::log::event(...)`.
- VEXcode tasks are cooperative. Never call `wait()` while holding a mutex:
  the field kills the competition task at the end of a period, and a killed
  task that holds a lock freezes everything else.

## Match flow

1. **Program start / `pre_auton`:** calibrate IMU + GPS (keep the robot still
   ~3 s), seed odom from the GPS, start the background task.
2. **First autonomous call = Isolation (15 s):** set alliance, run the selected
   Isolation routine with a deadline 0.1 s before the end.
3. **Second autonomous call, or driver control while connected to a field =
   Interaction (1:45):** loop `planner.choose()` -> `run_task()`. Every non-park
   task gets a deadline that leaves time to park. In the last seconds both
   robots park in the Midfield.
4. If a match is replayed, **restart the program** (the Isolation/Interaction
   flag only resets on restart).

Not connected to a field? `usercontrol` runs **driver test mode**
(`src/driver_test.cpp`):

| Control | Does |
|---|---|
| Left stick up/down, right stick left/right | Arcade drive |
| R1 / R2 (hold) | Intake in / out |
| L1 | Grab: intake until something is inside, then hold. Again to stop |
| Left / Right | Pick a test (top line of the controller screen) |
| A | Run the test |
| **B** | **Stop everything**: test, intake, drive, TEST MATCH |
| Y | Re-seed position from the GPS |
| Up / Down | Middle line: pose / intake / AI status |

Tests: Grab, Release, Get nearest object, Score held, Planner: 1 task, Nearest
toggle, Drive to park, Face center, Drive 24 in, Turn 90. The bottom line shows
the result, and the controller buzzes when a test finishes. Add a test by
writing a function in `driver_test.cpp` and adding it to the `TESTS` table.

The **TEST MATCH** button on the Brain screen runs a full 15 s + 1:45 practice
match (controller B stops it).

## Setup checklist

- [ ] `robot-id.h`: put your team number in `TEAM_LINK_NAME`; set `ROBOT_ID` per robot.
- [ ] Ports in `include/robot-config.h`: `INERTIAL_PORT` (also used by the chassis), `GPS_PORT`, `LINK_RADIO_PORT` (second V5 radio for VEXlink). A clash between these three fails the build.
- [ ] GPS plugged into the Brain **and** the Jetson (USB-C).
- [ ] Measure GPS offsets; enter them in `robot-config.cpp` **and** the Jetson web dashboard.
- [ ] Camera offset in the Jetson dashboard; `world.cam_fwd_in` / `cam_right_in` to match.
- [ ] Drive motor cartridges (`ratio6_1` assumed) and the zero-tracker center distance in `main.cpp` (should be positive, about half the track width).
- [ ] Run `JAR: odom_test`, push the robot around, confirm odom.
- [ ] On a real field, confirm the status screen's GPS pose and "side" are right
      from each starting spot, then check the goal/toggle/loader positions in
      `field.h` by driving the robot to them.
- [ ] Intake: set `INTAKE_PORT_1` / `INTAKE_SENSOR_PORT` in `robot-config.h`, and the
      cartridge in `robot-config.cpp`. If R1 pushes objects out, flip the motor's
      reversed flag. Add a second motor to `IntakeMotors` if the intake has two.
- [ ] Intake sensor: put an object in the intake, set the middle controller line to
      the intake page (Up/Down), and set `detect_mm` in `src/intake.cpp` a bit
      above the reading you see.
- [ ] SD card in each Brain for logs.

## Not done yet (on purpose)

- **Scoring and toggle mechanisms.** The intake is real; scoring isn't built.
  With `mech::simulate_scoring = true` (default), `place()` pushes the object out
  in front of the goal and `flip_toggle()` just waits, so the whole AI loop can
  be tested now. Set `simulate_intake = true` to test without an intake.
- **Opponent robots.** The official model doesn't detect robots. Collisions are
  handled only by stuck detection + `escape()`. A robot class on the Jetson
  would let the planner avoid them.
- **Toggle state.** Known only from our own and the partner's actions. A camera
  check (color in the toggle's image region) would fix that.
- **Goal contents.** Counted from scoring events, not seen. Stacked detections
  (`Track::on_goal`) could be used to check them.
- **Starting object layout.** Fill a table from Appendix A to seed the world model.
- **Values marked `TODO verify`** in `field.h`: Midfield size, blue loaders, positions. (Point values are checked against manual v2.1.)
- **Planner timings** (`drive_speed_ips`, `pickup_s`, ...) are guesses until timed on the robot.

## Adding data from the Jetson

Don't change `AI_RECORD`; VEX's dashboard and future updates depend on it.
Add a second packet type on the Jetson (`V5SerialPacket(type=2, ...)`) and a
`case` for it in `ai::jetson::parse()` (`kStateGoodPacket`). Same idea for
VEXlink: add a packet type in `team_link.h`, keep it small (about 520 B/s total),
and update the `static_assert`s.
