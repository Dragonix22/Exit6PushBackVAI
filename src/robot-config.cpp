#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen.
brain  Brain;

//The motor constructor takes motors as (port, ratio, reversed), so for example
//motor LeftFront = motor(PORT1, ratio6_1, false);

//Add your devices below, and don't forget to do the same in robot-config.h:

#if ROBOT_ID == ROBOT_SMALL
#warning "Building for the 18 in robot with the 24 in robot's drive config. Set its ports here and its constants in main.cpp."
#endif

// Drive motors. These assume BLUE (600 rpm) cartridges: with 3.25" wheels and a
// 0.6 external ratio, that is a 360 rpm drive. The gear setting matters because
// ZERO_TRACKER_ODOM measures distance with these motor encoders; the default
// (green, 18:1) would make every odom distance 3x off on blue motors.
// TODO: change ratio6_1 if your cartridges are not blue.
motor leftFrontMotor=motor(PORT10, ratio6_1, true);
motor leftBackTopMotor=motor(PORT8, ratio6_1, false);
motor leftBackBottomMotor=motor(PORT9, ratio6_1, true);
motor rightFrontMotor=motor(PORT20, ratio6_1, false);
motor rightBackTopMotor=motor(PORT18, ratio6_1, true);
motor rightBackBottomMotor=motor(PORT19, ratio6_1, false);

// GPS: gps(port, x offset, y offset, units, heading offset).
// Offsets are from the robot's turning center to the sensor, x to the right
// and y forward, so GPS readings describe the robot center, not the sensor.
// Heading offset is the angle the sensor faces relative to the robot's front
// (180 if the sensor faces backward). Measure these on the real robot.
// IMPORTANT: enter the same offsets in the Jetson web dashboard; the Jetson
// reads the GPS separately and does not learn the offsets from the Brain.
// TODO: measure and set.
#if ROBOT_ID == ROBOT_BIG
gps GPS = gps(GPS_PORT, 0.0, 0.0, mm, 0.0);
#else
gps GPS = gps(GPS_PORT, 0.0, 0.0, mm, 0.0);
#endif

// Intake. One motor for now. To add a second, make IntakeMotor2 the same way
// (with its own port define) and list both: motor_group(IntakeMotor1, IntakeMotor2).
// TODO: set the cartridge and direction to match the real intake. If holding
// R1 in driver control pushes objects OUT, flip false -> true.
motor IntakeMotor1 = motor(INTAKE_PORT_1, ratio6_1, false);
motor_group IntakeMotors = motor_group(IntakeMotor1);
#if INTAKE_HAS_SENSOR
distance IntakeSensor = distance(INTAKE_SENSOR_PORT);
#endif

controller Controller1 = controller(primary);

// Two devices on the same Smart Port. The VEX SDK's PORTn values aren't
// compile-time constants, so this is checked when the program starts, and
// pre_auton shows the clash in red at the top of the Brain screen. (Drive
// motor ports aren't in this list; check those by eye.)
const char *port_clash() {
  struct Use { const char *name; int32_t port; };
  const Use uses[] = {
    {"Inertial", INERTIAL_PORT},
    {"GPS", GPS_PORT},
    {"VEXlink radio", LINK_RADIO_PORT},
    {"Intake motor", INTAKE_PORT_1},
#if INTAKE_HAS_SENSOR
    {"Intake sensor", INTAKE_SENSOR_PORT},
#endif
  };
  const int n = sizeof(uses) / sizeof(uses[0]);
  static char msg[64];
  for (int a = 0; a < n; a++) {
    for (int b = a + 1; b < n; b++) {
      if (uses[a].port == uses[b].port) {
        snprintf(msg, sizeof(msg), "%s + %s", uses[a].name, uses[b].name);
        return msg;
      }
    }
  }
  return 0;
}

void vexcodeInit( void ) {
  // nothing to initialize
}
