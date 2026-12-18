#pragma once
using namespace vex;

extern brain Brain;

//To set up a motor called LeftFront here, you'd use
//extern motor LeftFront;
//Every device must be declared "extern" here and created once in robot-config.cpp.

//Drive motors:
extern motor leftFrontMotor;
extern motor leftBackTopMotor;
extern motor leftBackBottomMotor;
extern motor rightFrontMotor;
extern motor rightBackTopMotor;
extern motor rightBackBottomMotor;

/*---------------------------------------------------------------------------*/
/*  VEX AI hardware                                                          */
/*                                                                           */
/*  - The Jetson / Raspberry Pi talks to the Brain over the Brain's micro-USB */
/*    port, so it does not use a Smart Port. That also means printf() goes   */
/*    to the Jetson: do not use printf for debugging (use ai::log instead).  */
/*  - The GPS sensor plugs into a Smart Port AND into the Jetson (USB-C).    */
/*  - VEXlink needs a SECOND V5 radio on its own Smart Port.                 */
/*---------------------------------------------------------------------------*/

// Every Smart Port can only be used once. The drive uses 8, 9, 10, 18, 19, 20.
// INERTIAL_PORT is passed to the JAR chassis in main.cpp, so change it here.
// TODO: GPS and the VEXlink radio are placeholders; set them to the ports you
// actually wire. They can differ per robot.
#define INERTIAL_PORT    PORT11
#define GPS_PORT         PORT13
#define LINK_RADIO_PORT  PORT12

extern gps GPS;

/*---------------------------------------------------------------------------*/
/*  Intake (code in src/intake.cpp)                                          */
/*---------------------------------------------------------------------------*/

// TODO: these ports are placeholders; set them to how the intake is wired.
#define INTAKE_PORT_1       PORT14

// A V5 Distance Sensor pointed across the intake, so it sees an object once
// it's inside. The AI needs this to know it picked something up. If it isn't
// fitted (or set INTAKE_HAS_SENSOR to 0), the code falls back to treating
// "intake stalled" as "probably holding something".
#define INTAKE_HAS_SENSOR   1
#define INTAKE_SENSOR_PORT  PORT15

extern motor IntakeMotor1;
extern motor_group IntakeMotors;
#if INTAKE_HAS_SENSOR
extern distance IntakeSensor;
#endif

// The driver controller. (JAR's arcade drive reads controller(primary)
// directly; that's the same physical controller.)
extern controller Controller1;

// If two of the devices above share a Smart Port, returns which ones (e.g.
// "GPS + Intake motor"); otherwise 0. Shown in red on the Brain screen.
const char *port_clash();

void  vexcodeInit( void );
