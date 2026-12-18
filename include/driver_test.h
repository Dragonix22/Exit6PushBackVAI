#pragma once
/*---------------------------------------------------------------------------*/
/*  Driver control for TESTING                                               */
/*                                                                           */
/*  VEX AI matches have no driver control, so this only runs from           */
/*  usercontrol() when the robot is NOT connected to a field or competition  */
/*  switch.                                                                  */
/*                                                                           */
/*  Controls                                                                 */
/*    Left stick up/down, right stick left/right   arcade drive              */
/*    R1 (hold)      intake in                                               */
/*    R2 (hold)      intake out                                              */
/*    L1 (press)     grab: intake until something is inside, then hold it.   */
/*                   Press again to stop.                                    */
/*    Left / Right   choose a test (shown on the controller screen)          */
/*    A              run the chosen test                                     */
/*    B              STOP everything (test, intake, drive, TEST MATCH)       */
/*    Y              re-seed position from the GPS                           */
/*    Up / Down      change the middle screen line (pose / intake / AI)      */
/*                                                                           */
/*  Tests run one AI action at a time (grab, pick up the nearest object,     */
/*  score what you're holding, drive to the park spot, ...) so each piece    */
/*  can be checked on its own before a full TEST MATCH. While a test runs    */
/*  the sticks and intake buttons are ignored; B stops it.                   */
/*                                                                           */
/*  To add a test: write a function in src/driver_test.cpp and add a line    */
/*  to the TESTS table there.                                                */
/*---------------------------------------------------------------------------*/

namespace driver_test {

void run();   // never returns
bool busy();  // a test is running

}  // namespace driver_test
