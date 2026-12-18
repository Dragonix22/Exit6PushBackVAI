#pragma once
/*---------------------------------------------------------------------------*/
/*  Behaviors: how a planner Task is carried out with motion + mechanisms.   */
/*                                                                           */
/*  ai::mech is the AI's view of the mechanisms. The intake is real          */
/*  (src/intake.cpp). Scoring isn't built yet: with simulate_scoring = true  */
/*  place() pushes the object out at the goal, so the whole AI loop can be   */
/*  tested on a field today.                                                 */
/*---------------------------------------------------------------------------*/

namespace ai {

enum TaskResult { TASK_OK = 0, TASK_FAILED, TASK_STUCK, TASK_OUT_OF_TIME };

const char *task_result_name(TaskResult r);

TaskResult run_task(const Task &t);

// Back away and turn after getting stuck.
void escape();

namespace mech {

extern bool simulate_intake;   // pretend the intake works (no hardware)
extern bool simulate_scoring;  // pretend scoring/toggles work (no hardware yet)

void init();
void stop();    // stop mechanisms, but keep holding a held object
void cancel();  // abort a running intake_finish() and stop the intake

bool holding();
int  held_class();      // field::ObjClass or NO_CLASS
void set_held(int cls); // after an intake, what vision said we picked up

// Start the intake, then call intake_finish to wait for an object to arrive.
void intake_begin();
bool intake_finish(uint32_t timeout_ms);

bool place();                          // put the held object on the goal in front
bool flip_toggle(field::Alliance want);// set the toggle in front to our color
void release_all();                    // open everything

}  // namespace mech
}  // namespace ai
