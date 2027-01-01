// The driver's own task in the simulator. It is a real thread, but it and the host take turns: only one of them runs at
// any time, and who runs next is decided here, so every run of a sequence is the same run.
//
//  - Given a job, the task runs at once, as far as its next pause(). The stand-ins pause where a device spends its
//    time: in a refresh's scan, in the panel's rest, in a power-up (SquidStandIn.cpp). The host then goes on with that
//    still under way.
//  - A host that waits for the task (a semaphore with a timeout) lets it run until it gives what is waited for.
//  - Otherwise the task gets one pause further each time the harness lets time pass (timePasses()).
#pragma once
#include <string>
#include <vector>

namespace simrtos {

void pause();                       // the task, from inside its work; does nothing on the host's side
bool onTask();                      // whether the caller is the task
bool taskIdle();                    // there is no task, or it waits for a job
void stepTask();                    // the task runs to its next pause
void finishTask();                  // the task runs until it waits for a job
void stopTask();                    // ... and ends; the next xTaskCreate() starts a new one
void timePasses(unsigned long ms);  // the clock goes on by ms, and the timers that are due run

// What no device survives, in words: a wait for something nobody will give. SquidModel.h hands it to the harness.
extern std::vector<std::string> breaches;

}  // namespace simrtos
