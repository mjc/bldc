#ifndef SHUTDOWN_TEST_MC_INTERFACE_H_
#define SHUTDOWN_TEST_MC_INTERFACE_H_

#include <stdbool.h>
#include "datatypes.h"

int mc_interface_motor_now(void);
void mc_interface_select_motor_thread(int motor);
int mc_interface_get_motor_thread(void);
mc_state mc_interface_get_state(void);
void mc_interface_release_motor_override(void);
void mc_interface_release_motor_override_both(void);
void mc_interface_unlock(void);
void mc_interface_set_brake_current(float current);
void mc_interface_ignore_input_both(int time_ms);
bool mc_interface_wait_for_motor_release_both(float timeout);
uint64_t mc_interface_get_odometer(void);

#endif
