#ifndef MC_INTERFACE_H_
#define MC_INTERFACE_H_

#include <stdbool.h>

void mc_interface_ignore_input_both(int time_ms);
void mc_interface_release_motor_override_both(void);
void mc_interface_release_motor_override(void);
bool mc_interface_wait_for_motor_release_both(float timeout);

#endif
