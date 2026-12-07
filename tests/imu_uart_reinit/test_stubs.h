#ifndef TEST_STUBS_H_
#define TEST_STUBS_H_

#include "ch.h"
#include "hal.h"
#include "datatypes.h"

// Skip firmware hardware/subsystem headers while keeping real datatypes.h,
// conf_general.h, app.h, packet.h, and crc.h.
#define IMU_IMU_H_
#define NRF_NRF_DRIVER_H_
#define RFHELP_H_
#define COMM_CAN_H_
#define DRIVER_PWM_SERVO_H_
#define SERVO_DEC_H_
#define COMMANDS_H_

void imu_init(imu_config *set);
bool nrf_driver_init(void);
void nrf_driver_stop(void);
void rfhelp_restart(void);
void rfhelp_update_conf(nrf_config *conf);
void comm_can_set_baud(CAN_BAUD baud, int delay_msec);
void pwm_servo_init_servo(void);
void pwm_servo_stop(void);
void servodec_stop(void);
void commands_process_packet(unsigned char *data, unsigned int len,
		void (*reply_func)(unsigned char *data, unsigned int len));

#endif // TEST_STUBS_H_
