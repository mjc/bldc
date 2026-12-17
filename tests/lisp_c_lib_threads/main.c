#include <assert.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ch.h"
#include "hal.h"
#include "datatypes.h"

/* Skip unrelated firmware headers included by lispif_c_lib.c; stub only what it uses. */
#define HW_H_
#define PACKET_H_
#define MC_INTERFACE_H_
#define COMMANDS_H_
#define COMM_CAN_H_
#define LISPBM_H_
#define UTILS_H_
#define WORKER_H_
#define APP_H_
#define MEMPOOLS_H_
#define IMU_IMU_H_
#define TERMINAL_H_
#define TIMEOUT_H_
#define CONF_CUSTOM_H_
#define TIMER_H_
#define AHRS_h
#define ENCODER_ENCODER_H_
#define CONF_GENERAL_H_
#define SERVO_DEC_H_
#define DRIVER_PWM_SERVO_H_
#define FLASH_HELPER_H_
#define MCPWM_FOC_H_
#define SHUTDOWN_H_

/* Minimal LispBM types and symbols referenced by lispif_c_lib.c */
typedef uintptr_t lbm_value;
typedef uint32_t lbm_type;
typedef uint32_t lbm_cid;
typedef uintptr_t lbm_uint;
typedef intptr_t  lbm_int;
typedef float    lbm_float;

typedef struct {
	uint8_t *buf;
	lbm_uint buf_size;
	lbm_uint buf_pos;
} lbm_flat_value_t;

typedef struct {
	lbm_uint size;
	lbm_uint *data;
} lbm_array_header_t;

typedef lbm_value (*extension_fptr)(lbm_value *, lbm_uint);

#define SYM_TRUE        1U
#define SYM_EERROR      2U
#define ENC_SYM_NIL     0U
#define ENC_SYM_TRUE    1U
#define ENC_SYM_TERROR  3U
#define ENC_SYM_EERROR  2U
#define ENC_SYM_MERROR  4U
#define EVAL_CPS_STATE_PAUSED 1

typedef struct {
	extension_fptr fptr;
	const char *name;
} lbm_extension_t;

#define EXTENSION_SYMBOLS_START 0x10000U
#define TEST_EXT_MAX            32U
static lbm_extension_t test_extension_storage[TEST_EXT_MAX];
static lbm_extension_t *extension_table = test_extension_storage;
static lbm_uint test_next_ext_ix = 0;

static lbm_value lbm_extensions_default(lbm_value *args, lbm_uint argn) {
	(void)args;
	(void)argn;
	return ENC_SYM_EERROR;
}

static lbm_uint lbm_get_num_extensions(void) {
	return test_next_ext_ix;
}

static bool lbm_clr_extension(lbm_uint sym_id) {
	if (sym_id < EXTENSION_SYMBOLS_START) {
		return false;
	}
	lbm_uint ext_id = sym_id - EXTENSION_SYMBOLS_START;
	if (ext_id >= TEST_EXT_MAX) {
		return false;
	}
	test_extension_storage[ext_id].name = NULL;
	test_extension_storage[ext_id].fptr = lbm_extensions_default;
	return true;
}

static void test_reset_extensions(void) {
	for (lbm_uint i = 0; i < TEST_EXT_MAX; i++) {
		test_extension_storage[i].name = NULL;
		test_extension_storage[i].fptr = lbm_extensions_default;
	}
	test_next_ext_ix = 0;
}

typedef struct {
	void(*send_func)(unsigned char *data, unsigned int len);
	void(*process_func)(unsigned char *data, unsigned int len);
	unsigned int rx_read_ptr;
	unsigned int rx_write_ptr;
	int bytes_left;
	unsigned char rx_buffer[520];
	unsigned char tx_buffer[520];
} PACKET_STATE_t;

static int stub_lbm_get_eval_state(void) { return 0; }
#define lbm_get_eval_state stub_lbm_get_eval_state

static lbm_array_header_t *g_stub_array_arg = NULL;
static lbm_value g_stub_array_val = 0xCAFE0001U;

static lbm_value lbm_enc_sym(lbm_uint s) { return s; }
static lbm_uint lbm_car(lbm_value v) {
	if (g_stub_array_arg && v == g_stub_array_val) {
		return (lbm_uint)(uintptr_t)g_stub_array_arg;
	}
	return v;
}
static lbm_value lbm_cdr(lbm_value v) { return v; }
static lbm_value lbm_cons(lbm_value a, lbm_value b) { (void)a; return b; }
static lbm_value lbm_list_destructive_reverse(lbm_value v) { return v; }
static bool lbm_is_array_r(lbm_value v) { return g_stub_array_arg != NULL && v == g_stub_array_val; }
static bool lbm_is_cons(lbm_value v) { (void)v; return false; }
static bool lbm_is_number(lbm_value v) { (void)v; return false; }
static bool lbm_is_char(lbm_value v) { (void)v; return false; }
static bool lbm_is_symbol(lbm_value v) { (void)v; return false; }
static bool lbm_is_symbol_nil(lbm_value v) { return v == ENC_SYM_NIL; }
static bool lbm_is_symbol_true(lbm_value v) { return v == ENC_SYM_TRUE; }
static lbm_value lbm_enc_i(lbm_int x) { return (lbm_value)x; }
static lbm_value lbm_enc_u(lbm_uint x) { return x; }
static lbm_value lbm_enc_char(uint8_t x) { return x; }
static lbm_value lbm_enc_float(float f) { (void)f; return 0; }
static lbm_value lbm_enc_u32(uint32_t u) { return u; }
static lbm_value lbm_enc_i32(int32_t i) { return (lbm_value)i; }
static float lbm_dec_as_float(lbm_value v) { (void)v; return 0.0f; }
static uint32_t lbm_dec_as_u32(lbm_value v) { return v; }
static int32_t lbm_dec_as_i32(lbm_value v) { return (int32_t)v; }
static uint8_t lbm_dec_char(lbm_value v) { return (uint8_t)v; }
static char *lbm_dec_str(lbm_value v) { (void)v; return NULL; }
static lbm_uint lbm_dec_sym(lbm_value v) { return v; }
static bool lbm_heap_allocate_array(lbm_value *v, lbm_uint n) { (void)v; (void)n; return false; }
static bool lbm_add_extension(const char *s, extension_fptr f) {
	for (lbm_uint i = 0; i < test_next_ext_ix; i++) {
		if (test_extension_storage[i].name && strcmp(test_extension_storage[i].name, s) == 0) {
			test_extension_storage[i].fptr = f;
			return true;
		}
	}
	if (test_next_ext_ix < TEST_EXT_MAX) {
		test_extension_storage[test_next_ext_ix].name = s;
		test_extension_storage[test_next_ext_ix].fptr = f;
		test_next_ext_ix++;
		return true;
	}
	return false;
}
static void lbm_block_ctx_from_extension(void) {}
static bool lbm_unblock_ctx(lbm_cid c, lbm_flat_value_t *f) { (void)c; (void)f; return false; }
static bool lbm_unblock_ctx_unboxed(lbm_cid c, lbm_value v) { (void)c; (void)v; return false; }
static lbm_cid lbm_get_current_cid(void) { return 0; }
static int lbm_set_error_reason(char *s) { (void)s; return 1; }
static void lbm_pause_eval_with_gc(uint32_t n) { (void)n; }
static void lbm_continue_eval(void) {}
static int lbm_send_message(lbm_cid c, lbm_value m) { (void)c; (void)m; return 0; }
static int lbm_add_symbol_const(const char *s, lbm_uint *id) { (void)s; (void)id; return 0; }
static int lbm_get_symbol_by_name(const char *s, lbm_uint *id) { (void)s; (void)id; return 0; }
static bool lbm_start_flatten(lbm_flat_value_t *v, size_t n) { (void)v; (void)n; return false; }
static bool lbm_finish_flatten(lbm_flat_value_t *v) { (void)v; return false; }
static bool f_b(lbm_flat_value_t *v, uint8_t b) { (void)v; (void)b; return false; }
static bool f_cons(lbm_flat_value_t *v) { (void)v; return false; }
static bool f_float(lbm_flat_value_t *v, float f) { (void)v; (void)f; return false; }
static bool f_i(lbm_flat_value_t *v, lbm_int i) { (void)v; (void)i; return false; }
static bool f_i32(lbm_flat_value_t *v, int32_t w) { (void)v; (void)w; return false; }
static bool f_i64(lbm_flat_value_t *v, int64_t w) { (void)v; (void)w; return false; }
static bool f_lbm_array(lbm_flat_value_t *v, uint32_t n, uint8_t *d) { (void)v; (void)n; (void)d; return false; }
static bool f_sym(lbm_flat_value_t *v, lbm_uint s) { (void)v; (void)s; return false; }
static bool f_u32(lbm_flat_value_t *v, uint32_t w) { (void)v; (void)w; return false; }
static bool f_u64(lbm_flat_value_t *v, uint64_t w) { (void)v; (void)w; return false; }

#include "lispif.h"

/* Hardware/driver/firmware macros & stubs required by lispif_c_lib.c */
#define UTILS_AGE_S(t)              ((float)(t) * 0.0001f)
#define ADC_VOLTS(x)                ((void)(x), 0.0f)
#define ADC_IND_EXT                 0
#define ADC_IND_EXT2                1
#define HW_HALL_ENC_GPIO1           GPIOA
#define HW_HALL_ENC_PIN1            0
#define HW_HALL_ENC_GPIO2           GPIOA
#define HW_HALL_ENC_PIN2            1
#define HW_HALL_ENC_GPIO3           GPIOA
#define HW_HALL_ENC_PIN3            2
#define HW_UART_TX_PORT             GPIOA
#define HW_UART_TX_PIN              9
#define HW_UART_RX_PORT             GPIOA
#define HW_UART_RX_PIN              10
#define HW_UART_GPIO_AF             7
static usart_stub_t stub_usart = {0};
static SerialDriver stub_uart_dev = { .oqueue = 0, .usart = &stub_usart };
#define HW_UART_DEV                 stub_uart_dev
#define SHUTDOWN_SET_SAMPLING_DISABLED(d) ((void)(d))
#define __NOP()                     ((void)0)

static atomic_bool g_force_invalid_stop = false;
static bool utils_is_func_valid(void *f) { return f != NULL && !atomic_load(&g_force_invalid_stop); }
static void utils_truncate_number_int(int *v, int min, int max) {
	if (*v < min) *v = min;
	if (*v > max) *v = max;
}
static void utils_sys_lock_cnt(void) {}
static void utils_sys_unlock_cnt(void) {}

static int commands_printf_lisp(const char *fmt, ...) { (void)fmt; return 0; }
static void commands_process_packet(unsigned char *d, unsigned int l, void(*r)(unsigned char*, unsigned int)) { (void)d; (void)l; (void)r; }
static void commands_send_app_data(unsigned char *d, unsigned int l) { (void)d; (void)l; }
static bool commands_set_app_data_handler(void (*f)(unsigned char*, unsigned int)) { (void)f; return true; }
static void commands_init_plot(const char *n, const char *x) { (void)n; (void)x; }
static void commands_plot_add_graph(const char *n) { (void)n; }
static void commands_plot_set_graph(int g) { (void)g; }
static void commands_send_plot_points(float x, float y) { (void)x; (void)y; }
static void commands_unregister_reply_func(void(*r)(unsigned char*, unsigned int)) { (void)r; }
static void commands_apply_mcconf_hw_limits(mc_configuration *c) { (void)c; }
static void commands_apply_appconf_hw_limits(app_configuration *c) { (void)c; }

static void comm_can_set_sid_rx_callback(bool (*p)(uint32_t, uint8_t*, uint8_t)) { (void)p; }
static void comm_can_set_eid_rx_callback(bool (*p)(uint32_t, uint8_t*, uint8_t)) { (void)p; }
static void comm_can_transmit_sid(uint32_t id, const uint8_t *d, uint8_t l) { (void)id; (void)d; (void)l; }
static void comm_can_transmit_eid(uint32_t id, const uint8_t *d, uint8_t l) { (void)id; (void)d; (void)l; }
static void comm_can_send_buffer(uint8_t id, uint8_t *d, unsigned int l, uint8_t s) { (void)id; (void)d; (void)l; (void)s; }
static void comm_can_set_duty(uint8_t id, float v) { (void)id; (void)v; }
static void comm_can_set_current(uint8_t id, float v) { (void)id; (void)v; }
static void comm_can_set_current_off_delay(uint8_t id, float v, float d) { (void)id; (void)v; (void)d; }
static void comm_can_set_current_brake(uint8_t id, float v) { (void)id; (void)v; }
static void comm_can_set_rpm(uint8_t id, float v) { (void)id; (void)v; }
static void comm_can_set_pos(uint8_t id, float v) { (void)id; (void)v; }
static void comm_can_set_current_rel(uint8_t id, float v) { (void)id; (void)v; }
static void comm_can_set_current_rel_off_delay(uint8_t id, float v, float d) { (void)id; (void)v; (void)d; }
static void comm_can_set_current_brake_rel(uint8_t id, float v) { (void)id; (void)v; }
static bool comm_can_ping(uint8_t id, HW_TYPE *t) { (void)id; (void)t; return false; }
static can_status_msg *comm_can_get_status_msg_index(int i) { (void)i; return NULL; }
static can_status_msg *comm_can_get_status_msg_id(int i) { (void)i; return NULL; }
static can_status_msg_2 *comm_can_get_status_msg_2_index(int i) { (void)i; return NULL; }
static can_status_msg_2 *comm_can_get_status_msg_2_id(int i) { (void)i; return NULL; }
static can_status_msg_3 *comm_can_get_status_msg_3_index(int i) { (void)i; return NULL; }
static can_status_msg_3 *comm_can_get_status_msg_3_id(int i) { (void)i; return NULL; }
static can_status_msg_4 *comm_can_get_status_msg_4_index(int i) { (void)i; return NULL; }
static can_status_msg_4 *comm_can_get_status_msg_4_id(int i) { (void)i; return NULL; }
static can_status_msg_5 *comm_can_get_status_msg_5_index(int i) { (void)i; return NULL; }
static can_status_msg_5 *comm_can_get_status_msg_5_id(int i) { (void)i; return NULL; }
static can_status_msg_6 *comm_can_get_status_msg_6_index(int i) { (void)i; return NULL; }
static can_status_msg_6 *comm_can_get_status_msg_6_id(int i) { (void)i; return NULL; }

static mc_configuration stub_mcconf;
static app_configuration stub_appconf;
static gnss_data stub_gnss;

static const volatile mc_configuration *mc_interface_get_configuration(void) { return &stub_mcconf; }
static int mc_interface_motor_now(void) { return 1; }
static void mc_interface_select_motor_thread(int m) { (void)m; }
static int mc_interface_get_motor_thread(void) { return 1; }
static bool mc_interface_dccal_done(void) { return true; }
static void mc_interface_set_pwm_callback(void (*f)(void)) { (void)f; }
static mc_fault_code mc_interface_get_fault(void) { return FAULT_CODE_NONE; }
static const char *mc_interface_fault_to_string(mc_fault_code f) { (void)f; return ""; }
static void mc_interface_set_duty(float v) { (void)v; }
static void mc_interface_set_duty_noramp(float v) { (void)v; }
static void mc_interface_set_pid_speed(float v) { (void)v; }
static void mc_interface_set_pid_pos(float v) { (void)v; }
static void mc_interface_set_current(float v) { (void)v; }
static void mc_interface_set_brake_current(float v) { (void)v; }
static void mc_interface_set_current_rel(float v) { (void)v; }
static void mc_interface_set_brake_current_rel(float v) { (void)v; }
static void mc_interface_set_handbrake(float v) { (void)v; }
static void mc_interface_set_handbrake_rel(float v) { (void)v; }
static int mc_interface_set_tachometer_value(int v) { return v; }
static void mc_interface_release_motor(void) {}
static bool mc_interface_wait_for_motor_release(float s) { (void)s; return true; }
static float mc_interface_get_duty_cycle_now(void) { return 0.0f; }
static float mc_interface_get_sampling_frequency_now(void) { return 0.0f; }
static float mc_interface_get_rpm(void) { return 0.0f; }
static float mc_interface_get_amp_hours(bool r) { (void)r; return 0.0f; }
static float mc_interface_get_amp_hours_charged(bool r) { (void)r; return 0.0f; }
static float mc_interface_get_watt_hours(bool r) { (void)r; return 0.0f; }
static float mc_interface_get_watt_hours_charged(bool r) { (void)r; return 0.0f; }
static float mc_interface_get_tot_current(void) { return 0.0f; }
static float mc_interface_get_tot_current_filtered(void) { return 0.0f; }
static float mc_interface_get_tot_current_directional(void) { return 0.0f; }
static float mc_interface_get_tot_current_directional_filtered(void) { return 0.0f; }
static float mc_interface_get_tot_current_in(void) { return 0.0f; }
static float mc_interface_get_tot_current_in_filtered(void) { return 0.0f; }
static float mc_interface_get_input_voltage_filtered(void) { return 0.0f; }
static int mc_interface_get_tachometer_value(bool r) { (void)r; return 0; }
static int mc_interface_get_tachometer_abs_value(bool r) { (void)r; return 0; }
static float mc_interface_get_pid_pos_set(void) { return 0.0f; }
static float mc_interface_get_pid_pos_now(void) { return 0.0f; }
static void mc_interface_update_pid_pos_offset(float a, bool s) { (void)a; (void)s; }
static float mc_interface_temp_fet_filtered(void) { return 0.0f; }
static float mc_interface_temp_motor_filtered(void) { return 0.0f; }
static float mc_interface_get_battery_level(float *w) { (void)w; return 0.0f; }
static float mc_interface_get_speed(void) { return 0.0f; }
static float mc_interface_get_distance(void) { return 0.0f; }
static float mc_interface_get_distance_abs(void) { return 0.0f; }
static uint64_t mc_interface_get_odometer(void) { return 0; }
static void mc_interface_set_odometer(uint64_t o) { (void)o; }
static void mc_interface_set_current_off_delay(float c) { (void)c; }
static float mc_interface_stat_speed_avg(void) { return 0.0f; }
static float mc_interface_stat_speed_max(void) { return 0.0f; }
static float mc_interface_stat_power_avg(void) { return 0.0f; }
static float mc_interface_stat_power_max(void) { return 0.0f; }
static float mc_interface_stat_current_avg(void) { return 0.0f; }
static float mc_interface_stat_current_max(void) { return 0.0f; }
static float mc_interface_stat_temp_mosfet_avg(void) { return 0.0f; }
static float mc_interface_stat_temp_mosfet_max(void) { return 0.0f; }
static float mc_interface_stat_temp_motor_avg(void) { return 0.0f; }
static float mc_interface_stat_temp_motor_max(void) { return 0.0f; }
static float mc_interface_stat_count_time(void) { return 0.0f; }
static void mc_interface_stat_reset(void) {}
static volatile gnss_data *mc_interface_gnss(void) { return &stub_gnss; }
static void mc_interface_set_openloop_current(float c, float r) { (void)c; (void)r; }
static void mc_interface_set_openloop_phase(float c, float p) { (void)c; (void)p; }
static void mc_interface_set_openloop_duty(float d, float r) { (void)d; (void)r; }
static void mc_interface_set_openloop_duty_phase(float d, float p) { (void)d; (void)p; }

static const app_configuration *app_get_configuration(void) { return &stub_appconf; }
static void app_set_configuration(app_configuration *c) { (void)c; }
static float app_nunchuk_get_decoded_x(void) { return 0.0f; }
static float app_nunchuk_get_decoded_y(void) { return 0.0f; }
static bool app_nunchuk_get_bt_c(void) { return false; }
static bool app_nunchuk_get_bt_z(void) { return false; }
static bool app_nunchuk_get_is_rev(void) { return false; }
static float app_nunchuk_get_update_age(void) { return 0.0f; }
static bool app_is_output_disabled(void) { return false; }

static mc_configuration *mempools_alloc_mcconf(void) { return &stub_mcconf; }
static void mempools_free_mcconf(mc_configuration *c) { (void)c; }
static app_configuration *mempools_alloc_appconf(void) { return &stub_appconf; }
static void mempools_free_appconf(app_configuration *c) { (void)c; }

static bool conf_general_read_eeprom_var_custom(eeprom_var *v, int a) { (void)v; (void)a; return false; }
static bool conf_general_store_eeprom_var_custom(eeprom_var *v, int a) { (void)v; (void)a; return false; }
static void conf_general_read_app_configuration(app_configuration *c) { (void)c; }
static bool conf_general_store_app_configuration(app_configuration *c) { (void)c; return true; }
static bool conf_general_store_mc_configuration(mc_configuration *c, bool p) { (void)c; (void)p; return true; }
static bool conf_general_store_backup_data(void) { return true; }

static void conf_custom_add_config(int (*a)(uint8_t*, bool), bool (*b)(uint8_t*), int (*c)(uint8_t**)) { (void)a; (void)b; (void)c; }
static void conf_custom_clear_configs(void) {}

static bool imu_startup_done(void) { return true; }
static float imu_get_roll(void) { return 0.0f; }
static float imu_get_pitch(void) { return 0.0f; }
static float imu_get_yaw(void) { return 0.0f; }
static void imu_get_rpy(float *v) { (void)v; }
static void imu_get_accel(float *v) { (void)v; }
static void imu_get_gyro(float *v) { (void)v; }
static void imu_get_mag(float *v) { (void)v; }
static void imu_derotate(const float *i, float *o) { (void)i; (void)o; }
static void imu_get_accel_derotated(float *v) { (void)v; }
static void imu_get_gyro_derotated(float *v) { (void)v; }
static void imu_get_quaternions(float *v) { (void)v; }
static void imu_get_calibration(float y, float *c) { (void)y; (void)c; }
static void imu_set_yaw(float y) { (void)y; }
static void imu_set_read_callback(void (*f)(float*, float*, float*, float)) { (void)f; }

static void ahrs_init_attitude_info(ATTITUDE_INFO *a) { (void)a; }
static void ahrs_update_initial_orientation(const float *a, const float *m, ATTITUDE_INFO *i) { (void)a; (void)m; (void)i; }
static void ahrs_update_mahony_imu(const float *g, const float *a, float dt, ATTITUDE_INFO *i) { (void)g; (void)a; (void)dt; (void)i; }
static void ahrs_update_madgwick_imu(const float *g, const float *a, float dt, ATTITUDE_INFO *i) { (void)g; (void)a; (void)dt; (void)i; }
static float ahrs_get_roll(const ATTITUDE_INFO *a) { (void)a; return 0.0f; }
static float ahrs_get_pitch(const ATTITUDE_INFO *a) { (void)a; return 0.0f; }
static float ahrs_get_yaw(const ATTITUDE_INFO *a) { (void)a; return 0.0f; }

static void encoder_set_custom_callbacks(float (*a)(void), bool (*b)(void), char* (*c)(void)) { (void)a; (void)b; (void)c; }
static void terminal_register_command_callback(const char *c, const char *h, const char *a, void (*cb)(int, const char**)) { (void)c; (void)h; (void)a; (void)cb; }
static void terminal_unregister_callback(void (*cb)(int, const char**)) { (void)cb; }
static void timeout_reset(void) {}
static bool timeout_has_timeout(void) { return false; }
static float timeout_secs_since_update(void) { return 0.0f; }
static uint32_t timer_time_now(void) { return 0; }
static float timer_seconds_elapsed_since(uint32_t t) { (void)t; return 0.0f; }
static void timer_sleep(float s) { (void)s; }
static void worker_execute(void (*f)(void*), void *a) { (void)f; (void)a; }
static void servodec_init(void (*f)(void)) { (void)f; }
static bool servodec_is_running(void) { return false; }
static void servodec_set_pulse_options(float a, float b, bool c) { (void)a; (void)b; (void)c; }
static float servodec_get_servo(int n) { (void)n; return 0.0f; }
static uint32_t servodec_get_time_since_update(void) { return 0; }
static void pwm_servo_stop(void) {}
static bool flash_helper_read_nvm(uint8_t *v, unsigned int l, unsigned int a) { (void)v; (void)l; (void)a; return false; }
static bool flash_helper_write_nvm(uint8_t *v, unsigned int l, unsigned int a) { (void)v; (void)l; (void)a; return false; }
static bool flash_helper_wipe_nvm(void) { return false; }
static float mcpwm_foc_get_id_filter(void) { return 0.0f; }
static float mcpwm_foc_get_iq_filter(void) { return 0.0f; }
static float mcpwm_foc_get_vd(void) { return 0.0f; }
static float mcpwm_foc_get_vq(void) { return 0.0f; }
static bool mcpwm_foc_beep(float a, float b, float c) { (void)a; (void)b; (void)c; return false; }
static bool mcpwm_foc_play_tone(int a, float b, float c) { (void)a; (void)b; (void)c; return false; }
static void mcpwm_foc_stop_audio(bool a) { (void)a; }
static bool mcpwm_foc_set_audio_sample_table(int a, const float *b, int c) { (void)a; (void)b; (void)c; return false; }
static const float *mcpwm_foc_get_audio_sample_table(int a) { (void)a; return NULL; }
static bool mcpwm_foc_play_audio_samples(const int8_t *a, int b, float c, float d) { (void)a; (void)b; (void)c; (void)d; return false; }
static void mcpwm_foc_set_fw_override(float c) { (void)c; }
static float utils_map(float x, float imin, float imax, float omin, float omax) {
	return (x - imin) * (omax - omin) / (imax - imin) + omin;
}
bool lispif_symbol_to_io(lbm_uint s, stm32_gpio_t **g, uint32_t *p) { (void)s; (void)g; (void)p; return false; }

/* Tracked allocator & ChibiOS pthread runtime verifying thread-exit/wait/free ordering */
#define MAX_TRACKED_ALLOCS 256

typedef struct {
	void *ptr;
	void *raw_free_ptr;
	size_t size;
	bool in_use;
	bool is_thread_mem;
	thread_t *tp;
	bool ch_wait_returned;
} tracked_alloc_t;

_Thread_local mutex_t *test_locked_mtx = NULL;
_Thread_local bool test_in_isr = false;

static pthread_mutex_t g_alloc_mtx = PTHREAD_MUTEX_INITIALIZER;
static tracked_alloc_t g_allocs[MAX_TRACKED_ALLOCS];
static int g_active_allocs = 0;
static int g_total_waits = 0;
static int g_fail_alloc_countdown = -1;
static bool g_misalign_next_alloc = false;

static void *g_reuse_capture_ptr = NULL;
static void *g_reuse_stashed_ptr = NULL;
static void *g_reuse_stashed_raw = NULL;
static size_t g_reuse_stashed_size = 0;

void (*test_cond_wait_enter_hook)(condition_variable_t *cp) = NULL;
static void (*g_create_hook)(void *wsp) = NULL;
static void (*g_wait_enter_hook)(thread_t *tp) = NULL;
static void (*g_free_hook)(void *ptr) = NULL;
static void (*g_post_free_hook)(void *ptr) = NULL;

static void *lbm_malloc_reserve(size_t size) {
	pthread_mutex_lock(&g_alloc_mtx);
	if (g_fail_alloc_countdown == 0) {
		g_fail_alloc_countdown = -1;
		pthread_mutex_unlock(&g_alloc_mtx);
		return NULL;
	}
	if (g_fail_alloc_countdown > 0) {
		g_fail_alloc_countdown--;
	}

	bool misalign = g_misalign_next_alloc;
	g_misalign_next_alloc = false;

	void *raw = NULL;
	void *p = NULL;
	if (!misalign && g_reuse_stashed_ptr != NULL && g_reuse_stashed_size == size) {
		p = g_reuse_stashed_ptr;
		raw = g_reuse_stashed_raw;
		g_reuse_stashed_ptr = NULL;
		g_reuse_stashed_raw = NULL;
		g_reuse_stashed_size = 0;
		memset(p, 0, size);
	} else {
		raw = calloc(1, size + (misalign ? 4U : 0U));
		assert(raw != NULL);
		p = misalign ? (void *)((uint8_t *)raw + 4U) : raw;
	}

	int slot = -1;
	for (int i = 0; i < MAX_TRACKED_ALLOCS; i++) {
		if (!g_allocs[i].in_use) {
			slot = i;
			break;
		}
	}
	assert(slot >= 0);
	g_allocs[slot].ptr = p;
	g_allocs[slot].raw_free_ptr = raw;
	g_allocs[slot].size = size;
	g_allocs[slot].in_use = true;
	g_allocs[slot].is_thread_mem = false;
	g_allocs[slot].tp = NULL;
	g_allocs[slot].ch_wait_returned = false;
	g_active_allocs++;
	pthread_mutex_unlock(&g_alloc_mtx);
	return p;
}

static void lbm_free(void *ptr) {
	if (!ptr) {
		return;
	}

	if (g_free_hook) {
		g_free_hook(ptr);
	}

	pthread_mutex_lock(&g_alloc_mtx);
	int slot = -1;
	for (int i = 0; i < MAX_TRACKED_ALLOCS; i++) {
		if (g_allocs[i].in_use && g_allocs[i].ptr == ptr) {
			slot = i;
			break;
		}
	}
	assert(slot >= 0 && "lbm_free called on untracked or already-freed pointer");

	if (g_allocs[slot].is_thread_mem) {
		thread_t *tp = g_allocs[slot].tp;
		assert(tp != NULL);
		assert(atomic_load(&tp->p_state) == CH_STATE_FINAL &&
			"w_mem freed before thread reached CH_STATE_FINAL");
		assert(g_allocs[slot].ch_wait_returned &&
			"w_mem freed before chThdWait() returned");
	}

	void *raw = g_allocs[slot].raw_free_ptr;
	size_t freed_size = g_allocs[slot].size;
	g_allocs[slot].in_use = false;
	g_active_allocs--;
	bool stashed = false;
	if (g_reuse_capture_ptr != NULL && g_reuse_capture_ptr == ptr) {
		g_reuse_capture_ptr = NULL;
		g_reuse_stashed_ptr = ptr;
		g_reuse_stashed_raw = raw;
		g_reuse_stashed_size = freed_size;
		stashed = true;
	}
	pthread_mutex_unlock(&g_alloc_mtx);

	if (!stashed) {
		free(raw);
	}

	if (g_post_free_hook) {
		g_post_free_hook(ptr);
	}
}

static _Thread_local thread_t *tls_self = NULL;
static thread_t g_main_thread = {
	.mtx = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
	.p_state = CH_STATE_CURRENT,
	.p_flags = 0,
	.p_name = "main",
	.fn = NULL,
	.arg = NULL,
};

static void *pthread_trampoline(void *raw) {
	thread_t *tp = (thread_t *)raw;
	tls_self = tp;

	tp->fn(tp->arg);

	/* Simulate ChibiOS chThdExit() running on tp's own stack / thread_t */
	usleep(200);
	assert(atomic_load(&tp->p_state) == CH_STATE_CURRENT);
	(void)atomic_load(&tp->p_flags);

	pthread_mutex_lock(&tp->mtx);
	atomic_store(&tp->p_state, CH_STATE_FINAL);
	pthread_cond_broadcast(&tp->cond);
	pthread_mutex_unlock(&tp->mtx);
	return NULL;
}

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, tfunc_t pf, void *arg) {
	(void)prio;
	assert(wsp != NULL);
	assert(((uintptr_t)wsp % sizeof(stkalign_t)) == 0U);
	assert(size >= THD_WORKING_AREA_SIZE(0));
	assert((size % sizeof(stkalign_t)) == 0U);

	if (g_create_hook) {
		g_create_hook(wsp);
	}

	pthread_mutex_lock(&g_alloc_mtx);
	int slot = -1;
	for (int i = 0; i < MAX_TRACKED_ALLOCS; i++) {
		if (g_allocs[i].in_use) {
			uintptr_t base = (uintptr_t)g_allocs[i].ptr;
			uintptr_t end = base + g_allocs[i].size;
			if ((uintptr_t)wsp >= base && (uintptr_t)wsp + size <= end) {
				slot = i;
				break;
			}
		}
	}
	assert(slot >= 0);
	g_allocs[slot].is_thread_mem = true;
	g_allocs[slot].tp = (thread_t *)wsp;
	g_allocs[slot].ch_wait_returned = false;
	pthread_mutex_unlock(&g_alloc_mtx);

	thread_t *tp = (thread_t *)wsp;
	pthread_mutex_init(&tp->mtx, NULL);
	pthread_cond_init(&tp->cond, NULL);
	atomic_store(&tp->p_state, CH_STATE_CURRENT);
	atomic_store(&tp->p_flags, 0U);
	tp->p_name = NULL;
	tp->fn = pf;
	tp->arg = arg;

	int rc = pthread_create(&tp->pt, NULL, pthread_trampoline, tp);
	assert(rc == 0);
	return tp;
}

thread_t *chThdGetSelfX(void) {
	return tls_self ? tls_self : &g_main_thread;
}

void chRegSetThreadName(const char *name) {
	chThdGetSelfX()->p_name = name;
}

void chThdTerminate(thread_t *tp) {
	atomic_fetch_or(&tp->p_flags, CH_FLAG_TERMINATE);
}

bool chThdTerminatedX(thread_t *tp) {
	return atomic_load(&tp->p_state) == CH_STATE_FINAL;
}

bool chThdShouldTerminateX(void) {
	return (atomic_load(&chThdGetSelfX()->p_flags) & CH_FLAG_TERMINATE) != 0U;
}

msg_t chThdWait(thread_t *tp) {
	assert(tp != NULL);
	assert(tp != chThdGetSelfX());

	if (g_wait_enter_hook) {
		g_wait_enter_hook(tp);
	}

	pthread_mutex_lock(&tp->mtx);
	while (atomic_load(&tp->p_state) != CH_STATE_FINAL) {
		pthread_cond_wait(&tp->cond, &tp->mtx);
	}
	pthread_mutex_unlock(&tp->mtx);

	int rc = pthread_join(tp->pt, NULL);
	assert(rc == 0);
	pthread_cond_destroy(&tp->cond);
	pthread_mutex_destroy(&tp->mtx);

	pthread_mutex_lock(&g_alloc_mtx);
	int slot = -1;
	for (int i = 0; i < MAX_TRACKED_ALLOCS; i++) {
		if (g_allocs[i].in_use && g_allocs[i].tp == tp) {
			slot = i;
			break;
		}
	}
	assert(slot >= 0);
	assert(g_allocs[slot].is_thread_mem);
	assert(!g_allocs[slot].ch_wait_returned && "chThdWait called twice on same thread");
	g_allocs[slot].ch_wait_returned = true;
	g_total_waits++;
	pthread_mutex_unlock(&g_alloc_mtx);

	return MSG_OK;
}

void chThdSleepMilliseconds(uint32_t ms) { usleep(ms * 1000U); }
void chThdSleepMicroseconds(uint32_t us) { usleep(us); }
void chThdSleep(systime_t ticks) { usleep(ticks * 100U); }
void chThdSetPriority(tprio_t prio) { (void)prio; }
systime_t chVTGetSystemTimeX(void) {
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	uint64_t ticks = (uint64_t)ts.tv_sec * CH_CFG_ST_FREQUENCY +
		(uint64_t)ts.tv_nsec / (1000000000ULL / CH_CFG_ST_FREQUENCY);
	return (systime_t)ticks;
}
void chSysLock(void) {}
void chSysUnlock(void) {}

/* Keep bounded shutdown timeout fast in host tests while exercising the real deadline path. */
#define LIB_SHUTDOWN_TIMEOUT_MS 200U

static bool (*g_lib_init_hook)(void *info_ptr) = NULL;
static bool test_invoke_lib_init(uint32_t addr, void *info_ptr) {
	(void)addr;
	return g_lib_init_hook ? g_lib_init_hook(info_ptr) : false;
}
#define LIB_CALL_INIT(addr, info) test_invoke_lib_init((addr), (info))

/* Include the real implementation under test (ignore 32-bit Thumb cast in ext_load/unload on 64-bit host). */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpointer-to-int-cast"
#pragma GCC diagnostic ignored "-Wint-to-pointer-cast"
#include "lispif_c_lib.c"
#pragma GCC diagnostic pop

void packet_init(void (*s)(unsigned char*, unsigned int), void (*p)(unsigned char*, unsigned int), PACKET_STATE_t *st) { (void)s; (void)p; (void)st; }
void packet_reset(PACKET_STATE_t *st) { (void)st; }
void packet_process_byte(uint8_t rx, PACKET_STATE_t *st) { (void)rx; (void)st; }
void packet_send_packet(unsigned char *d, unsigned int l, PACKET_STATE_t *st) { (void)d; (void)l; (void)st; }

/* Test workers and helpers */
static void quick_exit_worker(void *arg) {
	atomic_int *ran = (atomic_int *)arg;
	atomic_fetch_add(ran, 1);
}

static void loop_until_terminate_worker(void *arg) {
	atomic_int *started = (atomic_int *)arg;
	atomic_store(started, 1);
	while (!lib_should_terminate()) {
		usleep(500);
	}
}

typedef struct {
	lib_thread thd;
	atomic_int started;
	atomic_int stop_calls;
	pthread_mutex_t *hook_mtx;
	pthread_cond_t *hook_cond;
	bool *hook_entered;
	bool *hook_release;
} mock_lib_ctx;

static void mock_lib_stop(void *arg) {
	mock_lib_ctx *ctx = (mock_lib_ctx *)arg;
	atomic_fetch_add(&ctx->stop_calls, 1);
	if (ctx->hook_mtx) {
		pthread_mutex_lock(ctx->hook_mtx);
		if (ctx->hook_entered) {
			*ctx->hook_entered = true;
			pthread_cond_broadcast(ctx->hook_cond);
		}
		if (ctx->hook_release) {
			while (!*ctx->hook_release) {
				pthread_cond_wait(ctx->hook_cond, ctx->hook_mtx);
			}
		}
		pthread_mutex_unlock(ctx->hook_mtx);
	}
	lib_request_terminate(ctx->thd);
}

static void test_publish_lib_slot(int slot_idx, void (*stop_fun)(void *), void *arg,
		uint32_t base_addr, lib_slot_state_t state) {
	chMtxLock(&lib_thd_mutex);
	loaded_libs[slot_idx].stop_fun = stop_fun;
	loaded_libs[slot_idx].arg = arg;
	__atomic_store_n(&loaded_libs[slot_idx].base_addr, base_addr, __ATOMIC_RELEASE);
	__atomic_store_n(&lib_slot_state[slot_idx], (uint32_t)state, __ATOMIC_RELEASE);
	chCondBroadcast(&lib_thd_cv);
	chMtxUnlock(&lib_thd_mutex);
}

static void test_clear_lib_slot(int slot_idx) {
	chMtxLock(&lib_thd_mutex);
	__atomic_store_n(&lib_slot_state[slot_idx], (uint32_t)LIB_SLOT_FREE, __ATOMIC_RELEASE);
	__atomic_store_n(&loaded_libs[slot_idx].base_addr, 0, __ATOMIC_RELEASE);
	loaded_libs[slot_idx].stop_fun = NULL;
	loaded_libs[slot_idx].arg = NULL;
	chCondBroadcast(&lib_thd_cv);
	chMtxUnlock(&lib_thd_mutex);
}

static void test_natural_exit_and_reap(void) {
	atomic_int ran = 0;
	int waits_before = g_total_waits;

	lib_thread thd = lispif_spawn(quick_exit_worker, 1024, "quick", &ran);
	assert(thd != NULL);

	bool done = false;
	/* Wait until thread reaches CH_STATE_FINAL; w_mem and info must still be live until reaped. */
	for (int i = 0; i < 20000; i++) {
		pthread_mutex_lock(&g_alloc_mtx);
		int active = g_active_allocs;
		pthread_mutex_unlock(&g_alloc_mtx);
		assert(active == 2);
		chMtxLock(&lib_thd_mutex);
		done = lib_threads_head && chThdTerminatedX(lib_threads_head->thd);
		chMtxUnlock(&lib_thd_mutex);
		if (done) {
			break;
		}
		usleep(500);
	}
	assert(done && "Timed out waiting for quick_exit_worker");

	assert(atomic_load(&ran) == 1);
	assert(g_total_waits == waits_before);

	lispif_reap_lib_threads();

	assert(g_total_waits == waits_before + 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

static void test_spawn_reaps_and_exceeds_old_limit(void) {
	atomic_int ran = 0;
	int waits_before = g_total_waits;

	for (int i = 0; i < 25; i++) {
		lib_thread thd = lispif_spawn(quick_exit_worker, 1024, "seq", &ran);
		assert(thd != NULL);
		/* Let the worker finish before next spawn so spawn() reaps prior exited threads. */
		bool done = false;
		for (int j = 0; j < 20000; j++) {
			chMtxLock(&lib_thd_mutex);
			done = lib_threads_head && chThdTerminatedX(lib_threads_head->thd);
			chMtxUnlock(&lib_thd_mutex);
			if (done) {
				break;
			}
			usleep(500);
		}
		assert(done && "Timed out waiting for sequential worker");
	}

	lispif_reap_lib_threads();
	assert(atomic_load(&ran) == 25);
	assert(g_total_waits == waits_before + 25);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

static void test_request_terminate_and_stale_handle(void) {
	atomic_int started1 = 0;
	atomic_int started2 = 0;
	atomic_int ran = 0;

	/* Active thread terminated explicitly */
	lib_thread t1 = lispif_spawn(loop_until_terminate_worker, 1024, "loop1", &started1);
	assert(t1 != NULL);
	while (!atomic_load(&started1)) {
		usleep(200);
	}
	lib_request_terminate(t1);
	assert(g_active_allocs == 0);

	/* Second terminate on same handle and NULL must be safe no-ops */
	lib_request_terminate(t1);
	lib_request_terminate(NULL);

	/* Natural exit, reaped, then another live thread spawned: stale handle must not kill live thread */
	lib_thread t_short = lispif_spawn(quick_exit_worker, 1024, "short", &ran);
	assert(t_short != NULL);
	bool done = false;
	for (int i = 0; i < 20000; i++) {
		chMtxLock(&lib_thd_mutex);
		done = lib_threads_head && chThdTerminatedX(lib_threads_head->thd);
		chMtxUnlock(&lib_thd_mutex);
		if (done) {
			break;
		}
		usleep(500);
	}
	assert(done && "Timed out waiting for short worker");
	lispif_reap_lib_threads();
	assert(g_active_allocs == 0);

	lib_thread t2 = lispif_spawn(loop_until_terminate_worker, 1024, "loop2", &started2);
	assert(t2 != NULL);
	while (!atomic_load(&started2)) {
		usleep(200);
	}

	/* Stale handle t_short must NOT terminate t2 */
	lib_request_terminate(t_short);
	usleep(2000);
	chMtxLock(&lib_thd_mutex);
	assert(lib_threads_head != NULL && !chThdTerminatedX(lib_threads_head->thd));
	chMtxUnlock(&lib_thd_mutex);

	lib_request_terminate(t2);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

static void test_stop_lib_teardown(void) {
	atomic_int ran = 0;
	atomic_int unmanaged_started = 0;
	mock_lib_ctx ctx = { .thd = NULL, .started = 0, .stop_calls = 0 };

	ctx.thd = lispif_spawn(loop_until_terminate_worker, 1024, "lib", &ctx.started);
	assert(ctx.thd != NULL);
	while (!atomic_load(&ctx.started)) {
		usleep(200);
	}

	lib_thread unmanaged = lispif_spawn(loop_until_terminate_worker, 1024, "unmanaged", &unmanaged_started);
	assert(unmanaged != NULL);
	while (!atomic_load(&unmanaged_started)) {
		usleep(200);
	}

	lib_thread exited = lispif_spawn(quick_exit_worker, 1024, "exited", &ran);
	assert(exited != NULL);
	bool exited_done = false;
	for (int i = 0; i < 20000; i++) {
		chMtxLock(&lib_thd_mutex);
		for (lib_thd_info *c = lib_threads_head; c != NULL; c = c->next) {
			if (c->id == (uint32_t)(uintptr_t)exited && chThdTerminatedX(c->thd)) {
				exited_done = true;
			}
		}
		chMtxUnlock(&lib_thd_mutex);
		if (exited_done) {
			break;
		}
		usleep(500);
	}
	assert(exited_done && "Timed out waiting for exited worker");

	test_publish_lib_slot(0, mock_lib_stop, &ctx, 0x1234U, LIB_SLOT_LOADED);

	lispif_stop_lib();

	assert(atomic_load(&ctx.stop_calls) == 1);
	assert(loaded_libs[0].stop_fun == NULL);
	assert(atomic_load(&ran) == 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

static void test_alloc_failure_no_leak(void) {
	/* Fail the 2nd allocation (lib_thd_info) after stack allocation succeeds */
	g_fail_alloc_countdown = 1;
	atomic_int ran = 0;
	lib_thread thd = lispif_spawn(quick_exit_worker, 1024, "oom", &ran);
	assert(thd == NULL);
	assert(atomic_load(&ran) == 0);
	assert(g_active_allocs == 0);
}

static void *spawner_pthread(void *arg) {
	atomic_int *ran = (atomic_int *)arg;
	for (int i = 0; i < 12; i++) {
		lib_thread thd = lispif_spawn(quick_exit_worker, 1024, "conc", ran);
		assert(thd != NULL);
		usleep(200);
	}
	return NULL;
}

static void test_concurrent_spawn_and_reap(void) {
	atomic_int ran = 0;
	pthread_t p1, p2;
	assert(pthread_create(&p1, NULL, spawner_pthread, &ran) == 0);
	assert(pthread_create(&p2, NULL, spawner_pthread, &ran) == 0);

	for (int i = 0; i < 30; i++) {
		lispif_reap_lib_threads();
		usleep(200);
	}

	assert(pthread_join(p1, NULL) == 0);
	assert(pthread_join(p2, NULL) == 0);
	lispif_stop_lib();
	assert(atomic_load(&ran) == 24);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

/* Deterministic synchronization helpers and hooks for race/regression tests */
typedef struct {
	pthread_mutex_t mtx;
	pthread_cond_t cond;
	bool signaled;
} test_event_t;

static void event_init(test_event_t *ev) {
	pthread_mutex_init(&ev->mtx, NULL);
	pthread_cond_init(&ev->cond, NULL);
	ev->signaled = false;
}

static void event_destroy(test_event_t *ev) {
	pthread_cond_destroy(&ev->cond);
	pthread_mutex_destroy(&ev->mtx);
}

static void event_signal(test_event_t *ev) {
	pthread_mutex_lock(&ev->mtx);
	ev->signaled = true;
	pthread_cond_broadcast(&ev->cond);
	pthread_mutex_unlock(&ev->mtx);
}

static void event_wait(test_event_t *ev) {
	pthread_mutex_lock(&ev->mtx);
	while (!ev->signaled) {
		pthread_cond_wait(&ev->cond, &ev->mtx);
	}
	pthread_mutex_unlock(&ev->mtx);
}

static bool event_wait_timeout(test_event_t *ev, uint32_t timeout_ms) {
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	uint64_t add_ns = (uint64_t)timeout_ms * 1000000ULL;
	uint64_t total_ns = (uint64_t)ts.tv_nsec + add_ns;
	ts.tv_sec += (time_t)(total_ns / 1000000000ULL);
	ts.tv_nsec = (long)(total_ns % 1000000000ULL);
	pthread_mutex_lock(&ev->mtx);
	int rc = 0;
	while (!ev->signaled && rc == 0) {
		rc = pthread_cond_timedwait(&ev->cond, &ev->mtx, &ts);
	}
	bool ok = ev->signaled;
	pthread_mutex_unlock(&ev->mtx);
	return ok;
}

typedef struct {
	condition_variable_t *target_cv;
	test_event_t reached;
	atomic_bool armed;
} cond_wait_checkpoint_t;

static cond_wait_checkpoint_t *g_active_cond_chk = NULL;

static void cond_wait_checkpoint_hook(condition_variable_t *cp) {
	cond_wait_checkpoint_t *chk = g_active_cond_chk;
	if (chk && cp == chk->target_cv && atomic_exchange(&chk->armed, false)) {
		event_signal(&chk->reached);
	}
}

typedef struct {
	test_event_t entered;
	test_event_t release;
	atomic_int calls;
	void *target_ptr;
} hook_barrier_t;

static hook_barrier_t *g_active_barrier = NULL;

static void create_hook_barrier(void *wsp) {
	(void)wsp;
	hook_barrier_t *b = g_active_barrier;
	if (atomic_fetch_add(&b->calls, 1) == 0) {
		event_signal(&b->entered);
		event_wait(&b->release);
	}
}

static void wait_enter_hook_barrier(thread_t *tp) {
	(void)tp;
	hook_barrier_t *b = g_active_barrier;
	if (atomic_fetch_add(&b->calls, 1) == 0) {
		event_signal(&b->entered);
		event_wait(&b->release);
	}
}

static void free_hook_barrier(void *ptr) {
	hook_barrier_t *b = g_active_barrier;
	if (b->target_ptr == NULL || ptr == b->target_ptr) {
		if (atomic_fetch_add(&b->calls, 1) == 0) {
			event_signal(&b->entered);
			event_wait(&b->release);
		}
	}
}

static void wait_until_thread_final(lib_thread handle) {
	uint32_t id = (uint32_t)(uintptr_t)handle;
	for (int i = 0; i < 20000; i++) {
		bool done = false;
		chMtxLock(&lib_thd_mutex);
		lib_thd_info *info = find_thread_by_id_locked(id);
		if (info && info->thd && chThdTerminatedX(info->thd)) {
			done = true;
		}
		chMtxUnlock(&lib_thd_mutex);
		if (done) {
			return;
		}
		usleep(500);
	}
	assert(!"Timed out waiting for thread to reach CH_STATE_FINAL");
}

typedef struct {
	lib_thread handle;
	atomic_int returned;
} terminate_arg_t;

static void *terminate_pthread(void *raw) {
	terminate_arg_t *arg = (terminate_arg_t *)raw;
	lib_request_terminate(arg->handle);
	atomic_store(&arg->returned, 1);
	return NULL;
}

static void *reap_pthread(void *raw) {
	(void)raw;
	lispif_reap_lib_threads();
	return NULL;
}

static void *stop_lib_pthread(void *raw) {
	atomic_int *done = (atomic_int *)raw;
	lispif_stop_lib();
	atomic_store(done, 1);
	return NULL;
}

static void *unload_lib_pthread(void *raw) {
	lbm_value *val = (lbm_value *)raw;
	lbm_value r = ext_unload_native_lib(val, 1);
	assert(r == lbm_enc_sym(SYM_TRUE));
	return NULL;
}

static void test_concurrent_terminate_and_reap_sync(void) {
	/* Case A: second lib_request_terminate() blocks while first caller reaps */
	atomic_int started = 0;
	int waits_before = g_total_waits;
	lib_thread t = lispif_spawn(loop_until_terminate_worker, 1024, "conc_term", &started);
	assert(t != NULL);
	while (!atomic_load(&started)) {
		usleep(200);
	}

	hook_barrier_t b;
	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	b.target_ptr = NULL;
	g_active_barrier = &b;
	g_wait_enter_hook = wait_enter_hook_barrier;

	terminate_arg_t a1 = { .handle = t, .returned = 0 };
	terminate_arg_t a2 = { .handle = t, .returned = 0 };
	pthread_t p1, p2;
	assert(pthread_create(&p1, NULL, terminate_pthread, &a1) == 0);
	event_wait(&b.entered);

	cond_wait_checkpoint_t chk = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk.reached);
	g_active_cond_chk = &chk;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	assert(pthread_create(&p2, NULL, terminate_pthread, &a2) == 0);
	assert(event_wait_timeout(&chk.reached, 2000) &&
		"Second terminate caller did not reach LIB_THD_REAPING condition wait");
	assert(atomic_load(&a2.returned) == 0 &&
		"Second terminate caller must wait for in-progress LIB_THD_REAPING");

	event_signal(&b.release);
	assert(pthread_join(p1, NULL) == 0);
	assert(pthread_join(p2, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	event_destroy(&chk.reached);
	g_wait_enter_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&b.entered);
	event_destroy(&b.release);

	assert(atomic_load(&a1.returned) == 1);
	assert(atomic_load(&a2.returned) == 1);
	assert(g_total_waits == waits_before + 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);

	/* Case B: lib_request_terminate() blocks while detached reaper is in chThdWait */
	atomic_int ran = 0;
	waits_before = g_total_waits;
	lib_thread t_exit = lispif_spawn(quick_exit_worker, 1024, "reap_race", &ran);
	assert(t_exit != NULL);
	wait_until_thread_final(t_exit);

	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	g_active_barrier = &b;
	g_wait_enter_hook = wait_enter_hook_barrier;

	pthread_t reaper;
	assert(pthread_create(&reaper, NULL, reap_pthread, NULL) == 0);
	event_wait(&b.entered);

	cond_wait_checkpoint_t chk_reap = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk_reap.reached);
	g_active_cond_chk = &chk_reap;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	terminate_arg_t term = { .handle = t_exit, .returned = 0 };
	assert(pthread_create(&p2, NULL, terminate_pthread, &term) == 0);
	assert(event_wait_timeout(&chk_reap.reached, 2000) &&
		"lib_request_terminate did not reach detached-reap condition wait");
	assert(atomic_load(&term.returned) == 0 &&
		"lib_request_terminate must block until detached reap completes");

	event_signal(&b.release);
	assert(pthread_join(reaper, NULL) == 0);
	assert(pthread_join(p2, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	event_destroy(&chk_reap.reached);
	g_wait_enter_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&b.entered);
	event_destroy(&b.release);

	assert(g_total_waits == waits_before + 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

static void *spawn_single_pthread(void *raw) {
	lib_thread *out = (lib_thread *)raw;
	static atomic_int dummy_ran = 0;
	*out = lispif_spawn(quick_exit_worker, 1024, "in_flight", &dummy_ran);
	return NULL;
}

static void test_shutdown_during_spawn_and_reap(void) {
	/* Subtest 1: shutdown begins while lispif_spawn is inside chThdCreateStatic */
	hook_barrier_t b;
	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	b.target_ptr = NULL;
	g_active_barrier = &b;
	g_create_hook = create_hook_barrier;

	lib_thread spawned = NULL;
	pthread_t spawner, stopper;
	atomic_int stop_done = 0;

	assert(pthread_create(&spawner, NULL, spawn_single_pthread, &spawned) == 0);
	event_wait(&b.entered);

	cond_wait_checkpoint_t chk1 = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk1.reached);
	g_active_cond_chk = &chk1;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	assert(pthread_create(&stopper, NULL, stop_lib_pthread, &stop_done) == 0);
	assert(event_wait_timeout(&chk1.reached, 2000) &&
		"lispif_stop_lib did not reach in-flight spawn condition wait");
	chMtxLock(&lib_thd_mutex);
	bool gate_closed1 = lib_shutting_down;
	chMtxUnlock(&lib_thd_mutex);
	assert(gate_closed1 && "Shutdown gate must be closed while waiting on spawn");
	assert(atomic_load(&stop_done) == 0 &&
		"lispif_stop_lib must wait for in-flight lispif_spawn to finish");

	/* New spawn after shutdown gate closes must be rejected immediately */
	atomic_int extra_ran = 0;
	assert(lispif_spawn(quick_exit_worker, 1024, "after_gate", &extra_ran) == NULL);
	assert(atomic_load(&extra_ran) == 0);

	event_signal(&b.release);
	assert(pthread_join(spawner, NULL) == 0);
	assert(pthread_join(stopper, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	event_destroy(&chk1.reached);
	g_create_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&b.entered);
	event_destroy(&b.release);

	assert(spawned != NULL);
	assert(atomic_load(&stop_done) == 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();

	/* Subtest 2: shutdown begins while detached reaper is inside lbm_free(target) */
	atomic_int ran = 0;
	lib_thread t_exit = lispif_spawn(quick_exit_worker, 1024, "reap_stop", &ran);
	assert(t_exit != NULL);
	wait_until_thread_final(t_exit);

	lib_thd_info *target_info = NULL;
	chMtxLock(&lib_thd_mutex);
	target_info = find_thread_by_id_locked((uint32_t)(uintptr_t)t_exit);
	chMtxUnlock(&lib_thd_mutex);
	assert(target_info != NULL);

	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	b.target_ptr = target_info;
	g_active_barrier = &b;
	g_free_hook = free_hook_barrier;

	atomic_store(&stop_done, 0);
	pthread_t reaper;
	assert(pthread_create(&reaper, NULL, reap_pthread, NULL) == 0);
	event_wait(&b.entered);

	cond_wait_checkpoint_t chk2 = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk2.reached);
	g_active_cond_chk = &chk2;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	assert(pthread_create(&stopper, NULL, stop_lib_pthread, &stop_done) == 0);
	assert(event_wait_timeout(&chk2.reached, 2000) &&
		"lispif_stop_lib did not reach detached-reap condition wait");
	assert(atomic_load(&stop_done) == 0 &&
		"lispif_stop_lib must wait for final lbm_free(info) in detached reap");

	event_signal(&b.release);
	assert(pthread_join(reaper, NULL) == 0);
	assert(pthread_join(stopper, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	event_destroy(&chk2.reached);
	g_free_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&b.entered);
	event_destroy(&b.release);

	assert(atomic_load(&stop_done) == 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

static void test_concurrent_unload_and_stop_lib(void) {
	static uint8_t fake_code[16] = {0};
	lbm_array_header_t hdr = {
		.size = sizeof(fake_code),
		.data = (lbm_uint *)fake_code,
	};
	g_stub_array_arg = &hdr;

	pthread_mutex_t hmtx = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t hcond = PTHREAD_COND_INITIALIZER;
	bool entered = false;
	bool release = false;

	mock_lib_ctx ctx = {
		.thd = NULL,
		.started = 0,
		.stop_calls = 0,
		.hook_mtx = &hmtx,
		.hook_cond = &hcond,
		.hook_entered = &entered,
		.hook_release = &release,
	};

	ctx.thd = lispif_spawn(loop_until_terminate_worker, 1024, "unload_race", &ctx.started);
	assert(ctx.thd != NULL);
	while (!atomic_load(&ctx.started)) {
		usleep(200);
	}

	test_publish_lib_slot(0, mock_lib_stop, &ctx, (uint32_t)(uintptr_t)fake_code, LIB_SLOT_LOADED);

	pthread_t unloader, stopper;
	atomic_int stop_done = 0;
	lbm_value arr_val = g_stub_array_val;

	assert(pthread_create(&unloader, NULL, unload_lib_pthread, &arr_val) == 0);

	pthread_mutex_lock(&hmtx);
	while (!entered) {
		pthread_cond_wait(&hcond, &hmtx);
	}
	pthread_mutex_unlock(&hmtx);

	cond_wait_checkpoint_t chk_unload = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk_unload.reached);
	g_active_cond_chk = &chk_unload;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	assert(pthread_create(&stopper, NULL, stop_lib_pthread, &stop_done) == 0);
	assert(event_wait_timeout(&chk_unload.reached, 2000) &&
		"lispif_stop_lib did not reach LIB_SLOT_STOPPING condition wait");
	assert(atomic_load(&stop_done) == 0 &&
		"lispif_stop_lib must wait while LIB_SLOT_STOPPING is active");

	pthread_mutex_lock(&hmtx);
	release = true;
	pthread_cond_broadcast(&hcond);
	pthread_mutex_unlock(&hmtx);

	assert(pthread_join(unloader, NULL) == 0);
	assert(pthread_join(stopper, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	event_destroy(&chk_unload.reached);
	pthread_cond_destroy(&hcond);
	pthread_mutex_destroy(&hmtx);
	g_stub_array_arg = NULL;

	assert(atomic_load(&ctx.stop_calls) == 1);
	assert(atomic_load(&stop_done) == 1);
	assert(__atomic_load_n(&lib_slot_state[0], __ATOMIC_ACQUIRE) == LIB_SLOT_FREE);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

typedef struct {
	atomic_int started;
	atomic_int child_ran;
	atomic_int child_spawn_failed;
	atomic_int done;
} nested_spawn_ctx_t;

static void parent_spawn_on_shutdown_worker(void *raw) {
	nested_spawn_ctx_t *c = (nested_spawn_ctx_t *)raw;
	atomic_store(&c->started, 1);
	while (!lib_should_terminate()) {
		usleep(200);
	}
	lib_thread child = lispif_spawn(quick_exit_worker, 1024, "child", &c->child_ran);
	atomic_store(&c->child_spawn_failed, child == NULL ? 1 : 0);
	atomic_store(&c->done, 1);
}

static void test_worker_spawn_rejected_during_shutdown(void) {
	nested_spawn_ctx_t c = { .started = 0, .child_ran = 0, .child_spawn_failed = 0, .done = 0 };
	lib_thread p = lispif_spawn(parent_spawn_on_shutdown_worker, 1024, "parent_sd", &c);
	assert(p != NULL);
	while (!atomic_load(&c.started)) {
		usleep(200);
	}

	lispif_stop_lib();

	assert(atomic_load(&c.done) == 1);
	assert(atomic_load(&c.child_spawn_failed) == 1);
	assert(atomic_load(&c.child_ran) == 0);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

typedef struct {
	test_event_t handle_ready;
	_Atomic lib_thread self_handle;
	atomic_int observed_terminate;
} self_term_ctx_t;

static void self_terminate_worker(void *raw) {
	self_term_ctx_t *c = (self_term_ctx_t *)raw;
	event_wait(&c->handle_ready);
	lib_thread h = atomic_load(&c->self_handle);
	lib_request_terminate(h);
	if (lib_should_terminate()) {
		atomic_store(&c->observed_terminate, 1);
	}
}

static void test_self_termination_and_reap(void) {
	self_term_ctx_t c;
	event_init(&c.handle_ready);
	atomic_store(&c.self_handle, NULL);
	atomic_store(&c.observed_terminate, 0);

	lib_thread t = lispif_spawn(self_terminate_worker, 1024, "self_term", &c);
	assert(t != NULL);
	atomic_store(&c.self_handle, t);
	event_signal(&c.handle_ready);

	wait_until_thread_final(t);
	assert(atomic_load(&c.observed_terminate) == 1);
	assert(g_active_allocs == 2);

	lispif_reap_lib_threads();
	event_destroy(&c.handle_ready);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

static void test_thread_id_exhaustion(void) {
	atomic_int ran = 0;
	chMtxLock(&lib_thd_mutex);
	uint32_t saved_next_id = lib_next_thread_id;
	bool saved_exhausted = lib_id_exhausted;
	lib_next_thread_id = UINT32_MAX;
	lib_id_exhausted = false;
	chMtxUnlock(&lib_thd_mutex);

	lib_thread last = lispif_spawn(quick_exit_worker, 1024, "last_id", &ran);
	assert((uint32_t)(uintptr_t)last == UINT32_MAX);
	wait_until_thread_final(last);
	lispif_reap_lib_threads();
	assert(atomic_load(&ran) == 1);

	lib_thread rejected = lispif_spawn(quick_exit_worker, 1024, "wrap_fail", &ran);
	assert(rejected == NULL);
	assert(atomic_load(&ran) == 1);
	assert(g_active_allocs == 0);

	chMtxLock(&lib_thd_mutex);
	lib_next_thread_id = saved_next_id;
	lib_id_exhausted = saved_exhausted;
	chMtxUnlock(&lib_thd_mutex);
}

static void test_stack_validation_and_alignment(void) {
	atomic_int ran = 0;
	assert(lispif_spawn(quick_exit_worker, 0, "zero", &ran) == NULL);
	assert(lispif_spawn(quick_exit_worker, THD_WORKING_AREA_SIZE(0) - 1U, "tiny", &ran) == NULL);
	assert(lispif_spawn(quick_exit_worker, SIZE_MAX, "ovf", &ran) == NULL);
	assert(atomic_load(&ran) == 0);
	assert(g_active_allocs == 0);

	/* Verify 4-byte misaligned heap block aligns cleanly to stkalign_t without leaking raw w_mem */
	g_misalign_next_alloc = true;
	lib_thread t = lispif_spawn(quick_exit_worker, THD_WORKING_AREA_SIZE(64), "align", &ran);
	assert(t != NULL);
	wait_until_thread_final(t);
	lispif_reap_lib_threads();
	assert(atomic_load(&ran) == 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

typedef struct {
	lib_thread stale_handle;
	thread_t *expected_tp;
	test_event_t about_to_terminate;
	atomic_int addr_matched;
	atomic_int terminate_returned;
	atomic_int falsely_terminated;
} aba_worker_ctx_t;

static void aba_reuse_worker(void *raw) {
	aba_worker_ctx_t *c = (aba_worker_ctx_t *)raw;
	if (chThdGetSelfX() == c->expected_tp) {
		atomic_store(&c->addr_matched, 1);
	}
	event_signal(&c->about_to_terminate);

	/*
	 * Call lib_request_terminate() on the stale handle whose lib_thd_info is
	 * still in lib_threads_head (LIB_THD_CLEANING). Because target->thd was
	 * cleared before w_mem was freed, this must wait for reaping to finish
	 * and must NOT self-terminate this new thread at the reused thread_t address.
	 */
	lib_request_terminate(c->stale_handle);
	if (lib_should_terminate()) {
		atomic_store(&c->falsely_terminated, 1);
	}
	atomic_store(&c->terminate_returned, 1);

	while (!lib_should_terminate()) {
		usleep(500);
	}
}

static void test_aba_working_area_reuse(void) {
	atomic_int ran = 0;
	lib_thread h1 = lispif_spawn(quick_exit_worker, 1024, "aba_old", &ran);
	assert(h1 != NULL);
	wait_until_thread_final(h1);

	void *old_w_mem = NULL;
	thread_t *old_tp = NULL;
	lib_thd_info *old_info = NULL;
	chMtxLock(&lib_thd_mutex);
	old_info = find_thread_by_id_locked((uint32_t)(uintptr_t)h1);
	assert(old_info != NULL);
	old_w_mem = old_info->w_mem;
	old_tp = old_info->thd;
	chMtxUnlock(&lib_thd_mutex);
	assert(old_w_mem != NULL && old_tp != NULL);

	hook_barrier_t b;
	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	b.target_ptr = old_w_mem;
	g_active_barrier = &b;

	pthread_mutex_lock(&g_alloc_mtx);
	g_reuse_capture_ptr = old_w_mem;
	pthread_mutex_unlock(&g_alloc_mtx);
	g_post_free_hook = free_hook_barrier;

	pthread_t reaper;
	assert(pthread_create(&reaper, NULL, reap_pthread, NULL) == 0);
	event_wait(&b.entered);

	/*
	 * Reaper has completed chThdWait(), cleared old_info->thd, and freed/stashed
	 * old_w_mem, while old_info is still linked in lib_threads_head.
	 */
	chMtxLock(&lib_thd_mutex);
	lib_thd_info *still_linked = find_thread_by_id_locked((uint32_t)(uintptr_t)h1);
	assert(still_linked == old_info);
	assert(still_linked->thd == NULL);
	assert(still_linked->state == LIB_THD_CLEANING);
	chMtxUnlock(&lib_thd_mutex);

	aba_worker_ctx_t aba_ctx;
	event_init(&aba_ctx.about_to_terminate);
	aba_ctx.stale_handle = h1;
	aba_ctx.expected_tp = old_tp;
	atomic_store(&aba_ctx.addr_matched, 0);
	atomic_store(&aba_ctx.terminate_returned, 0);
	atomic_store(&aba_ctx.falsely_terminated, 0);

	cond_wait_checkpoint_t chk_aba = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk_aba.reached);
	g_active_cond_chk = &chk_aba;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	/* Spawn T2: deterministic allocator returns the exact old_w_mem address. */
	lib_thread h2 = lispif_spawn(aba_reuse_worker, 1024, "aba_new", &aba_ctx);
	assert(h2 != NULL && h2 != h1);

	event_wait(&aba_ctx.about_to_terminate);
	assert(atomic_load(&aba_ctx.addr_matched) == 1 &&
		"Deterministic allocator must reuse the exact freed thread_t address");

	/* T2 must block waiting for h1's reap rather than self-terminating early. */
	assert(event_wait_timeout(&chk_aba.reached, 2000) &&
		"Reused thread did not reach condition wait for stale entry reap");
	assert(atomic_load(&aba_ctx.terminate_returned) == 0 &&
		"New thread at reused address must wait for stale entry reap, not self-terminate");
	assert((atomic_load(&old_tp->p_flags) & CH_FLAG_TERMINATE) == 0 &&
		"New thread at reused address must not have CH_FLAG_TERMINATE set");

	event_signal(&b.release);
	assert(pthread_join(reaper, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	event_destroy(&chk_aba.reached);
	g_post_free_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&b.entered);
	event_destroy(&b.release);

	for (int i = 0; i < 2000 && !atomic_load(&aba_ctx.terminate_returned); i++) {
		usleep(500);
	}
	assert(atomic_load(&aba_ctx.terminate_returned) == 1);
	assert(atomic_load(&aba_ctx.falsely_terminated) == 0 &&
		"Reused thread must not be terminated by stale handle lookup");

	/* Explicitly terminate and reap T2; verifies stashed block is cleanly freed. */
	lib_request_terminate(h2);
	event_destroy(&aba_ctx.about_to_terminate);

	pthread_mutex_lock(&g_alloc_mtx);
	assert(g_reuse_stashed_ptr == NULL);
	assert(g_reuse_capture_ptr == NULL);
	pthread_mutex_unlock(&g_alloc_mtx);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

typedef struct {
	uint32_t target_addr;
	void *expected_arg;
	atomic_int stop;
	atomic_int iterations;
	test_event_t ready;
} isr_reader_ctx_t;

static void *isr_get_arg_reader_pthread(void *raw) {
	isr_reader_ctx_t *c = (isr_reader_ctx_t *)raw;
	test_in_isr = true;

	/* First lookup confirms nonblocking ISR access works even while lib_thd_mutex is held. */
	void **p = lib_get_arg(c->target_addr);
	assert(p != NULL && *p == c->expected_arg);
	assert(lib_get_arg(0U) == NULL);
	assert(lib_get_arg(0xDEADBEEFU) == NULL);
	event_signal(&c->ready);

	while (!atomic_load(&c->stop)) {
		void **slot_arg = lib_get_arg(c->target_addr);
		assert(slot_arg != NULL && *slot_arg == c->expected_arg);
		assert(lib_get_arg(0U) == NULL);
		atomic_fetch_add(&c->iterations, 1);
	}

	test_in_isr = false;
	return NULL;
}

static void test_lib_get_arg_isr_safe(void) {
	int dummy_state = 42;
	const uint32_t addr0 = 0x20010000U;
	const uint32_t addr1 = 0x20020000U;

	test_publish_lib_slot(0, NULL, &dummy_state, addr0, LIB_SLOT_LOADED);

	/* Direct ISR-context check: any chMtxLock/Unlock would abort via test_in_isr. */
	test_in_isr = true;
	void **found = lib_get_arg(addr0);
	assert(found != NULL && *found == &dummy_state);
	assert(lib_get_arg(0U) == NULL);
	assert(lib_get_arg(addr1) == NULL);
	test_in_isr = false;

	/* Hold lib_thd_mutex on main thread while ISR reader thread calls lib_get_arg(). */
	isr_reader_ctx_t ctx = {
		.target_addr = addr0,
		.expected_arg = &dummy_state,
		.stop = 0,
		.iterations = 0,
	};
	event_init(&ctx.ready);

	chMtxLock(&lib_thd_mutex);
	pthread_t isr_thr;
	assert(pthread_create(&isr_thr, NULL, isr_get_arg_reader_pthread, &ctx) == 0);
	/* Must complete without deadlocking against held lib_thd_mutex. */
	event_wait(&ctx.ready);
	chMtxUnlock(&lib_thd_mutex);

	/* Concurrently churn a sibling slot under TSan while ISR reader scans all slots. */
	int other_state = 99;
	for (int i = 0; i < 100; i++) {
		test_publish_lib_slot(1, NULL, &other_state, addr1, LIB_SLOT_LOADING);
		chMtxLock(&lib_thd_mutex);
		__atomic_store_n(&lib_slot_state[1], (uint32_t)LIB_SLOT_LOADED, __ATOMIC_RELEASE);
		chMtxUnlock(&lib_thd_mutex);
		chMtxLock(&lib_thd_mutex);
		__atomic_store_n(&lib_slot_state[1], (uint32_t)LIB_SLOT_STOPPING, __ATOMIC_RELEASE);
		chMtxUnlock(&lib_thd_mutex);
		test_clear_lib_slot(1);
	}

	atomic_store(&ctx.stop, 1);
	assert(pthread_join(isr_thr, NULL) == 0);
	assert(atomic_load(&ctx.iterations) > 0);
	event_destroy(&ctx.ready);

	test_clear_lib_slot(0);
	assert(lib_get_arg(addr0) == NULL);
	assert(g_active_allocs == 0);
}

typedef struct {
	test_event_t entered;
	test_event_t release;
	void *alloc_ptr;
} stuck_init_ctx_t;

static void *stuck_init_pthread(void *raw) {
	stuck_init_ctx_t *c = (stuck_init_ctx_t *)raw;
	c->alloc_ptr = lbm_malloc_reserve(64);
	assert(c->alloc_ptr != NULL);

	test_publish_lib_slot(0, NULL, c->alloc_ptr, 0x30001000U, LIB_SLOT_LOADING);
	event_signal(&c->entered);

	/* Stay stuck in LIB_SLOT_LOADING until released after shutdown timeout. */
	event_wait(&c->release);

	/* Simulate failed init unwinding cleanly after unblocking. */
	test_clear_lib_slot(0);
	lbm_free(c->alloc_ptr);
	c->alloc_ptr = NULL;
	return NULL;
}

static void noop_stop_cb(void *arg) {
	atomic_int *calls = (atomic_int *)arg;
	atomic_fetch_add(calls, 1);
}

static void test_bounded_shutdown_timeout_stuck_init(void) {
	stuck_init_ctx_t stuck = { .alloc_ptr = NULL };
	event_init(&stuck.entered);
	event_init(&stuck.release);

	pthread_t loader;
	assert(pthread_create(&loader, NULL, stuck_init_pthread, &stuck) == 0);
	event_wait(&stuck.entered);

	/* Also load a healthy library in slot 1 to confirm it is still stopped cleanly. */
	atomic_int healthy_stop_calls = 0;
	test_publish_lib_slot(1, noop_stop_cb, &healthy_stop_calls, 0x30002000U, LIB_SLOT_LOADED);

	systime_t t0 = chVTGetSystemTimeX();
	lispif_stop_lib();
	systime_t elapsed_ticks = chVTTimeElapsedSinceX(t0);

	/* Must wait for the bounded deadline and return rather than hanging indefinitely. */
	assert(elapsed_ticks >= MS2ST(LIB_SHUTDOWN_TIMEOUT_MS) - MS2ST(25U));
	assert(elapsed_ticks < MS2ST(LIB_SHUTDOWN_TIMEOUT_MS + 2000U));

	/* Healthy slot must have been stopped; stuck slot and its allocation must remain intact. */
	assert(atomic_load(&healthy_stop_calls) == 1);
	assert(__atomic_load_n(&lib_slot_state[1], __ATOMIC_ACQUIRE) == LIB_SLOT_FREE);
	assert(__atomic_load_n(&lib_slot_state[0], __ATOMIC_ACQUIRE) == LIB_SLOT_LOADING);
	pthread_mutex_lock(&g_alloc_mtx);
	int active_after_timeout = g_active_allocs;
	pthread_mutex_unlock(&g_alloc_mtx);
	assert(active_after_timeout == 1 &&
		"lispif_stop_lib timeout must not forcibly free stuck library allocations");

	/* Unblock stuck init and verify clean recovery. */
	event_signal(&stuck.release);
	assert(pthread_join(loader, NULL) == 0);
	event_destroy(&stuck.entered);
	event_destroy(&stuck.release);

	assert(__atomic_load_n(&lib_slot_state[0], __ATOMIC_ACQUIRE) == LIB_SLOT_FREE);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

typedef struct {
	atomic_int stop_calls;
	atomic_int spawning_at_stop;
	atomic_int threads_present_at_stop;
} drain_order_ctx_t;

static void drain_order_stop_cb(void *arg) {
	drain_order_ctx_t *c = (drain_order_ctx_t *)arg;
	chMtxLock(&lib_thd_mutex);
	uint32_t spawning = lib_spawning_count;
	bool has_threads = (lib_threads_head != NULL);
	chMtxUnlock(&lib_thd_mutex);

	atomic_store(&c->spawning_at_stop, (int)spawning);
	atomic_store(&c->threads_present_at_stop, has_threads ? 1 : 0);
	atomic_fetch_add(&c->stop_calls, 1);
}

typedef struct {
	lib_thread *out;
	atomic_int *started;
} spawn_loop_args_t;

static void *spawn_loop_worker_pthread(void *raw) {
	spawn_loop_args_t *args = (spawn_loop_args_t *)raw;
	*args->out = lispif_spawn(loop_until_terminate_worker, 1024, "admitted", args->started);
	return NULL;
}

static void test_stop_lib_drains_spawn_before_stop_callback(void) {
	drain_order_ctx_t stop_ctx = {
		.stop_calls = 0,
		.spawning_at_stop = -1,
		.threads_present_at_stop = 0,
	};
	test_publish_lib_slot(0, drain_order_stop_cb, &stop_ctx, 0x40001000U, LIB_SLOT_LOADED);

	hook_barrier_t b;
	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	b.target_ptr = NULL;
	g_active_barrier = &b;
	g_create_hook = create_hook_barrier;

	lib_thread spawned = NULL;
	atomic_int worker_started = 0;
	spawn_loop_args_t spawn_args = { .out = &spawned, .started = &worker_started };

	pthread_t spawner, stopper;
	atomic_int stop_done = 0;

	/* Hold an admitted spawn past the shutdown gate (lib_spawning_count == 1). */
	assert(pthread_create(&spawner, NULL, spawn_loop_worker_pthread, &spawn_args) == 0);
	event_wait(&b.entered);

	assert(pthread_create(&stopper, NULL, stop_lib_pthread, &stop_done) == 0);

	/* Wait until lispif_stop_lib() closes the shutdown gate. */
	bool gate_closed = false;
	for (int i = 0; i < 2000; i++) {
		chMtxLock(&lib_thd_mutex);
		gate_closed = lib_shutting_down;
		chMtxUnlock(&lib_thd_mutex);
		if (gate_closed) {
			break;
		}
		usleep(200);
	}
	assert(gate_closed);

	/* Stop callback MUST NOT run while the admitted spawn is still in flight. */
	usleep(10000);
	assert(atomic_load(&stop_ctx.stop_calls) == 0 &&
		"Library stop callback must not run before admitted spawns finish");
	assert(atomic_load(&stop_done) == 0);

	/* Release the admitted spawn; stop callback must then run with lib_spawning_count == 0. */
	event_signal(&b.release);
	assert(pthread_join(spawner, NULL) == 0);
	assert(pthread_join(stopper, NULL) == 0);
	g_create_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&b.entered);
	event_destroy(&b.release);

	assert(spawned != NULL);
	assert(atomic_load(&stop_done) == 1);
	assert(atomic_load(&stop_ctx.stop_calls) == 1);
	assert(atomic_load(&stop_ctx.spawning_at_stop) == 0 &&
		"lib_spawning_count must be 0 when library stop callback runs");
	assert(atomic_load(&stop_ctx.threads_present_at_stop) == 1 &&
		"Admitted spawn must be published before library stop callback runs");
	assert(__atomic_load_n(&lib_slot_state[0], __ATOMIC_ACQUIRE) == LIB_SLOT_FREE);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
	lispif_start_lib();
}

typedef struct {
	char ext_name[40];
} fake_ext_lib_image_t;

typedef struct {
	void *res;
	lib_thread worker;
	atomic_int worker_started;
} partial_init_state_t;

static atomic_int g_partial_stop_calls = 0;

static void partial_init_stop_fn(void *arg) {
	atomic_fetch_add(&g_partial_stop_calls, 1);
	if (arg) {
		partial_init_state_t *st = (partial_init_state_t *)arg;
		if (st->worker) {
			lib_request_terminate(st->worker);
		}
		if (st->res) {
			lbm_free(st->res);
		}
		lbm_free(st);
	}
}

static lbm_value partial_mock_ext(lbm_value *args, lbm_uint argn) {
	(void)args;
	(void)argn;
	return ENC_SYM_TRUE;
}

static fake_ext_lib_image_t *g_active_img = NULL;

static bool init_fail_after_setup(void *raw_info) {
	lib_info *info = (lib_info *)raw_info;
	partial_init_state_t *st = lbm_malloc_reserve(sizeof(partial_init_state_t));
	assert(st != NULL);
	st->res = lbm_malloc_reserve(32);
	assert(st->res != NULL);
	atomic_store(&st->worker_started, 0);
	st->worker = lispif_spawn(loop_until_terminate_worker, 1024, "fail_init_w", &st->worker_started);
	assert(st->worker != NULL);
	while (!atomic_load(&st->worker_started)) {
		usleep(200);
	}

	assert(lib_add_extension(g_active_img->ext_name, partial_mock_ext));
	info->arg = st;
	info->stop_fun = partial_init_stop_fn;
	return false; /* Later setup step fails after acquiring resources and stop_fun */
}

static bool init_fail_invalid_stop(void *raw_info) {
	lib_info *info = (lib_info *)raw_info;
	assert(lib_add_extension(g_active_img->ext_name, partial_mock_ext));
	info->stop_fun = partial_init_stop_fn;
	atomic_store(&g_force_invalid_stop, true);
	return true;
}

static void test_failed_init_runs_cleanup_and_clears_extensions(void) {
	test_reset_extensions();
	fake_ext_lib_image_t img = { .ext_name = "ext-partial-init" };
	lbm_array_header_t hdr = {
		.size = sizeof(img),
		.data = (lbm_uint *)&img,
	};
	g_stub_array_arg = &hdr;
	g_active_img = &img;
	atomic_store(&g_partial_stop_calls, 0);
	g_lib_init_hook = init_fail_after_setup;

	lbm_value arg_val = g_stub_array_val;
	lbm_value r = ext_load_native_lib(&arg_val, 1);
	assert(r == lbm_enc_sym(SYM_EERROR));
	assert(atomic_load(&g_partial_stop_calls) == 1 &&
		"Failed initializer with valid stop_fun must execute cleanup callback");
	assert(__atomic_load_n(&lib_slot_state[0], __ATOMIC_ACQUIRE) == LIB_SLOT_FREE);
	assert(__atomic_load_n(&loaded_libs[0].base_addr, __ATOMIC_ACQUIRE) == 0);
	assert(extension_table[0].fptr == lbm_extensions_default &&
		extension_table[0].name == NULL &&
		"Failed initializer must clear registered extensions before releasing slot");
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);

	/* Invalid stop_fun must be rejected without invoking it, still clearing extensions/slot */
	test_reset_extensions();
	atomic_store(&g_partial_stop_calls, 0);
	g_lib_init_hook = init_fail_invalid_stop;
	r = ext_load_native_lib(&arg_val, 1);
	atomic_store(&g_force_invalid_stop, false);
	assert(r == lbm_enc_sym(SYM_EERROR));
	assert(atomic_load(&g_partial_stop_calls) == 0);
	assert(__atomic_load_n(&lib_slot_state[0], __ATOMIC_ACQUIRE) == LIB_SLOT_FREE);
	assert(extension_table[0].fptr == lbm_extensions_default);
	assert(extension_table[0].name == NULL);
	assert(g_active_allocs == 0);

	g_lib_init_hook = NULL;
	g_active_img = NULL;
	g_stub_array_arg = NULL;
}

typedef struct {
	int value;
} mock_ws2812_cfg_t;

static fake_ext_lib_image_t *g_ws_img = NULL;

static void mock_ws2812_stop(void *arg) {
	if (arg) {
		lbm_free(arg);
	}
}

static lbm_value mock_ws2812_set_brightness(lbm_value *args, lbm_uint argn) {
	(void)args;
	(void)argn;
	/* Matches ws2812/code.c: dereferences (*get_arg(PROG_ADDR)) unconditionally. */
	mock_ws2812_cfg_t *cfg = (mock_ws2812_cfg_t *)(*lib_get_arg((uint32_t)(uintptr_t)g_ws_img));
	if (!cfg) {
		return ENC_SYM_EERROR;
	}
	return lbm_enc_i(cfg->value);
}

static bool init_mock_ws2812(void *raw_info) {
	lib_info *info = (lib_info *)raw_info;
	assert(lib_add_extension(g_ws_img->ext_name, mock_ws2812_set_brightness));
	info->arg = NULL;
	info->stop_fun = mock_ws2812_stop;
	return true;
}

static void test_unload_clears_extensions_before_releasing_slot(void) {
	test_reset_extensions();
	fake_ext_lib_image_t img = { .ext_name = "ext-ws2812-set-brightness" };
	lbm_array_header_t hdr = {
		.size = sizeof(img),
		.data = (lbm_uint *)&img,
	};
	g_stub_array_arg = &hdr;
	g_ws_img = &img;
	g_lib_init_hook = init_mock_ws2812;

	lbm_value arg_val = g_stub_array_val;
	assert(ext_load_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	assert(test_next_ext_ix == 1);
	assert(extension_table[0].fptr == mock_ws2812_set_brightness);

	/* Unload before initializing cfg (arg remains NULL). */
	assert(ext_unload_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	assert(extension_table[0].fptr == lbm_extensions_default &&
		extension_table[0].name == NULL &&
		"Unload must invalidate native extensions before clearing base_addr slot");

	/* Invoking pre-parsed extension slot after unload must hit lbm_extensions_default, not NULL ARG deref. */
	assert(extension_table[0].fptr(NULL, 0) == ENC_SYM_EERROR);

	/* Reload registers against the fresh slot cleanly. */
	assert(ext_load_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	mock_ws2812_cfg_t *cfg = lbm_malloc_reserve(sizeof(mock_ws2812_cfg_t));
	assert(cfg != NULL);
	cfg->value = 50;
	*lib_get_arg((uint32_t)(uintptr_t)g_ws_img) = cfg;
	assert(extension_table[1].fptr(NULL, 0) == lbm_enc_i(50));

	assert(ext_unload_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	assert(extension_table[1].fptr(NULL, 0) == ENC_SYM_EERROR);
	assert(g_active_allocs == 0);

	g_lib_init_hook = NULL;
	g_ws_img = NULL;
	g_stub_array_arg = NULL;
}

typedef struct {
	atomic_int stop_calls;
	bool cleared_before_stop;
	lbm_uint ext_index;
} stop_ext_order_ctx_t;

typedef struct {
	stop_ext_order_ctx_t *obs;
	void *payload;
} stop_ext_order_arg_t;

static stop_ext_order_ctx_t *g_stop_ext_obs = NULL;

static void stop_ext_order_stop_fn(void *raw_arg) {
	stop_ext_order_arg_t *a = (stop_ext_order_arg_t *)raw_arg;
	assert(a != NULL);
	lbm_uint idx = a->obs->ext_index;
	a->obs->cleared_before_stop =
		(extension_table[idx].fptr == lbm_extensions_default &&
		 extension_table[idx].name == NULL);
	atomic_fetch_add(&a->obs->stop_calls, 1);
	lbm_free(a->payload);
	lbm_free(a);
}

static bool init_stop_ext_order(void *raw_info) {
	lib_info *info = (lib_info *)raw_info;
	assert(lib_add_extension(g_active_img->ext_name, partial_mock_ext));
	stop_ext_order_arg_t *a = lbm_malloc_reserve(sizeof(*a));
	assert(a != NULL);
	a->payload = lbm_malloc_reserve(32);
	assert(a->payload != NULL);
	a->obs = g_stop_ext_obs;
	info->arg = a;
	info->stop_fun = stop_ext_order_stop_fn;
	return true;
}

static void test_unload_clears_extensions_before_stop_fun(void) {
	test_reset_extensions();
	fake_ext_lib_image_t img = { .ext_name = "ext-stop-order" };
	lbm_array_header_t hdr = {
		.size = sizeof(img),
		.data = (lbm_uint *)&img,
	};
	stop_ext_order_ctx_t obs = {
		.stop_calls = 0,
		.cleared_before_stop = false,
		.ext_index = 0,
	};

	g_stub_array_arg = &hdr;
	g_active_img = &img;
	g_stop_ext_obs = &obs;
	g_lib_init_hook = init_stop_ext_order;

	lbm_value arg_val = g_stub_array_val;
	assert(ext_load_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	assert(extension_table[0].fptr == partial_mock_ext);
	assert(extension_table[0].name == img.ext_name);

	assert(ext_unload_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	assert(atomic_load(&obs.stop_calls) == 1);
	assert(obs.cleared_before_stop &&
		"Extensions in unloading slot must be cleared before stop_fun runs");
	assert(extension_table[0].fptr(NULL, 0) == ENC_SYM_EERROR);
	assert(g_active_allocs == 0);

	/* Also verify the lispif_stop_lib() teardown path clears extensions before stop_fun. */
	obs.stop_calls = 0;
	obs.cleared_before_stop = false;
	obs.ext_index = 1;
	assert(ext_load_native_lib(&arg_val, 1) == lbm_enc_sym(SYM_TRUE));
	assert(extension_table[1].fptr == partial_mock_ext);
	lispif_stop_lib();
	assert(atomic_load(&obs.stop_calls) == 1);
	assert(obs.cleared_before_stop &&
		"lispif_stop_lib must clear extensions before stop_fun runs");
	assert(extension_table[1].fptr(NULL, 0) == ENC_SYM_EERROR);
	assert(g_active_allocs == 0);
	lispif_start_lib();

	g_lib_init_hook = NULL;
	g_stop_ext_obs = NULL;
	g_active_img = NULL;
	g_stub_array_arg = NULL;
}

static void *start_lib_pthread(void *raw) {
	atomic_int *done = (atomic_int *)raw;
	lispif_start_lib();
	atomic_store(done, 1);
	return NULL;
}

static void test_start_lib_waits_for_active_stop_lib(void) {
	hook_barrier_t b;
	event_init(&b.entered);
	event_init(&b.release);
	atomic_store(&b.calls, 0);
	b.target_ptr = NULL;
	g_active_barrier = &b;
	g_create_hook = create_hook_barrier;

	lib_thread spawned = NULL;
	pthread_t spawner, stopper, starter;
	atomic_int stop_done = 0;
	atomic_int start_done = 0;

	/* Hold an admitted spawn so lispif_stop_lib() stays active with lib_stop_in_progress == 1. */
	assert(pthread_create(&spawner, NULL, spawn_single_pthread, &spawned) == 0);
	event_wait(&b.entered);

	cond_wait_checkpoint_t chk_stop = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk_stop.reached);
	g_active_cond_chk = &chk_stop;
	test_cond_wait_enter_hook = cond_wait_checkpoint_hook;

	assert(pthread_create(&stopper, NULL, stop_lib_pthread, &stop_done) == 0);
	assert(event_wait_timeout(&chk_stop.reached, 2000));

	/* Now launch concurrent lispif_start_lib(); it must wait until lispif_stop_lib() completes. */
	cond_wait_checkpoint_t chk_start = { .target_cv = &lib_thd_cv, .armed = true };
	event_init(&chk_start.reached);
	g_active_cond_chk = &chk_start;

	assert(pthread_create(&starter, NULL, start_lib_pthread, &start_done) == 0);
	assert(event_wait_timeout(&chk_start.reached, 2000) &&
		"lispif_start_lib did not wait on active lispif_stop_lib");

	chMtxLock(&lib_thd_mutex);
	bool still_closed = lib_shutting_down;
	chMtxUnlock(&lib_thd_mutex);
	assert(still_closed &&
		"lib_shutting_down must stay true while lispif_stop_lib is active");
	assert(atomic_load(&start_done) == 0);
	assert(atomic_load(&stop_done) == 0);

	/* Release spawner -> stopper drains and finishes -> starter reopens admission. */
	event_signal(&b.release);
	assert(pthread_join(spawner, NULL) == 0);
	assert(pthread_join(stopper, NULL) == 0);
	assert(pthread_join(starter, NULL) == 0);
	test_cond_wait_enter_hook = NULL;
	g_active_cond_chk = NULL;
	g_create_hook = NULL;
	g_active_barrier = NULL;
	event_destroy(&chk_stop.reached);
	event_destroy(&chk_start.reached);
	event_destroy(&b.entered);
	event_destroy(&b.release);

	assert(atomic_load(&stop_done) == 1);
	assert(atomic_load(&start_done) == 1);
	assert(spawned != NULL);

	/* Spawns work normally after starter reopened admission. */
	atomic_int ran_after = 0;
	lib_thread t = lispif_spawn(quick_exit_worker, 1024, "after_start", &ran_after);
	assert(t != NULL);
	wait_until_thread_final(t);
	lispif_reap_lib_threads();
	assert(atomic_load(&ran_after) == 1);
	assert(g_active_allocs == 0);
	assert(lib_threads_head == NULL);
}

int main(void) {
	test_natural_exit_and_reap();
	test_spawn_reaps_and_exceeds_old_limit();
	test_request_terminate_and_stale_handle();
	test_stop_lib_teardown();
	test_alloc_failure_no_leak();
	test_concurrent_spawn_and_reap();
	test_concurrent_terminate_and_reap_sync();
	test_shutdown_during_spawn_and_reap();
	test_concurrent_unload_and_stop_lib();
	test_worker_spawn_rejected_during_shutdown();
	test_self_termination_and_reap();
	test_thread_id_exhaustion();
	test_stack_validation_and_alignment();
	test_aba_working_area_reuse();
	test_lib_get_arg_isr_safe();
	test_bounded_shutdown_timeout_stuck_init();
	test_stop_lib_drains_spawn_before_stop_callback();
	test_failed_init_runs_cleanup_and_clears_extensions();
	test_unload_clears_extensions_before_releasing_slot();
	test_unload_clears_extensions_before_stop_fun();
	test_start_lib_waits_for_active_stop_lib();

	printf("All lisp_c_lib_threads checks passed (chThdWait calls: %d, active allocs: %d)\n",
		g_total_waits, g_active_allocs);
	return 0;
}
