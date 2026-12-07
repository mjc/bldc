#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "app.h"

bool conf_general_permanent_nrf_found = false;
volatile backup_data g_backup;

stm32_gpio_t test_gpio_a = {0, "GPIOA"};
stm32_gpio_t test_gpio_b = {1, "GPIOB"};
stm32_gpio_t test_gpio_c = {2, "GPIOC"};

SerialDriver SD3 = {1, "SD3", 0};
SerialDriver SD4 = {0, "SD4", 0};
SerialDriver SD6 = {2, "SD6", 0};

typedef enum {
	EV_COMM_UART_START = 1,
	EV_COMM_UART_STOP,
	EV_IMU_INIT_INTERNAL,
	EV_IMU_INIT_EXTERNAL,
	EV_IMU_INIT_OFF,
} test_event_kind_t;

typedef struct {
	test_event_kind_t kind;
	uint32_t detail;
} test_event_t;

#define MAX_EVENTS 64

static struct {
	bool sd_running[3];
	uint32_t sd_baud[3];
	int sd_start_count[3];
	int sd_stop_count[3];
	int sd_write_count[3];

	uint32_t comm_tx_mode;
	uint32_t comm_rx_mode;

	int imu_init_count;
	IMU_TYPE imu_last_type;
	bool imu_saw_comm_uart_running;

	int ppm_start_count;
	int ppm_stop_count;
	int adc_start_count;
	int adc_stop_count;
	int hw_stop_i2c_count;

	test_event_t events[MAX_EVENTS];
	int event_count;
} g_state;

static int sd_index(const SerialDriver *sdp) {
	if (sdp == &SD4) {
		return 0;
	}
	if (sdp == &SD3) {
		return 1;
	}
	if (sdp == &SD6) {
		return 2;
	}
	assert(0 && "unknown SerialDriver");
	return -1;
}

static void record_event(test_event_kind_t kind, uint32_t detail) {
	assert(g_state.event_count < MAX_EVENTS);
	g_state.events[g_state.event_count++] = (test_event_t){kind, detail};
}

static void reset_counters_and_events(void) {
	memset(g_state.sd_start_count, 0, sizeof(g_state.sd_start_count));
	memset(g_state.sd_stop_count, 0, sizeof(g_state.sd_stop_count));
	memset(g_state.sd_write_count, 0, sizeof(g_state.sd_write_count));
	g_state.imu_init_count = 0;
	g_state.imu_saw_comm_uart_running = false;
	g_state.ppm_start_count = 0;
	g_state.ppm_stop_count = 0;
	g_state.adc_start_count = 0;
	g_state.adc_stop_count = 0;
	g_state.hw_stop_i2c_count = 0;
	g_state.event_count = 0;
}

void sdStart(SerialDriver *sdp, const SerialConfig *config) {
	int idx = sd_index(sdp);
	g_state.sd_running[idx] = true;
	g_state.sd_baud[idx] = config->speed;
	g_state.sd_start_count[idx]++;
	if (idx == 0) {
		record_event(EV_COMM_UART_START, config->speed);
	}
}

void sdStop(SerialDriver *sdp) {
	int idx = sd_index(sdp);
	g_state.sd_running[idx] = false;
	g_state.sd_stop_count[idx]++;
	if (idx == 0) {
		record_event(EV_COMM_UART_STOP, 0);
	}
}

size_t sdWrite(SerialDriver *sdp, const uint8_t *bp, size_t n) {
	(void)bp;
	g_state.sd_write_count[sd_index(sdp)]++;
	return n;
}

msg_t sdGetTimeout(SerialDriver *sdp, systime_t timeout) {
	(void)sdp;
	(void)timeout;
	return MSG_TIMEOUT;
}

void palSetPadMode(stm32_gpio_t *port, uint8_t pad, uint32_t mode) {
	if (port == HW_UART_TX_PORT && pad == HW_UART_TX_PIN) {
		g_state.comm_tx_mode = mode;
	} else if (port == HW_UART_RX_PORT && pad == HW_UART_RX_PIN) {
		g_state.comm_rx_mode = mode;
	}
}

void imu_init(imu_config *set) {
	g_state.imu_init_count++;
	g_state.imu_last_type = set->type;

	if (app_imu_is_external(set->type)) {
		if (g_state.sd_running[0]) {
			g_state.imu_saw_comm_uart_running = true;
		}
		record_event(EV_IMU_INIT_EXTERNAL, (uint32_t)set->type);
		palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN, TEST_PAL_MODE_EXT_IMU);
		palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN, TEST_PAL_MODE_EXT_IMU);
	} else if (set->type == IMU_TYPE_INTERNAL) {
		record_event(EV_IMU_INIT_INTERNAL, (uint32_t)set->type);
		if (g_state.comm_tx_mode == TEST_PAL_MODE_EXT_IMU) {
			palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN, PAL_MODE_INPUT);
		}
		if (g_state.comm_rx_mode == TEST_PAL_MODE_EXT_IMU) {
			palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN, PAL_MODE_INPUT);
		}
	} else {
		record_event(EV_IMU_INIT_OFF, (uint32_t)set->type);
		if (g_state.comm_tx_mode == TEST_PAL_MODE_EXT_IMU) {
			palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN, PAL_MODE_INPUT);
		}
		if (g_state.comm_rx_mode == TEST_PAL_MODE_EXT_IMU) {
			palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN, PAL_MODE_INPUT);
		}
	}
}

void hw_start_i2c(void) {}
void hw_stop_i2c(void) { g_state.hw_stop_i2c_count++; }
void app_ppm_start(void) { g_state.ppm_start_count++; }
void app_ppm_stop(void) { g_state.ppm_stop_count++; }
void app_ppm_configure(ppm_config *conf) { (void)conf; }
void app_adc_start(bool use_rx_tx) { (void)use_rx_tx; g_state.adc_start_count++; }
void app_adc_stop(void) { g_state.adc_stop_count++; }
void app_adc_configure(adc_config *conf) { (void)conf; }
void app_nunchuk_start(void) {}
void app_nunchuk_stop(void) {}
void app_nunchuk_configure(chuk_config *conf) { (void)conf; }
void app_pas_start(bool is_primary_output) { (void)is_primary_output; }
void app_pas_stop(void) {}
void app_pas_configure(pas_config *conf) { (void)conf; }
bool nrf_driver_init(void) { return false; }
void nrf_driver_stop(void) {}
void rfhelp_restart(void) {}
void rfhelp_update_conf(nrf_config *conf) { (void)conf; }
void comm_can_set_baud(CAN_BAUD baud, int delay_msec) { (void)baud; (void)delay_msec; }
void pwm_servo_init_servo(void) {}
void pwm_servo_stop(void) {}
void servodec_stop(void) {}
void commands_process_packet(unsigned char *data, unsigned int len,
		void (*reply_func)(unsigned char *data, unsigned int len)) {
	(void)data;
	(void)len;
	(void)reply_func;
}

static uint32_t expected_uart_pad_mode(void) {
	return PAL_MODE_ALTERNATE(HW_UART_GPIO_AF) |
			PAL_STM32_OSPEED_HIGHEST | PAL_STM32_PUDR_PULLUP;
}

static app_configuration make_base_conf(app_use app, IMU_TYPE imu_type, uint32_t baud) {
	app_configuration conf;
	memset(&conf, 0, sizeof(conf));
	conf.app_to_use = app;
	conf.app_uart_baudrate = baud;
	conf.permanent_uart_enabled = true;
	conf.imu_conf.type = imu_type;
	conf.imu_conf.sample_rate_hz = 400;
	return conf;
}

static void assert_comm_uart_active(uint32_t expected_baud) {
	assert(g_state.sd_running[0]);
	assert(g_state.sd_baud[0] == expected_baud);
	assert(g_state.comm_tx_mode == expected_uart_pad_mode());
	assert(g_state.comm_rx_mode == expected_uart_pad_mode());
}

static void assert_ext_imu_owns_pins(void) {
	assert(!g_state.sd_running[0]);
	assert(!g_state.imu_saw_comm_uart_running);
	assert(g_state.comm_tx_mode == TEST_PAL_MODE_EXT_IMU);
	assert(g_state.comm_rx_mode == TEST_PAL_MODE_EXT_IMU);
}

static void test_runtime_internal_external_roundtrip_and_baud_update(void) {
	app_configuration conf = make_base_conf(APP_UART, IMU_TYPE_INTERNAL, 115200);
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_comm_uart_active(115200);
	assert(g_state.sd_running[1]);
	assert(g_state.sd_running[2]);

	// 1. Switch INTERNAL -> EXTERNAL_LSM6DS3 without changing app_to_use.
	// COMM UART must stop BEFORE imu_init(), and pins must remain owned by external IMU.
	conf.imu_conf.type = IMU_TYPE_EXTERNAL_LSM6DS3;
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_ext_imu_owns_pins();
	assert(g_state.sd_stop_count[0] == 2); // Rx + Tx share SD4
	assert(g_state.sd_start_count[0] == 0);
	assert(g_state.event_count == 3);
	assert(g_state.events[0].kind == EV_COMM_UART_STOP);
	assert(g_state.events[1].kind == EV_COMM_UART_STOP);
	assert(g_state.events[2].kind == EV_IMU_INIT_EXTERNAL);
	assert(g_state.sd_running[1]);
	assert(g_state.sd_running[2]);

	// Packet send on COMM header while external IMU is active must not write to SD4.
	unsigned char pkt_payload[2] = {0x01, 0x02};
	app_uartcomm_send_packet(pkt_payload, sizeof(pkt_payload), UART_PORT_COMM_HEADER);
	assert(g_state.sd_write_count[0] == 0);

	// 2. Baudrate change while external IMU is active must NOT call sdStart(SD4) or touch pins.
	conf.app_uart_baudrate = 921600;
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_ext_imu_owns_pins();
	assert(g_state.sd_start_count[0] == 0);
	assert(g_state.sd_stop_count[0] == 0);
	assert(g_state.sd_running[1]);

	// 3. Switch between external IMU types: COMM UART stays stopped, pins stay external.
	const IMU_TYPE ext_types[] = {
		IMU_TYPE_EXTERNAL_BMI160,
		IMU_TYPE_EXTERNAL_ICM20948,
		IMU_TYPE_EXTERNAL_MPU9X50,
		IMU_TYPE_EXTERNAL_LSM6DSV32X,
	};
	for (size_t i = 0; i < sizeof(ext_types) / sizeof(ext_types[0]); i++) {
		conf.imu_conf.type = ext_types[i];
		reset_counters_and_events();
		app_set_configuration(&conf);

		assert_ext_imu_owns_pins();
		assert(g_state.sd_start_count[0] == 0);
		assert(g_state.sd_stop_count[0] == 0);
		assert(g_state.event_count == 1);
		assert(g_state.events[0].kind == EV_IMU_INIT_EXTERNAL);
	}

	// 4. Switch EXTERNAL_LSM6DSV32X -> INTERNAL: imu_init runs before COMM UART restarts,
	// and COMM UART resumes with the baudrate saved while external IMU was active.
	conf.imu_conf.type = IMU_TYPE_INTERNAL;
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_comm_uart_active(921600);
	assert(g_state.sd_start_count[0] == 2); // Rx + Tx share SD4
	assert(g_state.sd_stop_count[0] == 0);
	assert(g_state.event_count == 3);
	assert(g_state.events[0].kind == EV_IMU_INIT_INTERNAL);
	assert(g_state.events[1].kind == EV_COMM_UART_START);
	assert(g_state.events[2].kind == EV_COMM_UART_START);
	assert(g_state.sd_running[1]);
	assert(g_state.sd_running[2]);

	app_uartcomm_send_packet(pkt_payload, sizeof(pkt_payload), UART_PORT_COMM_HEADER);
	assert(g_state.sd_write_count[0] == 1);

	// 5. Switch INTERNAL -> OFF: COMM UART stays running without spurious stop/start.
	conf.imu_conf.type = IMU_TYPE_OFF;
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_comm_uart_active(921600);
	assert(g_state.sd_start_count[0] == 0);
	assert(g_state.sd_stop_count[0] == 0);

	// 6. Switch OFF -> EXTERNAL_BMI160 -> OFF.
	conf.imu_conf.type = IMU_TYPE_EXTERNAL_BMI160;
	reset_counters_and_events();
	app_set_configuration(&conf);
	assert_ext_imu_owns_pins();
	assert(g_state.sd_stop_count[0] == 2);

	conf.imu_conf.type = IMU_TYPE_OFF;
	reset_counters_and_events();
	app_set_configuration(&conf);
	assert_comm_uart_active(921600);
	assert(g_state.sd_start_count[0] == 2);
}

static void test_combo_uart_apps_and_simultaneous_baud_change(void) {
	// APP_PPM_UART: switching external IMU stops/restarts UART without touching PPM.
	app_configuration conf = make_base_conf(APP_PPM_UART, IMU_TYPE_INTERNAL, 115200);
	app_set_configuration(&conf);
	assert_comm_uart_active(115200);

	// Simultaneous switch to external IMU + baudrate change in one call.
	conf.imu_conf.type = IMU_TYPE_EXTERNAL_LSM6DS3;
	conf.app_uart_baudrate = 230400;
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_ext_imu_owns_pins();
	assert(g_state.ppm_stop_count == 0);
	assert(g_state.ppm_start_count == 0);
	assert(g_state.sd_stop_count[0] == 2);
	assert(g_state.sd_start_count[0] == 0);

	// Switch back to INTERNAL on APP_PPM_UART.
	conf.imu_conf.type = IMU_TYPE_INTERNAL;
	reset_counters_and_events();
	app_set_configuration(&conf);

	assert_comm_uart_active(230400);
	assert(g_state.ppm_stop_count == 0);
	assert(g_state.ppm_start_count == 0);

	// APP_ADC_UART: switching external IMU stops/restarts UART without touching ADC.
	conf = make_base_conf(APP_ADC_UART, IMU_TYPE_INTERNAL, 57600);
	app_set_configuration(&conf);
	assert_comm_uart_active(57600);

	conf.imu_conf.type = IMU_TYPE_EXTERNAL_ICM20948;
	reset_counters_and_events();
	app_set_configuration(&conf);
	assert_ext_imu_owns_pins();
	assert(g_state.adc_stop_count == 0);
	assert(g_state.adc_start_count == 0);

	// Simultaneous switch back to INTERNAL + baudrate change.
	conf.imu_conf.type = IMU_TYPE_INTERNAL;
	conf.app_uart_baudrate = 460800;
	reset_counters_and_events();
	app_set_configuration(&conf);
	assert_comm_uart_active(460800);
	assert(g_state.adc_stop_count == 0);
	assert(g_state.adc_start_count == 0);
}

static void test_non_uart_apps_and_app_change_combinations(void) {
	const app_use non_uart_apps[] = {
		APP_NONE,
		APP_PPM,
		APP_ADC,
		APP_NUNCHUK,
		APP_NRF,
		APP_PAS,
		APP_ADC_PAS,
	};

	for (size_t i = 0; i < sizeof(non_uart_apps) / sizeof(non_uart_apps[0]); i++) {
		app_configuration conf = make_base_conf(non_uart_apps[i], IMU_TYPE_EXTERNAL_LSM6DS3, 115200);
		app_set_configuration(&conf);
		assert(!g_state.sd_running[0]);

		conf.imu_conf.type = IMU_TYPE_INTERNAL;
		reset_counters_and_events();
		app_set_configuration(&conf);

		assert(!g_state.sd_running[0]);
		assert(g_state.sd_start_count[0] == 0);
		assert(g_state.sd_stop_count[0] == 0);
	}

	// Changing app_to_use APP_NONE -> APP_UART while enabling external IMU must keep UART stopped.
	app_configuration conf = make_base_conf(APP_NONE, IMU_TYPE_INTERNAL, 115200);
	app_set_configuration(&conf);
	assert(!g_state.sd_running[0]);

	conf.app_to_use = APP_UART;
	conf.imu_conf.type = IMU_TYPE_EXTERNAL_LSM6DS3;
	reset_counters_and_events();
	app_set_configuration(&conf);
	assert_ext_imu_owns_pins();
	assert(g_state.sd_start_count[0] == 0);

	// Changing app_to_use APP_UART -> APP_PPM_UART while disabling external IMU must start UART once.
	conf.app_to_use = APP_PPM_UART;
	conf.imu_conf.type = IMU_TYPE_INTERNAL;
	reset_counters_and_events();
	app_set_configuration(&conf);
	assert_comm_uart_active(115200);
	assert(g_state.sd_start_count[0] == 2); // Rx + Tx once
}

int main(void) {
	app_uartcomm_initialize();
	app_uartcomm_start(UART_PORT_BUILTIN);
	app_uartcomm_start(UART_PORT_EXTRA_HEADER);

	test_runtime_internal_external_roundtrip_and_baud_update();
	test_combo_uart_apps_and_simultaneous_baud_change();
	test_non_uart_apps_and_app_change_combinations();

	printf("All imu_uart_reinit tests passed.\n");
	return 0;
}
