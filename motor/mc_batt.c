#if defined(__GNUC__) && !defined(__clang__) && !defined(NO_STM32)
#pragma GCC optimize ("Os")
#endif

#include "mc_batt.h"
#include "batt_esr.h"
#include "batt_soc.h"
#include "comm_can.h"
#include "app.h"
#include "conf_general.h"
#include "main.h"
#include "utils_sys.h"
#include "utils_math.h"
#include "ch.h"

#include <math.h>
#include <string.h>

typedef struct {
	uint32_t reset_seq;
	uint32_t invalidate_seq;
	uint32_t override_seq;
	bool override_enabled;
	float r_override_ohm;
	mc_batt_soc_mode_t soc_mode;
	uint32_t soc_reset_seq;
	uint32_t soc_set_seq;
	float soc_set_val;
	bool boot_seeded;
	BATTERY_TYPE batt_type;
	int cells;
	float batt_ah;
} batt_esr_req_t;

typedef struct {
	uint32_t reset_seq;
	uint32_t invalidate_seq;
	uint32_t override_seq;
	uint32_t soc_reset_seq;
	uint32_t soc_set_seq;
	mc_batt_soc_mode_t soc_mode;
} batt_timer_ack_t;

// Single-owner estimator state (mutated exclusively by timer_thread).
static batt_esr_state_t m_batt_esr;
static batt_soc_state_t m_batt_soc;
#if CAN_ENABLE
_Static_assert(sizeof(((mc_batt_soc_status_t *)0)->can_peer_ids) >= CAN_STATUS_MSGS_TO_STORE,
		"can_peer_ids buffer too small for CAN_STATUS_MSGS_TO_STORE");
static uint8_t m_prev_can_peer_ids[10];
static int m_prev_can_peers = 0;
#endif
static batt_timer_ack_t m_timer_ack;
static systime_t m_batt_esr_last_time = 0;
static float m_batt_acc_v = 0.0f;
static float m_batt_acc_i = 0.0f;
static int m_batt_acc_n = 0;
static uint8_t m_batt_acc_bad_flags = 0;
static float m_batt_v_ocv_est = 0.0f;
static int m_batt_esr_div = 0;
static float m_batt_raw_level_cache;
static float m_batt_coulomb_level_cache;
static float m_batt_coulomb_wh_cache;
static uint8_t m_batt_disp_div = 0;
static batt_esr_req_t m_batt_req;
static mc_batt_soc_status_t m_batt_tel;
static mc_batt_soc_mode_t m_batt_soc_mode_saved = MC_BATT_SOC_MODE_ESR;
static bool m_batt_soc_mode_unsaved = false;
static bool m_batt_soc_mode_has_saved = false;
static systime_t m_batt_soc_mode_last_save = 0;

void mc_batt_init(bool reset_conf, BATTERY_TYPE batt_type, int cells, float batt_ah) {
	memset(&m_batt_req, 0, sizeof(m_batt_req));
	m_batt_req.soc_mode = MC_BATT_SOC_MODE_ESR;
	m_batt_soc_mode_saved = MC_BATT_SOC_MODE_ESR;
	m_batt_soc_mode_unsaved = false;
	if (reset_conf) {
		if (!conf_general_store_eeprom_var_batt_soc_mode((uint8_t)MC_BATT_SOC_MODE_ESR, false)) {
			m_batt_soc_mode_unsaved = true;
		}
	} else {
		uint8_t saved_mode = 0;
		if (conf_general_read_eeprom_var_batt_soc_mode(&saved_mode) &&
				saved_mode <= (uint8_t)MC_BATT_SOC_MODE_COULOMB) {
			m_batt_req.soc_mode = (mc_batt_soc_mode_t)saved_mode;
			m_batt_soc_mode_saved = m_batt_req.soc_mode;
		}
	}
	m_batt_req.soc_set_val = -1.0f;
	m_batt_req.batt_type = batt_type;
	m_batt_req.cells = cells;
	m_batt_req.batt_ah = batt_ah;
	memset(&m_timer_ack, 0, sizeof(m_timer_ack));
	m_timer_ack.soc_mode = m_batt_req.soc_mode;
	memset(&m_batt_tel, 0, sizeof(m_batt_tel));
	batt_esr_init(&m_batt_esr);
	batt_soc_init(&m_batt_soc);
	m_batt_acc_v = 0.0f;
	m_batt_acc_i = 0.0f;
	m_batt_acc_n = 0;
	m_batt_acc_bad_flags = 0;
	m_batt_raw_level_cache = 0.0f;
	m_batt_coulomb_level_cache = 0.0f;
	m_batt_coulomb_wh_cache = 0.0f;
	m_batt_disp_div = 0;
#if CAN_ENABLE
	m_prev_can_peers = 0;
	memset(m_prev_can_peer_ids, 0, sizeof(m_prev_can_peer_ids));
#endif
	m_batt_v_ocv_est = 0.0f;
	m_batt_esr_div = 0;
	m_batt_esr_last_time = chVTGetSystemTimeX();
}

void mc_batt_boot_seed(float v_seed, BATTERY_TYPE batt_type, int cells, float batt_ah) {
	m_batt_acc_v = 0.0f;
	m_batt_acc_i = 0.0f;
	m_batt_acc_n = 0;
	m_batt_acc_bad_flags = 0;
	m_batt_v_ocv_est = v_seed;
	mc_batt_soc_status_t tel_seed = {0};
	tel_seed.v_in = v_seed;
	tel_seed.v_term_filt = v_seed;
	tel_seed.v_comp = v_seed;
	tel_seed.v_ocv_est = v_seed;
	tel_seed.v_valid = v_seed > 0.0f;
	tel_seed.i_valid = false;
	tel_seed.meas_valid = false;
	tel_seed.ocv_valid = false;
	tel_seed.status_flags = (tel_seed.v_valid ? 0U : BATT_ESR_STATUS_INVALID_VOLTAGE) |
			BATT_ESR_STATUS_INVALID_CURRENT | BATT_ESR_STATUS_LOW_EXCITATION;
	tel_seed.mode = m_batt_req.soc_mode;
	tel_seed.coulomb_ah_usable = batt_soc_usable_ah(batt_type, batt_ah);
	float lvl = 0.0f;
	float wh = 0.0f;
	if (tel_seed.v_valid) {
		lvl = batt_soc_voltage_level(batt_type, cells, batt_ah, v_seed, &wh);
	}
	m_batt_raw_level_cache = lvl;
	m_batt_coulomb_level_cache = lvl;
	m_batt_coulomb_wh_cache = wh;
	tel_seed.raw_level = lvl;
	tel_seed.coulomb_level = lvl;
	tel_seed.coulomb_wh_left = wh;
	tel_seed.level = lvl;
	tel_seed.wh_left = wh;
	m_batt_tel = tel_seed;
	m_batt_req.invalidate_seq++;
	m_batt_req.override_enabled = false;
	m_batt_req.r_override_ohm = 0.0f;
	m_batt_req.boot_seeded = true;
}

bool mc_batt_accumulate_sample(float v_1ms, float i_1ms, uint8_t bad_flags) {
	if (!isfinite(v_1ms) || v_1ms <= 0.0f) {
		bad_flags |= BATT_MEAS_V_INVALID;
	}
	if (!isfinite(i_1ms)) {
		bad_flags |= BATT_MEAS_I_INVALID;
	}
	if (bad_flags != 0U) {
		m_batt_acc_bad_flags |= bad_flags;
	} else {
		m_batt_acc_v += v_1ms;
		m_batt_acc_i += i_1ms;
		m_batt_acc_n++;
	}
	if (++m_batt_esr_div >= 10) {
		m_batt_esr_div = 0;
		return true;
	}
	return false;
}

void mc_batt_sync_conf_locked(BATTERY_TYPE batt_type, int cells, float batt_ah) {
	const bool pack_changed = (m_batt_req.batt_type != batt_type) ||
			(m_batt_req.cells != cells);
	m_batt_req.batt_type = batt_type;
	m_batt_req.cells = cells;
	m_batt_req.batt_ah = batt_ah;
	if (pack_changed) {
		m_batt_req.override_enabled = false;
		m_batt_req.r_override_ohm = 0.0f;
		m_batt_req.override_seq++;
		m_batt_req.invalidate_seq++;
		m_batt_req.soc_set_val = -1.0f;
		m_batt_raw_level_cache = 0.0f;
		m_batt_coulomb_level_cache = 0.0f;
		m_batt_coulomb_wh_cache = 0.0f;
		m_batt_disp_div = 0;
		// Make getters report unavailable until the first post-change sample publishes.
		m_batt_tel = (mc_batt_soc_status_t) {
			.mode = m_batt_req.soc_mode,
			.status_flags = BATT_ESR_STATUS_INVALID_VOLTAGE |
					BATT_ESR_STATUS_INVALID_CURRENT | BATT_ESR_STATUS_LOW_EXCITATION,
		};
	}
	m_batt_tel.coulomb_ah_usable = batt_soc_usable_ah(batt_type, batt_ah);
}

static void batt_tel_publish(const mc_batt_soc_status_t *snap, uint32_t invalidate_seq,
		uint32_t soc_reset_seq) {
	utils_sys_lock_cnt();
	if (invalidate_seq == m_batt_req.invalidate_seq) {
		m_batt_tel = *snap;
		m_batt_tel.mode = m_batt_req.soc_mode;
		if (soc_reset_seq != m_batt_req.soc_reset_seq) {
			m_batt_tel.coulomb_initialized = false;
		}
	}
	utils_sys_unlock_cnt();
}

#if CAN_ENABLE
#define BATT_CAN_COMP_FRESH_S	1.000f
// Pack voltage compatibility changes slowly; avoid flapping the peer set on brief STATUS_5 jitter.
#define BATT_CAN_VOLT_FRESH_S	3.000f
static bool is_local_controller_id(int id) {
	if (!main_init_done()) {
		return false;
	}
	const app_configuration *appconf = app_get_configuration();
	if (id == appconf->controller_id) {
		return true;
	}
#ifdef HW_HAS_DUAL_MOTORS
	if (id == utils_second_motor_id()) {
		return true;
	}
#endif
	return false;
}

static bool peer_voltage_compatible(int id, float v_local) {
	if (!isfinite(v_local) || v_local <= 5.0f) {
		return false;
	}
	can_status_msg_5 msg5_snap = {0};
	if (!comm_can_get_status_msg_5_snapshot_id(id, &msg5_snap)) {
		// Standard VESC CAN status masks omit STATUS_5 unless enabled; match
		// mc_interface_get_setup_values() until voltage telemetry says otherwise.
		return true;
	}
	if (UTILS_AGE_S(msg5_snap.rx_time) >= BATT_CAN_VOLT_FRESH_S || !isfinite(msg5_snap.v_in)) {
		return false;
	}
	const float tol = fmaxf(4.0f, 0.12f * v_local);
	return fabsf(msg5_snap.v_in - v_local) <= tol;
}

static bool peer_sets_equal(const uint8_t *a, int n_a, const uint8_t *b, int n_b) {
	if (n_a != n_b) {
		return false;
	}
	for (int i = 0; i < n_a; i++) {
		bool found = false;
		for (int j = 0; j < n_b; j++) {
			if (a[i] == b[j]) {
				found = true;
				break;
			}
		}
		if (!found) {
			return false;
		}
	}
	return true;
}

static float collect_can_batt_current(float v_local, uint8_t *peer_ids,
		int *active_out) {
	*active_out = 0;
	if (!main_init_done()) {
		return 0.0f;
	}

	float i_sum = 0.0f;
	int count = 0;
	for (int i = 0; i < CAN_STATUS_MSGS_TO_STORE; i++) {
		can_status_msg_4 msg4_snap;
		if (!comm_can_get_status_msg_4_snapshot_index(i, &msg4_snap)) {
			continue;
		}
		const systime_t snapshot_now = chVTGetSystemTimeX();
		const int32_t age_ticks = (int32_t)(snapshot_now - msg4_snap.rx_time);
		if (age_ticks < 0) {
			continue;
		}
		const float msg4_age_s = (float)age_ticks / (float)CH_CFG_ST_FREQUENCY;
		if (msg4_snap.id >= 0 && msg4_snap.id <= 255 &&
				!is_local_controller_id(msg4_snap.id) &&
				msg4_age_s <= BATT_CAN_COMP_FRESH_S &&
				isfinite(msg4_snap.current_in) &&
				peer_voltage_compatible(msg4_snap.id, v_local)) {
			i_sum += msg4_snap.current_in;
			if (count < 10) {
				peer_ids[count++] = (uint8_t)msg4_snap.id;
			}
		}
	}

	*active_out = count;
	return i_sum;
}

// Detect fresh non-local CAN peers (via STATUS_1) that are not contributing STATUS_4 current.
static bool can_has_missing_status4_peer(const uint8_t *peer_ids, int can_active) {
	if (!main_init_done()) {
		return false;
	}
	const systime_t snapshot_now = chVTGetSystemTimeX();
	for (int i = 0; i < CAN_STATUS_MSGS_TO_STORE; i++) {
		can_status_msg msg1_snap;
		if (!comm_can_get_status_msg_snapshot_index(i, &msg1_snap)) {
			continue;
		}
		const int32_t age_ticks = (int32_t)(snapshot_now - msg1_snap.rx_time);
		if (age_ticks < 0) {
			continue;
		}
		const float msg1_age_s = (float)age_ticks / (float)CH_CFG_ST_FREQUENCY;
		if (msg1_snap.id >= 0 && msg1_snap.id <= 255 &&
				!is_local_controller_id(msg1_snap.id) &&
				msg1_age_s <= BATT_CAN_VOLT_FRESH_S) {
			bool found = false;
			for (int j = 0; j < can_active; j++) {
				if (peer_ids[j] == (uint8_t)msg1_snap.id) {
					found = true;
					break;
				}
			}
			if (!found) {
				return true;
			}
		}
	}
	return false;
}
#endif

void mc_batt_step_100hz(volatile float *v_filtered, volatile float *i_filtered,
		volatile uint8_t *batt_isr_bad,
#ifdef HW_HAS_DUAL_MOTORS
		volatile float *i_filtered_2, volatile uint8_t *batt_isr_bad_2,
#endif
		volatile float *v_filtered_slower) {
	const systime_t now = chVTGetSystemTimeX();
	const float dt = (float)(systime_t)(now - m_batt_esr_last_time) / (float)CH_CFG_ST_FREQUENCY;
	if (dt <= 0.0f) {
		return;
	}
	m_batt_esr_last_time = now;

	batt_esr_req_t req;
	utils_sys_lock_cnt();
	req = m_batt_req;
	float v_in = *v_filtered;
	float i_batt_tot = *i_filtered;
#ifdef HW_HAS_DUAL_MOTORS
	i_batt_tot += *i_filtered_2;
#endif
	uint8_t fallback_bad = *batt_isr_bad;
#ifdef HW_HAS_DUAL_MOTORS
	fallback_bad |= (*batt_isr_bad_2 & BATT_MEAS_I_INVALID);
#endif
	utils_sys_unlock_cnt();

	const bool pack_changed = req.invalidate_seq != m_timer_ack.invalidate_seq;
	if (pack_changed) {
		// The boxcar may contain pre-change measurements. Discard it before reset/sample use.
		m_batt_acc_v = 0.0f;
		m_batt_acc_i = 0.0f;
		m_batt_acc_n = 0;
		m_batt_acc_bad_flags = 0;
	}
	if (m_batt_acc_bad_flags != 0U || m_batt_acc_n <= 0) {
		const uint8_t bad_flags = m_batt_acc_bad_flags | fallback_bad;
		if ((bad_flags & BATT_MEAS_V_INVALID) != 0U || !(isfinite(v_in) && v_in > 0.0f)) {
			v_in = NAN;
		}
		if ((bad_flags & BATT_MEAS_I_INVALID) != 0U || !isfinite(i_batt_tot)) {
			i_batt_tot = NAN;
		}
	} else {
		v_in = m_batt_acc_v / (float)m_batt_acc_n;
		i_batt_tot = m_batt_acc_i / (float)m_batt_acc_n;
	}
	m_batt_acc_v = 0.0f;
	m_batt_acc_i = 0.0f;
	m_batt_acc_n = 0;
	m_batt_acc_bad_flags = 0;

	if (!req.boot_seeded) {
		m_batt_esr_last_time = now;
		(void)mc_interface_take_batt_amp_seconds_delta();
		return;
	}

	float delta_ah_net = mc_interface_take_batt_amp_seconds_delta() / 3600.0f;

	if (req.invalidate_seq != m_timer_ack.invalidate_seq) {
		batt_esr_reset(&m_batt_esr);
		batt_esr_set_override(&m_batt_esr, false, 0.0f);
		batt_soc_reset(&m_batt_soc);
		m_timer_ack.invalidate_seq = req.invalidate_seq;
		m_batt_v_ocv_est = 0.0f;
		m_batt_raw_level_cache = 0.0f;
		m_batt_coulomb_level_cache = 0.0f;
		m_batt_coulomb_wh_cache = 0.0f;
		m_batt_disp_div = 0;
		*v_filtered_slower = NAN;
		v_in = NAN;
		i_batt_tot = NAN;
#if CAN_ENABLE
		m_prev_can_peers = 0;
		memset(m_prev_can_peer_ids, 0, sizeof(m_prev_can_peer_ids));
#endif
	}
	if (req.reset_seq != m_timer_ack.reset_seq) {
		batt_esr_reset(&m_batt_esr);
		m_timer_ack.reset_seq = req.reset_seq;
	}
	if (req.override_seq != m_timer_ack.override_seq) {
		batt_esr_set_override(&m_batt_esr, req.override_enabled, req.r_override_ohm);
		m_timer_ack.override_seq = req.override_seq;
	}
	if (req.soc_reset_seq != m_timer_ack.soc_reset_seq) {
		batt_soc_reset(&m_batt_soc);
		m_timer_ack.soc_reset_seq = req.soc_reset_seq;
	}

	int can_active = 0;
	bool can_discontinuity = false;
	bool can_peer_incomplete = false;
	uint8_t can_peer_ids[10] = {0};
#if CAN_ENABLE
	const bool local_voltage_valid = isfinite(v_in) && v_in > 5.0f;
	const float can_current_sum = collect_can_batt_current(v_in, can_peer_ids, &can_active);
	can_peer_incomplete = can_has_missing_status4_peer(can_peer_ids, can_active);
	if (isfinite(i_batt_tot)) {
		i_batt_tot += can_current_sum;
	}
	if (local_voltage_valid) {
		delta_ah_net += (can_current_sum * dt) / 3600.0f;
		if (!peer_sets_equal(can_peer_ids, can_active, m_prev_can_peer_ids, m_prev_can_peers)) {
			// Peer join/drop changes the current denominator; clear learned ESR stats (keeps override).
			batt_esr_reset(&m_batt_esr);
			can_discontinuity = true;
			m_prev_can_peers = can_active;
			memset(m_prev_can_peer_ids, 0, sizeof(m_prev_can_peer_ids));
			if (can_active > 0) {
				memcpy(m_prev_can_peer_ids, can_peer_ids, (size_t)can_active);
			}
		}
	} else if (m_prev_can_peers > 0) {
		// The peer set cannot be validated without local pack voltage. Preserve the
		// known topology and reject the partial current sample.
		i_batt_tot = NAN;
		can_discontinuity = true;
	}
#endif

	float v_comp = batt_esr_step_can(&m_batt_esr, v_in, i_batt_tot, dt, can_active > 0);
	if (m_batt_v_ocv_est <= 0.0f) {
		// Seed before publishing the first usable sample of a new pack.
		m_batt_v_ocv_est = batt_esr_display_voltage_step(&m_batt_esr, 0.0f, 1.0f);
	}

	const bool pack_i_ok = !can_discontinuity && !can_peer_incomplete && m_batt_esr.meas_valid;
	batt_soc_step(&m_batt_soc, req.batt_type, req.cells, req.batt_ah,
			m_batt_esr.meas_valid ? v_comp : NAN,
			pack_i_ok ? i_batt_tot : NAN,
			can_peer_incomplete ? 0.0f : delta_ah_net, dt);
	if (req.soc_set_seq != m_timer_ack.soc_set_seq) {
		m_timer_ack.soc_set_seq = req.soc_set_seq;
		if (isfinite(req.soc_set_val) && req.soc_set_val >= 0.0f) {
			m_batt_soc.type = req.batt_type;
			m_batt_soc.cells = req.cells;
			m_batt_soc.ah_usable = batt_soc_usable_ah(req.batt_type, req.batt_ah);
			batt_soc_set_soc(&m_batt_soc, req.soc_set_val);
		}
	}
	const float filtered_slower = *v_filtered_slower;
	const float v_term_filt = isfinite(filtered_slower) ?
			filtered_slower : (m_batt_esr.v_valid ? v_in : 0.0f);
	const bool mode_changed = req.soc_mode != m_timer_ack.soc_mode;
	const bool refresh = mode_changed || m_batt_disp_div == 0U;
	float active_wh = 0.0f;
	if (refresh || req.soc_mode == MC_BATT_SOC_MODE_VOLTAGE) {
		const bool raw_valid = m_batt_esr.v_valid && isfinite(v_term_filt) && v_term_filt > 0.0f;
		m_batt_raw_level_cache = raw_valid ?
				batt_soc_voltage_level(req.batt_type, req.cells, req.batt_ah, v_term_filt,
						req.soc_mode == MC_BATT_SOC_MODE_VOLTAGE ? &active_wh : NULL) : 0.0f;
	}
	const bool coulomb_active = req.soc_mode == MC_BATT_SOC_MODE_COULOMB && m_batt_soc.initialized;
	if (refresh || coulomb_active) {
		float coulomb_wh = 0.0f;
		const float coulomb_level = batt_soc_get_level(&m_batt_soc, req.batt_type, req.cells,
				req.batt_ah, m_batt_v_ocv_est, &coulomb_wh);
		// Coulomb-mode warmup publishes the active OCV fallback below while its
		// inactive Coulomb cache retains the previous 10 Hz refresh behavior.
		if (req.soc_mode != MC_BATT_SOC_MODE_COULOMB || coulomb_active) {
			m_batt_coulomb_level_cache = coulomb_level;
			m_batt_coulomb_wh_cache = coulomb_wh;
		}
	}
	if (refresh) {
		m_batt_disp_div = 9U;
	} else {
		m_batt_disp_div--;
	}
	float active_level;
	if (coulomb_active) {
		active_level = m_batt_coulomb_level_cache;
		active_wh = m_batt_coulomb_wh_cache;
	} else if (req.soc_mode == MC_BATT_SOC_MODE_VOLTAGE) {
		active_level = m_batt_raw_level_cache;
	} else {
		// ESR mode and uninitialized Coulomb mode both use the active OCV fallback.
		active_level = batt_soc_voltage_level(req.batt_type, req.cells, req.batt_ah,
				m_batt_v_ocv_est, &active_wh);
	}

	const float v_slow_ref = (m_batt_esr.filter_valid && isfinite(m_batt_esr.v_slow) &&
			m_batt_esr.v_slow > 0.0f) ? m_batt_esr.v_slow * (1.0f + BATT_ESR_MAX_COMP_FRAC) : 0.0f;
	const float v_ref = fmaxf(isfinite(v_in) ? v_in : 0.0f, v_slow_ref);
	const float r_selected_ohm = batt_esr_get_usable_resistance(&m_batt_esr, v_ref);
	mc_batt_soc_status_t tel_snap = {
		.v_in = isfinite(v_in) ? v_in : 0.0f,
		.v_term_filt = v_term_filt,
		.v_comp = v_comp,
		.v_ocv_est = m_batt_v_ocv_est,
		.i_batt_tot = isfinite(i_batt_tot) ? i_batt_tot : 0.0f,
		.r_learned_ohm = batt_esr_get_learned_resistance(&m_batt_esr),
		.r_selected_ohm = r_selected_ohm,
		.r_uncertainty_proxy_ohm = m_batt_esr.r_std_ohm,
		.r_sq = m_batt_esr.r_sq,
		.time_since_fit_s = (float)m_batt_esr.time_since_fit_ms * 0.001f,
		.est_valid = m_batt_esr.est_valid,
		.esr_override = m_batt_esr.override_enabled,
		.v_valid = m_batt_esr.v_valid,
		.i_valid = m_batt_esr.i_valid,
		.meas_valid = m_batt_esr.meas_valid,
		.ocv_valid = m_batt_v_ocv_est > 0.0f && m_batt_esr.meas_valid && (r_selected_ohm > 0.0f),
		.compensated = m_batt_esr.compensated,
		.status_flags = m_batt_esr.status_flags,
		.esr_updates = m_batt_esr.update_count,
		.can_active_peers = can_active,
		.mode = req.soc_mode,
		.coulomb_initialized = m_batt_soc.initialized,
		.coulomb_soc = m_batt_soc.initialized ? m_batt_soc.soc : 0.0f,
		.coulomb_ah_left = m_batt_soc.ah_left,
		.coulomb_ah_usable = m_batt_soc.ah_usable,
		.coulomb_level = m_batt_coulomb_level_cache,
		.coulomb_wh_left = m_batt_coulomb_wh_cache,
		.raw_level = m_batt_raw_level_cache,
		.level = active_level,
		.wh_left = active_wh,
	};
	memcpy(tel_snap.can_peer_ids, can_peer_ids, sizeof(tel_snap.can_peer_ids));
	m_timer_ack.soc_mode = req.soc_mode;
	batt_tel_publish(&tel_snap, m_timer_ack.invalidate_seq, m_timer_ack.soc_reset_seq);
}

void mc_batt_display_voltage_update(float voltage_fc) {
	if (m_batt_esr.v_valid) {
		m_batt_v_ocv_est = batt_esr_display_voltage_step(&m_batt_esr,
				m_batt_v_ocv_est, voltage_fc);
	}
}

float mc_interface_get_battery_wh_tot(void) {
	utils_sys_lock_cnt();
	const BATTERY_TYPE batt_type = m_batt_req.batt_type;
	const int cells = m_batt_req.cells;
	const float batt_ah = m_batt_req.batt_ah;
	utils_sys_unlock_cnt();

	return batt_soc_pack_wh_tot(batt_type, cells, batt_ah);
}

float mc_interface_get_battery_level(float *wh_left) {
	utils_sys_lock_cnt();
	const float lvl = m_batt_tel.level;
	const float wh = m_batt_tel.wh_left;
	utils_sys_unlock_cnt();

	if (wh_left) {
		*wh_left = wh;
	}
	return lvl;
}

void mc_interface_get_batt_soc_status(mc_batt_soc_status_t *out) {
	if (!out) {
		return;
	}

	utils_sys_lock_cnt();
	*out = m_batt_tel;
	utils_sys_unlock_cnt();
}

void mc_interface_batt_esr_reset(void) {
	utils_sys_lock_cnt();
	m_batt_req.reset_seq++;
	utils_sys_unlock_cnt();
}

float mc_interface_batt_esr_set_override(bool enable, float r_ohm) {
	utils_sys_lock_cnt();
	if (enable && isfinite(r_ohm) && r_ohm >= 0.0f) {
		r_ohm = (r_ohm == 0.0f) ? 0.0f : r_ohm;
	} else {
		r_ohm = 0.0f;
	}
	m_batt_req.override_enabled = enable;
	m_batt_req.r_override_ohm = r_ohm;
	m_batt_req.override_seq++;
	utils_sys_unlock_cnt();
	return r_ohm;
}

static void batt_soc_mode_poll_persist(void) {
	if (!main_init_done()) {
		return;
	}
	mc_interface_conf_mtx_lock();
	const bool motor_idle = mc_interface_is_motor_idle_for_flash();
	utils_sys_lock_cnt();
	const bool unsaved = m_batt_soc_mode_unsaved;
	const bool throttled = m_batt_soc_mode_has_saved &&
			UTILS_AGE_S(m_batt_soc_mode_last_save) < 10.0f;
	const mc_batt_soc_mode_t mode = m_batt_req.soc_mode;
	utils_sys_unlock_cnt();
	if (unsaved && motor_idle && !throttled &&
			conf_general_store_eeprom_var_batt_soc_mode((uint8_t)mode, true)) {
		utils_sys_lock_cnt();
		m_batt_soc_mode_saved = mode;
		m_batt_soc_mode_has_saved = true;
		m_batt_soc_mode_last_save = chVTGetSystemTimeX();
		if (m_batt_req.soc_mode == mode) {
			m_batt_soc_mode_unsaved = false;
		}
		utils_sys_unlock_cnt();
	}
	mc_interface_conf_mtx_unlock();
}

void mc_interface_batt_soc_set_mode(mc_batt_soc_mode_t mode) {
	if ((unsigned)mode > (unsigned)MC_BATT_SOC_MODE_COULOMB) {
		return;
	}
	mc_interface_conf_mtx_lock();
	utils_sys_lock_cnt();
	m_batt_req.soc_mode = mode;
	m_batt_tel.mode = mode;
	m_batt_soc_mode_unsaved = (mode != m_batt_soc_mode_saved);
	utils_sys_unlock_cnt();
	mc_interface_conf_mtx_unlock();
	batt_soc_mode_poll_persist();
}

void mc_interface_batt_poll_persist(void) {
	batt_soc_mode_poll_persist();
}

mc_batt_soc_mode_t mc_interface_batt_soc_get_mode(void) {
	utils_sys_lock_cnt();
	const mc_batt_soc_mode_t mode = m_batt_req.soc_mode;
	utils_sys_unlock_cnt();
	return mode;
}

void mc_interface_batt_soc_reset(void) {
	utils_sys_lock_cnt();
	m_batt_req.soc_reset_seq++;
	m_batt_req.soc_set_val = -1.0f;
	m_batt_tel.coulomb_initialized = false;
	utils_sys_unlock_cnt();
}

bool mc_interface_batt_soc_set_soc(float soc) {
	if (!isfinite(soc) || soc < 0.0f || soc > 1.0f) {
		return false;
	}
	utils_sys_lock_cnt();
	const bool ok = (m_batt_req.cells > 0) &&
			(batt_soc_usable_ah(m_batt_req.batt_type, m_batt_req.batt_ah) > 0.0f) &&
			(batt_soc_chemistry_policy(m_batt_req.batt_type) != BATT_SOC_POLICY_VOLTAGE_ONLY);
	if (ok) {
		m_batt_req.soc_set_val = soc;
		m_batt_req.soc_set_seq++;
	}
	utils_sys_unlock_cnt();
	return ok;
}
