// SPDX-License-Identifier: GPL-3.0-or-later
// Charge of the battery from its voltage and current. All that has to be known of it is the chemistry and the number of
// cells in series.
//
// The voltage at rest tells the charge, but not under load, and which voltage goes with which charge is not the same for
// every cell. The current tells how much charge was taken, but not how much there was. So the range of the voltage at
// rest is cut into bands, and the charge that the battery holds in each band is learned: it is the charge that is taken
// while the voltage at rest goes through the band. The sum of all is the capacity, so its age is in it too.
//
// The charge that is left is that below the voltage at the start, less what was taken since. It has to be that below the
// voltage at rest now, which is
//
//   v + r (i + slow drop) - o
//
// When the battery supplies current, its voltage drops. Part of that drop is immediate and part
// builds up over several minutes under load, then gradually disappears at rest.
//
// The internal resistance r changes with temperature and age. We estimate it by measuring how
// much the voltage changes when the current changes. This lets us account for voltage sag without
// mistaking it for a change in charge.
//
// The voltage offset o matters especially for LFP cells, where a few millivolts can represent
// a large difference in remaining charge.
//
// What does not fit is shared between the bands and o, by how much each counts and how unsure it is. That is a Kalman
// filter without the covariances. The bands are logarithms over those of a typical cell. The bands also have a
// part in common, so that those that the battery was not in yet follow the ones that were measured. It starts so unsure
// that a capacity in the settings that is several times too large or small is found.
//
// The bands with how sure each is, r and the charge are kept when the power is off. Of the numbers below only the
// voltages between the bands matter for them, so the rest can change with a firmware update. The charge at the next
// start and after ten minutes at rest is only taken from the voltage when the counted one does not fit, as when the
// battery was charged.
//
// The charge is in parts of the capacity in the settings, and the current in the same per hour.
#include "battery.h"
#include "crc.h"
#include "utils_math.h"
#include <math.h>
#include <string.h>
#include <stddef.h>

#ifdef HW_HEADER
#include "conf_general.h"
#endif
#ifndef MCCONF_SI_BATTERY_AH
#define MCCONF_SI_BATTERY_AH 6.0f
#endif

#define BANDS			BATTERY_BANDS
#define N				BATTERY_STATES
enum {W, ALL = W + BANDS, O};

#define T_SLOW			165.0f		// Time constant of the slow drop, s
#define SIGMA_W			0.33f		// One sigma of a band before it is measured,
#define SIGMA_ALL		0.7f		// of what they have in common
#define KEPT_W			0.055f		// One sigma that a restart adds to a band
#define RANGE_O			0.0022f		// Part of the capacity over which o changes
#define RANGE_LOSS		0.2f		// and over which the loss in the resistance is averaged
#define MAX_STEP		0.13f		// Largest change at once
#define MAX_X			6.0f		// Range of the logarithms
#define FITS			0.008f		// Difference to the voltage at rest up to which the counted charge fits, V
#define DROP_REST		0.003f		// Voltage drop below which the battery is at rest, V
#define REST_CHECK		600.0f		// Time at rest after which the charge is checked, s
#define REST_NEXT		60.0f		// and checked again
#define CHARGER			1.0f		// Voltage from the current of a charger over the resistance
#define STEP			0.025f		// Resolution of what is kept, as logarithm
#define STEP_SIGMA		0.01f		// and of its sigma
#define UNIT_W			0.07f		// Part of the capacity and resistance that are kept as 0
#define UNIT_R			0.07f
#define LEARN_MIN		0.02f		// Charge that is taken before a new battery replaces the one that is kept
#define FULL_FALL		0.25f		// Part that it falls when the battery was charged to less

typedef struct {
	float v[BANDS + 1];		// Volt per cell between the bands
	uint8_t w[BANDS];		// Percent of the capacity in each
	float full;				// Voltage at rest that is shown as full, until the battery was seen with more
	float r;				// Resistance, V per cell when the battery is emptied in one hour
	float slow;				// Size of the slow drop over that of the resistance
	float noise;			// Error of a measurement of one second, V. The errors of the seconds after each other are the
							// same, so each counts for little.
	float sigma_o;			// One sigma of o, V
} chemistry_t;

static const chemistry_t chemistry[] = {
	[BATTERY_TYPE_LIION_3_0__4_2] = {
		{3.0f, 3.3f, 3.5f, 3.6f, 3.7f, 3.8f, 3.95f, 4.1f, 4.2f},
		{4, 8, 10, 16, 17, 19, 18, 8}, 4.1f, 0.036f, 1.3f, 0.42f, 0.007f},
	[BATTERY_TYPE_LIIRON_2_6__3_6] = {
		{3.0f, 3.2f, 3.25f, 3.28f, 3.3f, 3.315f, 3.335f, 3.352f, 3.42f},
		{6, 10, 10, 11, 25, 15, 18, 5}, 3.4f, 0.17f, 1.6f, 0.1f, 0.038f},
	[BATTERY_TYPE_LEAD_ACID] = {
		{1.75f, 1.885f, 1.93f, 1.958f, 1.983f, 2.01f, 2.033f, 2.07f, 2.12f},
		{10, 10, 10, 10, 10, 10, 20, 20}, 2.11f, 0.05f, 1.4f, 0.2f, 0.02f},
};

// The battery as far as it is known
typedef struct {
	const chemistry_t *c;
	float w[BANDS];
	float capacity;
	float r;
} model_t;

static float limit(float x, float min, float max) {
	return fminf(fmaxf(x, min), max);
}

static model_t model(const battery_t *b) {
	model_t m;
	m.c = &chemistry[(unsigned int)b->type <= BATTERY_TYPE_LEAD_ACID ? b->type : BATTERY_TYPE_LIION_3_0__4_2];
	m.capacity = 0.0f;
	for (int j = 0; j < BANDS; j++) {
		m.w[j] = 0.01f * (float)m.c->w[j] * expf(b->x[W + j] + b->x[ALL]);
		m.capacity += m.w[j];
	}
	m.r = b->esr.r_ohm * b->ah / (float)b->cells;
	return m;
}

// The charge below the voltage v at rest, in is how much of it is in each band and slope its derivative
static float below(const model_t *m, float v, float *in, float *slope) {
	const float *u = m->c->v;
	float res = 0.0f;
	for (int j = 0; j < BANDS; j++) {
		const float s = m->w[j] / (u[j + 1] - u[j]), part = (v - u[j]) * s;
		in[j] = limit(part, 0.0f, m->w[j]);
		res += in[j];
		if (j == 0 || part > 0.0f) {
			*slope = s;
		}
	}
	return res;
}

// The energy of the charge below q, over the capacity in the settings and per cell
static float energy(const model_t *m, float q) {
	const float *u = m->c->v;
	float res = 0.0f;
	for (int j = 0; j < BANDS && q > 0.0f; j++) {
		const float part = fminf(q, m->w[j]);
		res += part * (u[j] + 0.5f * (u[j + 1] - u[j]) * part / m->w[j]);
		q -= part;
	}
	return res;
}

// The voltage at rest with the charge q
static float voltage(const model_t *m, float q) {
	const float *u = m->c->v;
	int j = 0;
	while (j < BANDS - 1 && q > m->w[j]) {
		q -= m->w[j++];
	}
	return u[j] + (u[j + 1] - u[j]) * limit(q / m->w[j], 0.0f, 1.0f);
}

// The charge that is left, in is that at the start in each band
static float left(const battery_t *b, const model_t *m, float *in) {
	float slope;
	return below(m, b->start, in, &slope) - b->taken;
}

static uint16_t check(const battery_t *b, const backup_battery_t *kept) {
	struct __attribute__((packed)) {
		uint8_t type;
		int cells;
		float ah;
	} settings = {
		.type = (uint8_t)b->type,
		.cells = b->cells,
		.ah = b->ah,
	};
	const uint16_t s = crc16((unsigned char *)&settings, sizeof(settings));
	return crc16((unsigned char *)kept, offsetof(backup_battery_t, check)) ^ (uint16_t)~s;
}

static void set_anchor(battery_t *b, float current, float v) {
	if (isfinite(current)) {
		v += limit(current * b->esr.r_ohm, -0.25f * v, 0.25f * v);
	}
	b->start = v / (float)b->cells;
	b->taken = 0.0f;
	b->slow = 0.0f;
}

static void zero_window(battery_t *b) {
	b->seconds = 0.0f;
	b->volt_seconds = 0.0f;
	b->amp_seconds = 0.0f;
}

static void esr_reset(batt_esr_state_t *s, bool keep_r) {
	const float r_ohm = s->r_ohm;
	memset(s, 0, sizeof(*s));
	if (keep_r) {
		s->r_ohm = r_ohm;
	}
}

static float esr_alpha(float x) {
	return x < 0.1f ? x * (1.0f - x * (0.5f - x * (1.0f / 6.0f - x * (1.0f / 24.0f)))) : 1.0f - expf(-x);
}

// Fit resistance to band-pass voltage and current changes, pausing at low excitation.
static bool esr_fit(batt_esr_state_t *s, float v, float i, float dt, bool can) {
	const float fast = can ? 0.4f : 0.08f;
	const float slow = can ? 2.0f : 1.2f;
	const float a_fast = esr_alpha(dt / fast);
	const float a_slow = esr_alpha(dt / slow);

	s->v_fast += a_fast * (v - s->v_fast);
	s->i_fast += a_fast * (i - s->i_fast);
	s->v_slow += a_slow * (v - s->v_slow);
	s->i_slow += a_slow * (i - s->i_slow);

	const float x = s->i_fast - s->i_slow;
	const float y = -(s->v_fast - s->v_slow);
	const float xx = x * x;
	const float xy = x * y;
	const float yy = y * y;
	s->x2_env += esr_alpha(dt / (2.0f * fast)) * (xx - s->x2_env);
	if (!isfinite(xx) || !isfinite(yy) || !isfinite(s->x2_env) || s->x2_env < 0.0f) {
		goto bad;
	}
	if (xx <= 0.09f && s->x2_env <= 0.09f) {
		return true;
	}

	const float keep = 1.0f - esr_alpha(dt / 30.0f);
	s->s_ii = s->s_ii * keep + dt * xx;
	s->s_iv = s->s_iv * keep + dt * xy;
	s->s_vv = s->s_vv * keep + dt * yy;
	s->w_ex = s->w_ex * keep + dt;
	if (!isfinite(s->s_ii) || !isfinite(s->s_iv) || !isfinite(s->s_vv) || !isfinite(s->w_ex) ||
			s->s_ii < 0.0f || s->s_vv < 0.0f || s->w_ex < 0.0f) {
		goto bad;
	}
	if (s->w_ex < 2.4f || s->s_ii <= 1.5f || s->s_vv <= 1e-8f) {
		return true;
	}

	const float r = s->s_iv / s->s_ii;
	const float r2 = (s->s_iv * s->s_iv) / (s->s_ii * s->s_vv);
	const float bound = 0.04f * fmaxf(v, s->v_slow * 1.25f);
	s->poor_fit = true;
	if (!isfinite(r) || !isfinite(r2) || r2 < 0.15f || r <= 0.0f || (r >= 0.5f && r >= bound)) {
		s->est_valid = false;
	} else if (r2 >= 0.5f) {
		s->r_ohm = r;
		s->poor_fit = false;
		s->est_valid = true;
	}
	return true;

bad:
	s->x2_env = 0.0f;
	s->s_ii = 0.0f;
	s->s_iv = 0.0f;
	s->s_vv = 0.0f;
	s->w_ex = 0.0f;
	s->est_valid = false;
	s->poor_fit = true;
	return false;
}

static float maybe_reanchor(battery_t *b, const model_t *m, float q, float vc, bool under_load, float slow, float *in) {
	float vq = voltage(m, q);
	// After heavy sag, trust only a small residual. Limit the inferred rise to 16 mV/cell.
	if (under_load && b->loss > 0.25f && slow > FITS && slow < 5.0f * FITS) {
		vc += limit(vq + 2.0f * FITS - vc, 0.0f, slow);
	}
	const float off = vc - vq;
	const float charger = (!under_load && off > 0.0f) ? CHARGER * m->r : 0.0f;
	if ((under_load ? off : fabsf(off)) > FITS + charger) {
		b->start = vc - charger;
		b->taken = 0.0f;
		return left(b, m, in);
	}
	return q;
}

/**
 * Start with a battery.
 *
 * @param cells
 * Cells in series, at least one.
 *
 * @param ah
 * The capacity as far as it is known, above zero.
 *
 * @param v
 * The measured input voltage, which may be under load.
 *
 * @param current
 * Current out of the battery, used to compensate for voltage sag, or NAN if unavailable.
 *
 * @param kept
 * What was kept the last time. It is only used if it belongs to these settings.
 */
void battery_init(battery_t *b, BATTERY_TYPE type, int cells, float ah, float v, float current, const backup_battery_t *kept) {
	memset(b, 0, sizeof(*b));
	b->type = type;
	b->cells = cells;
	b->ah = ah;
	b->rest = REST_CHECK; // The voltage settles after charging, which would be taken for a small battery

	// An empty backup can have a matching checksum, but its full voltage is zero.
	const bool known = kept->full != 0 && kept->check == check(b, kept);
	const chemistry_t *c = &chemistry[(unsigned int)type <= BATTERY_TYPE_LEAD_ACID ? type : BATTERY_TYPE_LIION_3_0__4_2];
	float r = c->r;
	for (int j = 0; j <= ALL; j++) {
		b->p[j] = SQ(j == ALL ? SIGMA_ALL : SIGMA_W);
		if (known) {
			if (j == ALL) {
				r = UNIT_R * expf(kept->x[ALL] * STEP);
			} else {
				b->x[j] = kept->x[j] * STEP + logf(UNIT_W / (0.01f * (float)c->w[j]));
			}
			b->p[j] = SQ(kept->sigma[j] * STEP_SIGMA) + (j == ALL ? 0.0f : SQ(KEPT_W));
		}
	}

	b->esr.r_ohm = r * (float)cells / ah;
	set_anchor(b, current, v);
	const model_t m = model(b);
	b->loss = m.r;
	if (!known) {
		b->full = b->start < c->full ? c->v[BANDS] : c->full;
	} else {
		b->learned = true;
		b->full = fmaxf(kept->full * 0.001f, c->full);
		const float v_kept = voltage(&m, kept->q * (1.0f / 65535.0f) * m.capacity);
		if (fabsf(b->start - v_kept) < FITS) {
			b->start = v_kept;
		} else if (b->start > fmaxf(v_kept, c->full) && b->start < b->full) {
			// Charged, but not as far as before
			b->full += FULL_FALL * (b->start - b->full);
		}
	}
	b->last_v = b->start;
}

static void update_model(battery_t *b, float v, float current, float v_empty, float dt, bool ready) {
	const float i = current / b->ah;
	const float cells = (float)b->cells;
	const model_t m = model(b);
	float *x = b->x, *p = b->p, in[BANDS], h[N], slope;
	const bool low_i = fabsf(current) < 0.3f;

	v /= cells;
	b->slow += (i - b->slow) * dt / (T_SLOW + dt);
	const float instant = m.r * i;
	const float drop = m.r * (i + m.c->slow * b->slow);

	float q = left(b, &m, in);
	// Wait for a full loaded window after possible unmetered charging.
	const bool pending = b->taken > 0.0f && b->rest >= REST_NEXT;
	if (pending && !low_i && !b->idle_sample) {
		q = maybe_reanchor(b, &m, q, v + instant, true, drop - instant, in);
	}

	// At rest nothing more is learned about the capacity. The voltage can change as the battery
	// settles after a load or is charged without the current being measured.
	if (low_i || fabsf(instant) < DROP_REST) {
		b->rest += dt;
	} else if (!pending || !b->idle_sample) {
		b->rest = 0.0f;
	}

	const float dq = i * dt * (1.0f / 3600.0f);
	b->taken += dq;
	q -= dq;
	if (fabsf(b->taken) > LEARN_MIN) {
		b->learned = true;
	}

	const float dq_cap = fabsf(dq) / m.capacity;
	b->loss += (fabsf(drop) - b->loss) * fminf(dq_cap / RANGE_LOSS, 1.0f);

	const float change = fminf(dq_cap / RANGE_O, 1.0f);
	x[O] -= x[O] * change;
	p[O] += (SQ(m.c->sigma_o) - p[O]) * change;

	// Only a complete window has current and positive dt. The first reading just seeds the display.
	if (ready) {
		const bool valid = b->esr.est_valid;
		// Without a live ESR fit, still learn slowly under low steady sag once charge has moved.
		if (!b->idle_sample && !b->esr.poor_fit && b->rest == 0.0f &&
				(valid || fabsf(b->taken) > LEARN_MIN) &&
				fabsf(drop) < 0.25f * (valid ? v : m.c->noise)) {
			const float e = below(&m, v + drop - x[O], h, &slope) - q;
			h[ALL] = 0.0f;
			for (int j = 0; j < BANDS; j++) {
				h[j] = in[j] - h[j];
				h[ALL] += h[j];
			}
			h[O] = slope;

			float s = SQ(slope * m.c->noise) / dt;
			if (!valid) {
				s *= 2.0f;
			}
			for (int j = 0; j < N; j++) {
				s += p[j] * SQ(h[j]);
			}
			for (int j = 0; j < N; j++) {
				const float k = p[j] * h[j] / s;
				x[j] = limit(x[j] + limit(k * e, -MAX_STEP, MAX_STEP), -MAX_X, MAX_X);
				p[j] *= fmaxf(1.0f - k * h[j], 0.0f);
			}
		} else if (b->rest > REST_CHECK) {
			b->rest = REST_CHECK - REST_NEXT;
			q = maybe_reanchor(b, &m, q, v - x[O], false, 0.0f, in);
		}
	}

	// Most batteries have something left when the controller stops them
	v_empty = limit(v_empty / cells, m.c->v[0], m.c->v[BANDS / 2]);
	if (!b->missing) {
		b->full = limit(b->start, b->full, m.c->v[BANDS]);
	}
	const float q_empty = below(&m, v_empty, in, &slope);
	const float empty = energy(&m, q_empty);
	const float full = energy(&m, below(&m, b->full, in, &slope));
	const float e_left = fmaxf(energy(&m, q) - empty, 0.0f);
	b->last_v = voltage(&m, q);
	b->level = full > empty ? fminf(e_left / (full - empty), 1.0f) : 0.0f;
	// Less what the resistance will take, when the battery is used as before
	b->wh_left = fmaxf(e_left - b->loss * fmaxf(q - q_empty, 0.0f), 0.0f) * b->ah * cells;
}

/**
 * Run the filter, about once per second.
 *
 * @param v
 * Average of the input voltage since the last call.
 *
 * @param current
 * Average of the current out of the battery since the last call.
 *
 * @param v_empty
 * Input voltage at rest that is shown as empty.
 *
 * @param dt
 * Time since the last call.
 */
void battery_update(battery_t *b, float v, float current, float v_empty, float dt) {
	update_model(b, v, current, v_empty, dt, true);
}

/**
 * Feed one pack sample (~100 Hz) to the ESR estimator and 1 s averaging window.
 * Returns true when a learned window completed and should be persisted.
 */
static bool sample(battery_t *b, float v, float current, float v_empty, float dt, bool can,
		const backup_battery_t *stored) {
	if (!(v > 0.0f && isfinite(v))) {
		zero_window(b);
		esr_reset(&b->esr, true);
		b->missing = true;
		return false;
	}

	batt_esr_state_t *r = &b->esr;
	const batt_source_t source = can ? BATT_SOURCE_CAN : BATT_SOURCE_LOCAL;
	bool ready = r->source != BATT_SOURCE_NONE;

	if (!(dt > 0.0f && dt <= 0.5f && isfinite(current))) {
		zero_window(b);
		esr_reset(r, true);
		b->missing = true;
		ready = false;
		set_anchor(b, NAN, v);
	} else {
		if (ready && r->source != source) {
			esr_reset(r, true);
		}
		r->source = source;
		if (!r->filter_valid) {
			r->v_fast = r->v_slow = v;
			r->i_fast = r->i_slow = current;
			r->filter_valid = true;
		} else if (!esr_fit(r, v, current, dt, can)) {
			zero_window(b);
			return false;
		}
		if (b->missing) {
			set_anchor(b, current, v);
		}
		if (b->missing || fabsf(current) < 0.3f) {
			b->idle_sample = true;
		}
		b->missing = false;
		b->seconds += dt;
		b->volt_seconds += v * dt;
		b->amp_seconds += current * dt;
	}

	float seconds = 0.0f, amps = 0.0f;
	if (ready) {
		seconds = b->seconds;
		// Split the first second so the early readings don't affect the second estimate.
		const float window = b->starts == 2 ? 0.1f : (b->starts == 1 ? 0.9f : 1.0f);
		if (seconds < window - 0.0001f) {
			return false;
		}
		v = b->volt_seconds / seconds;
		amps = b->amp_seconds / seconds;
		if (b->starts && stored) {
			const uint8_t starts = b->starts;
			battery_init(b, b->type, b->cells, b->ah, v, amps, stored);
			b->starts = starts - 1;
			b->esr.source = source;
		}
	}
	update_model(b, v, amps, v_empty, seconds, ready);
	if (!ready) {
		return false;
	}
	zero_window(b);
	b->idle_sample = false;
	return !b->starts && b->learned;
}

bool battery_sample(battery_t *b, float v, float current, float v_empty, float dt, bool can) {
	return sample(b, v, current, v_empty, dt, can, NULL);
}

/**
 * Store what the next start needs. With new settings that is not before some charge was taken, because a firmware update
 * can leave the default settings for some time, and the battery would be lost then.
 */
void battery_keep(const battery_t *b, backup_battery_t *kept) {
	if (!b->learned || b->missing) {
		return;
	}

	const model_t m = model(b);
	float in[BANDS];
	backup_battery_t k;
	for (int j = 0; j <= ALL; j++) {
		const float x = logf(j == ALL ? m.r / UNIT_R : m.w[j] / UNIT_W);
		k.x[j] = (int8_t)roundf(limit(x * (1.0f / STEP), -127.0f, 127.0f));
		k.sigma[j] = (uint8_t)roundf(sqrtf(b->p[j]) * (1.0f / STEP_SIGMA));
	}
	k.q = (uint16_t)(limit(left(b, &m, in) / m.capacity, 0.0f, 1.0f) * 65535.0f);
	k.full = (uint16_t)roundf(b->full * 1e3f);
	k.check = check(b, &k);
	*kept = k;
}

bool battery_step(battery_t *b, const volatile mc_configuration *conf, float v, float current, float dt, bool can,
		const volatile backup_battery_t *stored, backup_battery_t *out) {
	int cells = conf->si_battery_cells;
	if (cells < 1) {
		cells = 1;
	}
	float ah = conf->si_battery_ah;
	if (!(ah > 0.1f && isfinite(ah))) {
		ah = MCCONF_SI_BATTERY_AH;
	}
	if (!(v >= (float)cells && isfinite(v))) {
		// The controller may only be powered from USB. The next battery can be another one.
		memset(b, 0, sizeof(*b));
		return false;
	}

	const BATTERY_TYPE type = conf->si_battery_type;
	const float end = conf->l_battery_cut_end;
	// Consider the battery empty when the cutoff limits the input current to a quarter of its maximum.
	const float empty = end + 0.25f * (conf->l_battery_cut_start - end);

	if (b->cells != cells || b->type != type || b->ah != ah) {
		// Give a first estimate quickly, then start again once the input voltage has settled.
		*out = *(const backup_battery_t *)stored;
		battery_init(b, type, cells, ah, v, current, out);
		b->starts = 2;
	}
	const bool save = sample(b, v, current, empty, dt, can, (const backup_battery_t *)stored);
	if (save) {
		battery_keep(b, out);
	}
	return save;
}
