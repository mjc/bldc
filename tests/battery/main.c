// Rides a battery that is not the one in the settings, and compares the level with its real charge
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "stm32f4xx.h"
#include "battery.h"

#define CELLS		10
#define RIDES		8

typedef struct {
	const char *name;
	BATTERY_TYPE type;
	double empty, full, top;	// Voltage per cell at rest, full is before the battery was seen with more
	const double (*ocv)[2];	// Charge and voltage per cell at rest
	double max_rms;			// Allowed error of the level in the last rides
	double max_part;		// and when it is only charged in part
} cell_t;

typedef struct {
	const cell_t *cell;
	double ah, r_cell, q, i1, i2;
} pack_t;

static const double liion[][2] = {{0, 2.9}, {0.05, 3.3}, {0.12, 3.46}, {0.25, 3.56}, {0.4, 3.64}, {0.55, 3.76}, {0.7, 3.92},
		{0.85, 4.06}, {1, 4.19}, {2, 5}};
static const double lfp[][2] = {{0, 2.7}, {0.05, 3.15}, {0.12, 3.22}, {0.25, 3.265}, {0.4, 3.293}, {0.6, 3.3}, {0.7, 3.328},
		{0.95, 3.337}, {1, 3.45}, {2, 4}};
static const cell_t cells[] = {
		{"Li-ion", BATTERY_TYPE_LIION_3_0__4_2, 3.2, 4.1, 4.2, liion, 0.03, 0.05},
		{"LFP", BATTERY_TYPE_LIIRON_2_6__3_6, 3.1, 3.4, 3.42, lfp, 0.04, 0.12},
};

uint32_t sim_peripherals[0x30000 / 4]; // See stm32f4xx.h of the simulator
static int failed;

static void check(bool ok, const char *what, double value) {
	printf("  %-46s %7.3f %s\n", what, value, ok ? "" : "FAILED");
	failed += !ok;
}

// The voltage at the charge x with from = 0, or the charge at the voltage x with from = 1
static double curve(const double (*t)[2], int from, double x) {
	int j = 0;
	while (x > t[j + 1][from]) j++;
	return t[j][!from] + (x - t[j][from]) / (t[j + 1][from] - t[j][from]) * (t[j + 1][!from] - t[j][!from]);
}

// The energy between two charges, over that of the capacity at one volt
static double energy(const cell_t *c, double from, double to) {
	double sum = 0.0;
	for (int j = 0; j < 1000; j++) sum += curve(c->ocv, 0, from + (to - from) * (j + 0.5) / 1000.0);
	return sum * (to - from) / 1000.0;
}

static mc_configuration make_conf(BATTERY_TYPE type, float ah, float empty) {
	return (mc_configuration){.si_battery_type = type, .si_battery_cells = CELLS, .si_battery_ah = ah,
		.l_battery_cut_start = CELLS * empty, .l_battery_cut_end = CELLS * empty};
}

static double pack_step(pack_t *p, double i, double dt) {
	p->i1 += (i - p->i1) * dt / 20.0;
	p->i2 += (i - p->i2) * dt / 400.0;
	p->q -= i * dt / p->ah / 3600.0;
	return CELLS * (curve(p->cell->ocv, 0, p->q) - p->r_cell * (i + 0.5 * p->i1 + 0.9 * p->i2));
}

static bool sample_pack(battery_t *b, const mc_configuration *conf, pack_t *p, double i_true, float i_meas, float dt, bool can, backup_battery_t *kept) {
	backup_battery_t out;
	const bool saved = battery_step(b, conf, pack_step(p, i_true, dt), i_meas, dt, can, kept, &out);
	if (saved) *kept = out;
	return saved;
}

static bool ride_second(battery_t *b, const mc_configuration *conf, pack_t *p, double i_true, float i_meas, bool can, backup_battery_t *kept, double *v_avg) {
	bool saved = false;
	double sum = 0.0;
	for (int j = 0; j < 100; j++) {
		const double v = pack_step(p, i_true, 0.01);
		sum += v;
		backup_battery_t out;
		if (battery_step(b, conf, v, i_meas, 0.01f, can, kept, &out)) {
			*kept = out;
			saved = true;
		}
	}
	if (v_avg) *v_avg = sum * 0.01;
	return saved;
}

static void second(battery_t *b, float v, float i, float empty) {
	for (int j = 0; j < 100; j++) battery_sample(b, v, i, empty, 0.01f, false);
}

static double burst_current(double ah, int s) {
	// Cruise, burst, regenerative braking and stop
	static const double load[] = {1.0, 1.0, 2.5, 1.2, -0.7, 0.0};
	return 0.8 * ah * load[(s / 20) % 6];
}

// Returns the error of the level in the last rides. The battery has the capacity ah, and set_ah is what is configured.
static double ride(const cell_t *c, double ah, double set_ah, double charge_to, double *capacity, bool steady) {
	const mc_configuration conf = make_conf(c->type, set_ah, c->empty);
	battery_t b = {0};
	backup_battery_t kept = {0};
	// Full is the most that the battery was charged to, within what a cell can hold
	const double empty = curve(c->ocv, 1, c->empty);
	const double full = curve(c->ocv, 1, fmin(fmax(curve(c->ocv, 0, charge_to), c->full), c->top)), all = energy(c, empty, full);
	double sum = 0.0;
	int samples = 0;
	for (int k = 0; k < RIDES; k++) {
		pack_t p = {c, ah, 0.06 / ah, charge_to, 0.0, 0.0};
		const float i0 = steady ? 0.25f * ah : 0.0f;
		b = (battery_t){0};
		sample_pack(&b, &conf, &p, i0, i0, 0.01f, false, &kept);
		for (int s = 0; p.q > 0.1; s++) {
			const double i = steady ? 0.25 * ah : burst_current(ah, s);
			ride_second(&b, &conf, &p, i, i, false, &kept, NULL);
			if (steady && b.esr.est_valid) failed++;
			if (k >= RIDES - 3) {
				const double off = b.level - (p.q > empty ? fmin(energy(c, empty, p.q) / all, 1.0) : 0.0);
				sum += off * off;
				samples++;
			}
		}
	}
	*capacity = 0.0;
	const int percent[2][BATTERY_BANDS] = {{4, 8, 10, 16, 17, 19, 18, 8}, {6, 10, 10, 11, 25, 15, 18, 5}}; // See battery.c
	for (int j = 0; j < BATTERY_BANDS; j++) *capacity += percent[c->type != BATTERY_TYPE_LIION_3_0__4_2][j] * 0.01 * exp(b.x[j] + b.x[BATTERY_BANDS]) * set_ah / ah;
	return sqrt(sum / samples);
}

static void simulate_events(const cell_t *c) {
	mc_configuration conf = make_conf(c->type, 10.0f, c->empty), other = conf;
	pack_t p = {c, 10.0, 0.06 / 10.0, 1.0, 0.0, 0.0}, sag = {c, 10.0, 0.03, 1.0, 0.0, 0.0};
	battery_t b = {0}, loaded = {0}, heavy = {0};
	backup_battery_t kept = {0}, sag_kept = {0}, out;
	bool saved = false;
	double v_avg;

	// Empty backup record must be ignored even if checksum collides.
	battery_init(&b, c->type, 20, 58.69f, 78, 0, &kept);
	check(!b.learned && b.x[0] == 0, "empty backup ignored", b.learned);
	// Booting under load matches resting anchor, and uneven intervals weight current properly.
	b = (battery_t){0};
	sample_pack(&b, &conf, &p, 0.0, 0.0f, 0.01f, false, &kept);
	battery_init(&loaded, b.type, b.cells, b.ah, pack_step(&p, 0.0, 0.0) - b.esr.r_ohm * 10, 10, &kept);
	check(fabsf(loaded.start - b.start) < .0001f, "start under load, V per cell", loaded.start);
	for (int j = 0; j < 50; j++) {
		sample_pack(&loaded, &conf, &p, 4.0, 4.0f, 0.005f, false, &kept);
		sample_pack(&loaded, &conf, &p, 8.0, 8.0f, 0.015f, false, &kept);
	}
	check(fabsf(loaded.taken * 36000 - 7) < .001f, "weighted current, A s", loaded.taken * 36000);
	// Ride until ESR converges, then verify firmware save/restore and pack-change handling.
	p = (pack_t){c, 10.0, 0.06 / 10.0, 1.0, 0.0, 0.0};
	b = (battery_t){0};
	for (int s = 0; s < 600; s++) saved |= ride_second(&b, &conf, &p, burst_current(p.ah, s), burst_current(p.ah, s), false, &kept, NULL);
	check(saved && b.learned && kept.full != 0 && kept.q != 0, "saved backup record", kept.q);
	check(b.esr.est_valid && fabsf(b.esr.r_ohm - CELLS * p.r_cell) < 0.01f, "ESR from simulated ride, ohm", b.esr.r_ohm);
	battery_init(&loaded, c->type, CELLS, 10, CELLS * (b.last_v + .001f), 0, &kept);
	check(fabsf(loaded.start - b.last_v) < 0.01f, "restore the predicted voltage", loaded.start);
	loaded = (battery_t){0};
	saved = battery_step(&loaded, &conf, pack_step(&p, 0.0, 0.0), NAN, .01f, true, &kept, &out);
	check(loaded.learned && loaded.missing && !saved, "restore without complete pack current", loaded.level);
	other.si_battery_ah = 5;
	battery_step(&loaded, &other, pack_step(&p, 0.0, 0.0), 0, .01f, false, &kept, &out);
	check(!loaded.learned && !loaded.missing && loaded.ah == 5, "new pack ignores old record", loaded.ah);
	// Unmetered external charge starting and ending halfway through a 1 s window.
	for (int k = 0; k < 50; k++) sample_pack(&b, &conf, &p, 5.0, 5.0f, 0.01f, false, &kept);
	battery_t before = b;
	for (int s = 0; s < 300; s++) ride_second(&b, &conf, &p, -0.4 * p.ah, 0.0f, false, &kept, NULL);
	check(!memcmp(b.x, before.x, (BATTERY_BANDS + 1) * sizeof(float)) && !memcmp(b.p, before.p, (BATTERY_BANDS + 1) * sizeof(float)),
			"unchanged capacity during external charge", b.x[BATTERY_BANDS] - before.x[BATTERY_BANDS]);
	for (int k = 0; k < 50; k++) sample_pack(&b, &conf, &p, 5.0, 5.0f, 0.01f, false, &kept);
	check(b.start == before.start && b.taken > before.taken, "count mixed window without reanchoring", b.taken);
	ride_second(&b, &conf, &p, 5.0, 5.0f, false, &kept, &v_avg);
	check(b.taken < .001f && fabsf(b.start * CELLS - (v_avg + 5.0 * b.esr.r_ohm)) < .005f, "new anchor after charging", b.start);
	// Heavy-sag pack sheds most polarization during rest before resuming under load.
	for (int s = 0; s < 1230; s++) {
		const double i = s < 30 ? (s % 10 < 5 ? 5.0 : 15.0) : (s % 20 < 10 ? 8.0 : 12.0);
		ride_second(&heavy, &conf, &sag, i, i, false, &sag_kept, NULL);
	}
	for (int s = 0; s < 480; s++) ride_second(&heavy, &conf, &sag, 0.0, 0.0f, false, &sag_kept, NULL);
	const float last_v = heavy.last_v;
	second(&heavy, CELLS * last_v - 5.0f * heavy.esr.r_ohm, 5.0f, conf.l_battery_cut_end);
	check(heavy.loss > 0.25f && fabsf(heavy.start - last_v - .016f) < .001f, "bounded recovery after heavy sag", heavy.start - last_v);
	// Missing CAN pack current falls back to voltage without touching learned state or backup.
	const backup_battery_t saved_kept = kept;
	before = b;
	for (int s = 0; s < 200; s++) ride_second(&b, &conf, &p, 5.0, NAN, true, &kept, NULL);
	check(before.learned && b.missing && b.level < before.level && !memcmp(&kept, &saved_kept, sizeof(kept)),
			"voltage fallback preserves backup", b.level);
	check(!memcmp(b.x, before.x, sizeof(b.x)) && !b.esr.est_valid, "no fit with incomplete current", b.esr.est_valid);
	ride_second(&b, &conf, &p, 0.0, 0.0f, false, &kept, NULL);
	check(!b.missing && isfinite(b.level), "current restored", b.level);
	// Uncorrelated voltage ripple produces a poor ESR fit that still blocks steady-current learning.
	other.si_battery_ah = 6, loaded = (battery_t){0}, kept = (backup_battery_t){0};
	for (int t = 0; t < 20; t++) for (int k = 0; k < 100; k++) battery_step(&loaded, &other, 40.0f + (t % 3 ? .05f : -.05f), t % 2 ? 10 : 1, .01f, false, &kept, &out);
	for (int t = 0; t < 600; t++) ride_second(&loaded, &other, &p, 2.5, 2.5f, false, &kept, NULL);
	check(loaded.esr.poor_fit && loaded.x[BATTERY_BANDS] == 0.0f, "poor fit blocks steady learning", loaded.x[BATTERY_BANDS]);
}

int main(void) {
	for (int n = 0; n < sizeof(cells) / sizeof(cells[0]); n++) {
		const cell_t *c = &cells[n];
		double cap;
		printf("%s\n", c->name);
		double rms = ride(c, 10.0, 10.0, 1.0, &cap, false);
		check(rms < c->max_rms, "level error, capacity set right", rms);
		rms = ride(c, 10.0, 20.0, 1.0, &cap, false);
		check(rms < c->max_rms, "level error, capacity set twice as large", rms);
		check(fabs(cap - 1.0) < 0.1, "learned capacity over the real one", cap);
		rms = ride(c, 10.0, 5.0, 1.0, &cap, false);
		check(rms < c->max_rms, "level error, capacity set to half", rms);
		check(fabs(cap - 1.0) < 0.1, "learned capacity over the real one", cap);
		rms = ride(c, 10.0, 10.0, 0.7, &cap, false);
		check(rms < c->max_part, "level error, only charged to 70 %", rms);
		if (c->type == BATTERY_TYPE_LIION_3_0__4_2) {
			rms = ride(c, 10.0, 6.0, 1.0, &cap, true);
			check(rms < c->max_rms && fabs(cap - 1.0) < 0.1, "steady current learns capacity", cap);
			simulate_events(c);
		}
		// Kept data is only used with the settings that it belongs to
		battery_t b, b2;
		backup_battery_t kept, none = {0};
		const float v = CELLS * curve(c->ocv, 0, 0.5);
		battery_init(&b, c->type, CELLS, 10.0, v, 0, &none);
		b.x[4] = 0.4, b.p[4] = 0.01, b.full = c->top, b.learned = true;
		battery_keep(&b, &kept);
		battery_init(&b2, c->type, CELLS, 10.0, v, 0, &kept);
		check(fabs(b2.x[4] - 0.4) < 0.02, "kept band", b2.x[4]);
		check(fabs(sqrt(b2.p[4]) - 0.114) < 0.01, "and its sigma, with what a restart adds", sqrt(b2.p[4]));
		check(fabs(b2.full - b.full) < 0.0011, "kept voltage of a full battery, off by", b2.full - b.full);
		// Charged to less than the time before, but more than the first voltage shown as full
		const float less = 0.5 * (c->full + c->top);
		battery_init(&b2, c->type, CELLS, 10.0, CELLS * less, 0, &kept);
		check(b2.full < b.full && b2.full > less, "voltage of a full battery, falls by", b.full - b2.full);
		// The default settings after a firmware update
		backup_battery_t updated = kept;
		battery_init(&b2, BATTERY_TYPE_LIION_3_0__4_2, 3, 6.0, v, 0, &updated);
		for (int s = 0; s < 600; s++) second(&b2, v, 0.05, 9.0), battery_keep(&b2, &updated);
		check(!memcmp(&updated, &kept, sizeof(kept)), "kept over a firmware update", !memcmp(&updated, &kept, sizeof(kept)));
		// Another battery that is used
		for (int s = 0; s < 600; s++) second(&b2, v, 1.0, 9.0), battery_keep(&b2, &updated);
		battery_init(&b2, c->type, CELLS, 10.0, v, 0, &updated);
		check(b2.x[4] == 0.0, "replaced by another battery", b2.x[4]);
		// A stored value of zero represents 7% of the battery capacity, regardless of chemistry.
		const double part = c->type == BATTERY_TYPE_LIION_3_0__4_2 ? 0.17 : 0.25;
		check(fabs((0.07 * exp(kept.x[4] * 0.025)) / (part * exp(0.4)) - 1.0) < 0.02, "kept part of the capacity in a band", 0.07 * exp(kept.x[4] * 0.025));
		// The voltage settles after charging, before there was any load
		battery_init(&b2, c->type, CELLS, 10.0, CELLS * c->top, 0, &none);
		for (int s = 0; s < 1200; s++) second(&b2, CELLS * (c->top - 0.04 * (1.0 - exp(-s / 90.0))), 0.0, CELLS * c->empty);
		check(fabs(b2.x[7] + b2.x[BATTERY_BANDS]) < 0.01, "learned while the voltage settles", b2.x[7] + b2.x[BATTERY_BANDS]);
		battery_init(&b2, c->type, CELLS, 12.0, v, 0, &kept);
		check(b2.x[4] == 0.0, "starts new with other settings", b2.x[4]);
		battery_init(&b2, c->type, 18, 13.1, v, 0, &none);
		check(b2.p[0] > 0.1, "sigma of a band when nothing was kept", sqrt(b2.p[0]));
	}
	printf(failed ? "%d FAILED\n" : "All passed\n", failed);
	return failed != 0;
}
