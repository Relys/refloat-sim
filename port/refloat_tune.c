// SPDX-License-Identifier: GPL-3.0-or-later
// Set Refloat parameters by name, the way VESC Tool does: get_cfg -> edit -> set_cfg.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "conf/confparser.h"
#include "sim.h"
#include "sim_conftable.h"

static const SimCfgField *find(const char *name, size_t len) {
    for (int i = 0; i < sim_cfg_field_count; i++) {
        if (strlen(sim_cfg_fields[i].name) == len && !strncmp(sim_cfg_fields[i].name, name, len)) {
            return &sim_cfg_fields[i];
        }
    }
    return NULL;
}

static bool read_cfg_as(RefloatConfig *cfg, bool defaults) {
    static uint8_t buf[1024];
    if (!g_fw.cfg_get || g_fw.cfg_get(buf, defaults) <= 0) {
        return false;
    }
    return confparser_deserialize_refloatconfig(buf, cfg);
}

static bool read_cfg(RefloatConfig *cfg) {
    return read_cfg_as(cfg, false);
}

static double field_value(const RefloatConfig *cfg, const SimCfgField *f) {
    const uint8_t *p = (const uint8_t *) cfg + f->offset;
    if (f->kind == SIM_CFG_FLOAT) {
        return f->size == sizeof(double) ? *(const double *) p : *(const float *) p;
    }
    double v = NAN;
    switch (f->size) {
    case 1: v = f->is_signed ? *(const int8_t *) p : *(const uint8_t *) p; break;
    case 2: v = f->is_signed ? *(const int16_t *) p : *(const uint16_t *) p; break;
    case 4: v = f->is_signed ? *(const int32_t *) p : *(const uint32_t *) p; break;
    }
    return f->kind == SIM_CFG_BOOL && isfinite(v) ? (v != 0) : v;
}

// One field set to v, as it can arrive at Refloat: a number on its serialized step (rounded to
// the nearest) and in the range its encoding holds (clamped, not wrapped round), a bool 0 or 1,
// an enum one of its names' indices (anything else is refused, not stored: Refloat indexes its
// colour and animation tables with these).
static bool put_field(RefloatConfig *cfg, const SimCfgField *f, double v) {
    uint8_t *p = (uint8_t *) cfg + f->offset;
    if (!isfinite(v)) {
        return false;
    }
    if (f->kind == SIM_CFG_FLOAT) {
        if (f->tx_scale > 0.0) {
            // (sent as (int) (value * scale): a truncation, so the value stored is a quarter step
            // past the one wanted, away from zero, and lands on it exactly; and snapped again, it
            // stays where it is)
            double q = round(fmin(fmax(v, f->tx_lo), f->tx_hi) * f->tx_scale);
            v = (q + (q < 0.0 ? -0.25 : 0.25)) / f->tx_scale;
        }
        if (f->size == sizeof(double)) *(double *) p = v;
        else *(float *) p = (float) v;
        return true;
    }
    long long iv;  // (long is 32 bits in the WebAssembly build: a uint32's top half wouldn't fit)
    if (f->kind == SIM_CFG_BOOL) {
        iv = fabs(v) >= 0.5;
    } else if (f->kind == SIM_CFG_ENUM) {
        if (v < -0.5 || v >= f->n_enum - 0.5) {
            return false;
        }
        iv = llround(v);
    } else {
        // (and what the C field holds, whatever the XML says)
        double bits = 8.0 * (double) f->size, lo, hi;
        lo = f->is_signed ? -ldexp(1.0, (int) bits - 1) : 0.0;
        hi = f->is_signed ? ldexp(1.0, (int) bits - 1) - 1.0 : ldexp(1.0, (int) bits) - 1.0;
        iv = llround(fmin(fmax(v, fmax(lo, f->tx_lo)), fmin(hi, f->tx_hi)));
    }
    switch (f->size) {
    case 1: *(uint8_t *) p = (uint8_t) iv; return true;
    case 2: *(uint16_t *) p = (uint16_t) iv; return true;
    case 4: *(uint32_t *) p = (uint32_t) iv; return true;
    }
    return false;
}

// Serialize and hand to Refloat's set_cfg, every scaled number first put back on its step: one
// read back as 990 / 100.0f is 9.8999996, and Refloat's serializer truncates (int) (x * 100) to
// 989, so a get_cfg -> set_cfg round trip with nothing edited would walk settings down a step.
static void snap_steps(RefloatConfig *cfg) {
    for (int i = 0; i < sim_cfg_field_count; i++) {
        const SimCfgField *f = &sim_cfg_fields[i];
        if (f->kind == SIM_CFG_FLOAT && f->tx_scale > 0.0) {
            put_field(cfg, f, field_value(cfg, f));
        }
    }
}

static bool write_cfg(RefloatConfig *cfg) {
    snap_steps(cfg);
    static uint8_t buf[1024];
    confparser_serialize_refloatconfig(buf, cfg);
    return g_fw.cfg_set && g_fw.cfg_set(buf);
}

float sim_refloat_get(const char *name) {
    const SimCfgField *f = find(name, strlen(name));
    RefloatConfig cfg;
    if (!f || !read_cfg(&cfg)) {
        return NAN;
    }
    return (float) field_value(&cfg, f);
}

bool sim_refloat_set(const char *assignment) {
    const char *eq = strchr(assignment, '=');
    if (!eq) {
        fprintf(stderr, "[sim] --set expects name=value, got '%s'\n", assignment);
        return false;
    }
    const SimCfgField *f = find(assignment, (size_t) (eq - assignment));
    if (!f) {
        fprintf(stderr, "[sim] unknown Refloat parameter '%.*s'\n", (int) (eq - assignment),
                assignment);
        return false;
    }
    RefloatConfig cfg;
    if (!read_cfg(&cfg)) {
        fprintf(stderr, "[sim] could not read Refloat config\n");
        return false;
    }
    char *stop;
    double v = strtod(eq + 1, &stop);
    if (stop == eq + 1 || !put_field(&cfg, f, v)) {
        fprintf(stderr, "[sim] bad value for %s: '%s'%s\n", f->name, eq + 1,
                f->kind == SIM_CFG_ENUM ? " (an enum: 0 to its last name's index)" : "");
        return false;
    }
    if (!write_cfg(&cfg)) {
        fprintf(stderr, "[sim] Refloat rejected the config\n");
        return false;
    }
    return true;
}

int sim_refloat_set_many(const char *lines) {
    RefloatConfig cfg;
    if (!read_cfg(&cfg)) {
        return -1;
    }
    int n = 0;
    for (const char *l = lines; *l;) {
        const char *end = strchr(l, '\n');
        size_t len = end ? (size_t) (end - l) : strlen(l);
        const char *eq = memchr(l, '=', len);
        if (eq) {
            const SimCfgField *f = find(l, (size_t) (eq - l));
            char num[64];
            size_t vl = len - (size_t) (eq + 1 - l);
            if (f && vl > 0 && vl < sizeof(num)) {
                memcpy(num, eq + 1, vl);
                num[vl] = 0;
                char *stop;
                double v = strtod(num, &stop);
                if (stop != num && isfinite(v) && put_field(&cfg, f, v)) n++;
            }
        }
        if (!end) break;
        l = end + 1;
    }
    if (!write_cfg(&cfg)) {
        return -1;
    }
    return n;
}

const char *sim_refloat_json(bool defaults) {
    static char js[12288];
    RefloatConfig cfg;
    if (!read_cfg_as(&cfg, defaults)) {
        return "{}";
    }
    size_t o = 0;
    js[o++] = '{';
    for (int i = 0; i < sim_cfg_field_count && o < sizeof(js) - 80; i++) {
        const SimCfgField *f = &sim_cfg_fields[i];
        double v = field_value(&cfg, f);
        o += (size_t) snprintf(js + o, sizeof(js) - o, "%s\"%s\":%.9g", i ? "," : "", f->name, isfinite(v) ? v : 0.0);
    }
    snprintf(js + o, sizeof(js) - o, "}");
    return js;
}

// The sim's board has LED strips wired to the controller (a status bar and front and rear light
// bars, laid out as Refloat's defaults have them: 10 / 20 / 20 LEDs on one chain), so on a first
// boot (nothing stored yet) its flash holds Refloat's defaults with LED control on, as a board
// set up with lights would. Refloat sets its strips up only when it boots, so this has to be
// there before it reads its config. Its defaults (VESC Tool's "restore defaults") stay stock.
bool sim_refloat_seed_board(void) {
    if (sim_eeprom_written()) {
        return false;
    }
    RefloatConfig cfg;
    memset(&cfg, 0, sizeof(cfg));  // (as Refloat's own: its Data is zeroed before the defaults)
    confparser_set_defaults_refloatconfig(&cfg);
    if (cfg.hardware.leds.mode == LED_MODE_OFF) {
        cfg.hardware.leds.mode = LED_MODE_INTERNAL;
    }
    snap_steps(&cfg);  // (so Refloat boots on just the values its defaults are)
    static uint32_t words[(SERIALIZED_CONFIG_LENGTH + 3) / 4 + 1];
    memset(words, 0, sizeof(words));
    int32_t n = confparser_serialize_refloatconfig((uint8_t *) words, &cfg);
    sim_eeprom_store_words(words, (int) ((n + 3) / 4));
    return true;
}
