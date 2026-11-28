// SPDX-License-Identifier: GPL-3.0-or-later
// Refloat config fields by name (table generated from settings.xml by tools/gen_conf.py),
// plus helpers that change a live config through Refloat's own get_cfg/set_cfg path.
#ifndef SIM_CONFTABLE_H
#define SIM_CONFTABLE_H

#include <stdbool.h>
#include <stddef.h>

// (as settings.xml types them: an enum is an index into its names, e.g. an LED colour or mode)
typedef enum { SIM_CFG_FLOAT, SIM_CFG_INT, SIM_CFG_BOOL, SIM_CFG_ENUM } SimCfgKind;

typedef struct {
    const char *name;   // e.g. "mahony_kp", "atr.strength_up"
    SimCfgKind kind;
    size_t offset;      // in RefloatConfig
    size_t size;        // bytes
    int is_signed;
    int n_enum;         // SIM_CFG_ENUM: how many names (valid values 0 .. n_enum - 1)
    // how it's serialized (settings.xml's vTx): as round(value * tx_scale) in an integer that
    // holds tx_lo .. tx_hi (in value units); tx_scale 0: as a float, unscaled
    double tx_scale, tx_lo, tx_hi;
} SimCfgField;

extern const SimCfgField sim_cfg_fields[];
extern const int sim_cfg_field_count;

// "name=value": reads Refloat's current config, edits the field, writes it back via set_cfg.
// Returns false (with a message on stderr) for unknown names or if Refloat rejects it.
bool sim_refloat_set(const char *assignment);
// Current value of a field (as float), NAN if unknown.
float sim_refloat_get(const char *name);
// Many "name=value" lines at once (the in-page editor, an imported VESC Tool file): one get_cfg,
// every known field edited, one set_cfg. Unknown names are skipped. -> how many were applied,
// or -1 if Refloat's config couldn't be read or it rejected the result.
int sim_refloat_set_many(const char *lines);
// Every field as JSON {"name": value, ...}: the live config, or Refloat's defaults.
const char *sim_refloat_json(bool defaults);
// Before Refloat boots: if its flash is empty, store its defaults with the sim board's LED strips
// switched on (Refloat sets its strips up at boot only). -> whether it did (the board's first boot)
bool sim_refloat_seed_board(void);

#endif
