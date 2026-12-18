#ifndef ARM6_CONFIG_H
#define ARM6_CONFIG_H
#include "arm6.h"
typedef struct {
 char device[256];
 unsigned baud, timeout_ms, duration_ms;
 int calibrated;
 arm6_axis_t axes[ARM6_AXES];
} arm6_config_t;
void arm6_config_defaults(arm6_config_t *config);
/* Strict, fail-closed parser. Returns ARM6_OK or negative error and detail. */
int arm6_config_load(const char *path, arm6_config_t *config, char *error, size_t cap);
int arm6_config_save(const char *path, const arm6_config_t *config);
int arm6_config_validate(const arm6_config_t *config);
#endif
