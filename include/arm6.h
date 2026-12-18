#ifndef ARM6_H
#define ARM6_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
#define ARM6_AXES 6
#define ARM6_FRAME_CAP 96
enum { ARM6_OK=0, ARM6_EINVAL=-1, ARM6_ERANGE=-2, ARM6_EIO=-3,
       ARM6_ETIMEOUT=-4, ARM6_EPROTO=-5, ARM6_ENOTSUP=-6, ARM6_ECONFIG=-7 };
typedef enum {
 ARM6_MOVE, ARM6_READ_POSITION, ARM6_TORQUE_OFF, ARM6_TORQUE_ON,
 ARM6_SET_ID, ARM6_SET_BAUD, ARM6_SET_BOOT_POSITION, ARM6_DISABLE_BOOT_POSITION,
 ARM6_RESTORE_BOOT_POSITION, ARM6_STOP, ARM6_PAUSE, ARM6_CONTINUE,
 ARM6_READ_TELEMETRY, ARM6_READ_VERSION, ARM6_SET_CENTER,
 ARM6_SET_MIN, ARM6_SET_MAX, ARM6_SET_MODE, ARM6_SET_STALL_PROTECTION,
 ARM6_FACTORY_RESET, ARM6_FACTORY_RESET_KEEP_ID, ARM6_SET_TEMPERATURE_LIMIT
} arm6_command_t;
typedef enum { ARM6_REPLY_ACK, ARM6_REPLY_POSITION, ARM6_REPLY_ID,
               ARM6_REPLY_TELEMETRY, ARM6_REPLY_VERSION } arm6_reply_kind_t;
typedef struct {
 arm6_reply_kind_t kind;
 unsigned id, position;
 /* Temperature scale is undocumented: preserve the four digits as raw value. */
 unsigned temperature_raw;
 double voltage;
 char version[32];
} arm6_reply_t;
typedef struct {
 void *context;
 /* write_all/flush_input: 0 on success, negative ARM6_* error on failure. */
 int (*write_all)(void *, const char *, size_t, unsigned timeout_ms);
 /* read_line: length excluding terminator, negative ARM6_* on failure. */
 int (*read_line)(void *, char *, size_t, unsigned timeout_ms);
 int (*flush_input)(void *);
 unsigned timeout_ms;
} arm6_bus_t;
typedef struct {
 unsigned id;
 double degree_min, degree_max;
 unsigned pulse_min, pulse_max;
 int reversed;
} arm6_axis_t;
/* Protocol formatting returns number of bytes, or a negative ARM6_* error.
 * Only CR LF terminators are emitted. ID 255 is broadcast; do not query it.
 * Format validation permits raw P values 0000..9999: the actual hardware
 * limits MUST come from calibration. Duration is 0..50000 ms. */
int arm6_format_command(char *out, size_t cap, unsigned id,
                        arm6_command_t cmd, unsigned value, unsigned duration_ms);
int arm6_parse_reply(const char *line, arm6_reply_t *reply);
/* Send once, no automatic retry; movement and broadcast commands have no ACK.
 * For other commands parse and check expected reply, including query ID.
 * Bus is deliberately not thread safe; caller serializes transactions. */
int arm6_execute(arm6_bus_t *bus, unsigned id, arm6_command_t cmd,
                 unsigned value, unsigned duration_ms, arm6_reply_t *reply);
int arm6_validate_axes(const arm6_axis_t axes[ARM6_AXES]);
int arm6_angle_to_position(const arm6_axis_t *axis, double angle, unsigned *position);
int arm6_position_to_angle(const arm6_axis_t *axis, unsigned position, double *angle);
int arm6_move_axis(arm6_bus_t *bus, const arm6_axis_t *axis, double angle, unsigned ms);
/* Validate every axis/target before sending. Sequential sends, not synchronized. */
int arm6_move_all(arm6_bus_t *bus, const arm6_axis_t axes[ARM6_AXES],
                  const double angles[ARM6_AXES], unsigned ms);
const char *arm6_error_string(int error);
#ifdef __cplusplus
}
#endif
#endif
