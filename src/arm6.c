#include "arm6.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int direct_id(unsigned id)
{
    return id >= 1 && id <= 254;
}

static int query_command(arm6_command_t command)
{
    return command == ARM6_READ_POSITION || command == ARM6_READ_TELEMETRY ||
           command == ARM6_READ_VERSION;
}

int arm6_format_command(char *out, size_t cap, unsigned id,
                        arm6_command_t command, unsigned value, unsigned duration_ms)
{
    const char *suffix = NULL;
    char frame[ARM6_FRAME_CAP];
    int length;

    if (!out || !cap) return ARM6_EINVAL;
    if (!direct_id(id) && id != 255) return ARM6_ERANGE;
    if (id == 255 && query_command(command)) return ARM6_EINVAL;

    switch (command) {
    case ARM6_MOVE:
        if (value > 9999 || duration_ms > 50000) return ARM6_ERANGE;
        length = snprintf(frame, sizeof(frame), "#%uP%uT%u\r\n", id, value, duration_ms);
        break;
    case ARM6_SET_ID:
        if (!direct_id(value)) return ARM6_ERANGE;
        length = snprintf(frame, sizeof(frame), "#%uPID%03u\r\n", id, value);
        break;
    case ARM6_SET_BAUD:
        if (value < 1 || value > 8) return ARM6_ERANGE;
        length = snprintf(frame, sizeof(frame), "#%uPBD%u\r\n", id, value);
        break;
    case ARM6_SET_MODE:
        if (value < 1 || value > 8) return ARM6_ERANGE;
        length = snprintf(frame, sizeof(frame), "#%uPMOD%u\r\n", id, value);
        break;
    case ARM6_SET_STALL_PROTECTION:
        /* The device protocol uses 0 for enabled and 1 for disabled. */
        if (value > 1) return ARM6_ERANGE;
        length = snprintf(frame, sizeof(frame), "#%uPSBH=%u\r\n", id, value);
        break;
    case ARM6_SET_TEMPERATURE_LIMIT:
        if (value > 9999) return ARM6_ERANGE;
        length = snprintf(frame, sizeof(frame), "#%uPSTB=%04u\r\n", id, value);
        break;
    default:
        switch (command) {
        case ARM6_READ_POSITION: suffix = "PRAD"; break;
        case ARM6_TORQUE_OFF: suffix = "PULK"; break;
        case ARM6_TORQUE_ON: suffix = "PULR"; break;
        case ARM6_SET_BOOT_POSITION: suffix = "PCSD"; break;
        case ARM6_DISABLE_BOOT_POSITION: suffix = "PCSM"; break;
        case ARM6_RESTORE_BOOT_POSITION: suffix = "PCSR"; break;
        case ARM6_STOP: suffix = "PDST"; break;
        case ARM6_PAUSE: suffix = "PDPT"; break;
        case ARM6_CONTINUE: suffix = "PDCT"; break;
        case ARM6_READ_TELEMETRY: suffix = "PRTE"; break;
        case ARM6_READ_VERSION: suffix = "PVER"; break;
        case ARM6_SET_CENTER: suffix = "PSCK"; break;
        case ARM6_SET_MIN: suffix = "PSMI"; break;
        case ARM6_SET_MAX: suffix = "PSMX"; break;
        case ARM6_FACTORY_RESET: suffix = "PCLE"; break;
        case ARM6_FACTORY_RESET_KEEP_ID: suffix = "PCLE0"; break;
        default: return ARM6_EINVAL;
        }
        length = snprintf(frame, sizeof(frame), "#%u%s\r\n", id, suffix);
        break;
    }
    if (length < 0) return ARM6_EIO;
    if ((size_t)length >= sizeof(frame) || (size_t)length >= cap) return ARM6_ERANGE;
    memcpy(out, frame, (size_t)length + 1);
    return length;
}

static int decimal_digits(const char *text, size_t length, unsigned *value)
{
    size_t i;
    unsigned number = 0;
    if (!length) return 0;
    for (i = 0; i < length; ++i) {
        if (text[i] < '0' || text[i] > '9') return 0;
        number = number * 10 + (unsigned)(text[i] - '0');
    }
    *value = number;
    return 1;
}

static int version_text(const char *text, size_t length)
{
    size_t i, dot = length;
    if (length < 3 || length >= sizeof(((arm6_reply_t *)0)->version)) return 0;
    for (i = 0; i < length; ++i) {
        if (text[i] == '.') {
            if (dot != length) return 0;
            dot = i;
        } else if (text[i] < '0' || text[i] > '9') {
            return 0;
        }
    }
    return dot > 0 && dot + 1 < length;
}

int arm6_parse_reply(const char *line, arm6_reply_t *reply)
{
    arm6_reply_t parsed;
    size_t length;
    unsigned whole, fraction;
    if (!line || !reply) return ARM6_EINVAL;
    length = strlen(line);
    if (length >= ARM6_FRAME_CAP) return ARM6_EPROTO;
    /* Accept the line-reader's unframed result, CR/LF, or the documented '!'. */
    if (length && line[length - 1] == '\n') --length;
    if (length && line[length - 1] == '\r') --length;
    if (length && line[length - 1] == '!') --length;
    memset(&parsed, 0, sizeof(parsed));
    if (length == 3 && memcmp(line, "#OK", 3) == 0) {
        parsed.kind = ARM6_REPLY_ACK;
    } else {
        if (length < 5 || line[0] != '#' ||
            !decimal_digits(line + 1, 3, &parsed.id) || !direct_id(parsed.id))
            return ARM6_EPROTO;
        if (length == 5 && line[4] == 'P') {
            parsed.kind = ARM6_REPLY_ID;
        } else if (length == 9 && line[4] == 'P' &&
                   decimal_digits(line + 5, 4, &parsed.position)) {
            parsed.kind = ARM6_REPLY_POSITION;
        } else if (length == 14 && line[4] == 'T' && line[9] == '-' &&
                   line[12] == '.' && decimal_digits(line + 5, 4, &parsed.temperature_raw) &&
                   decimal_digits(line + 10, 2, &whole) && decimal_digits(line + 13, 1, &fraction)) {
            parsed.kind = ARM6_REPLY_TELEMETRY;
            parsed.voltage = whole + fraction / 10.0;
        } else if (length >= 9 && line[4] == 'P' && line[5] == 'V' &&
                   version_text(line + 6, length - 6)) {
            parsed.kind = ARM6_REPLY_VERSION;
            memcpy(parsed.version, line + 6, length - 6);
            parsed.version[length - 6] = '\0';
        } else {
            return ARM6_EPROTO;
        }
    }
    *reply = parsed;
    return ARM6_OK;
}

int arm6_execute(arm6_bus_t *bus, unsigned id, arm6_command_t command,
                 unsigned value, unsigned duration_ms, arm6_reply_t *reply)
{
    char frame[ARM6_FRAME_CAP], line[ARM6_FRAME_CAP];
    arm6_reply_t parsed;
    arm6_reply_kind_t expected = ARM6_REPLY_ACK;
    unsigned expected_id = id;
    int length, result, needs_reply;
    if (!bus || !bus->write_all) return ARM6_EINVAL;
    length = arm6_format_command(frame, sizeof(frame), id, command, value, duration_ms);
    if (length < 0) return length;
    needs_reply = command != ARM6_MOVE && id != 255;
    if (needs_reply && !bus->read_line) return ARM6_EINVAL;
    if (bus->flush_input) {
        result = bus->flush_input(bus->context);
        if (result != ARM6_OK) return result < 0 ? result : ARM6_EIO;
    }
    result = bus->write_all(bus->context, frame, (size_t)length, bus->timeout_ms);
    if (result != ARM6_OK) return result < 0 ? result : ARM6_EIO;
    if (!needs_reply) return ARM6_OK;

    memset(line, 0, sizeof(line));
    length = bus->read_line(bus->context, line, sizeof(line), bus->timeout_ms);
    if (length < 0) return length;
    if (length == 0 || (size_t)length >= sizeof(line) ||
        memchr(line, '\0', (size_t)length)) return ARM6_EPROTO;
    line[length] = '\0';
    result = arm6_parse_reply(line, &parsed);
    if (result != ARM6_OK) return result;
    switch (command) {
    case ARM6_READ_POSITION: expected = ARM6_REPLY_POSITION; break;
    case ARM6_READ_TELEMETRY: expected = ARM6_REPLY_TELEMETRY; break;
    case ARM6_READ_VERSION: expected = ARM6_REPLY_VERSION; break;
    case ARM6_SET_ID: expected = ARM6_REPLY_ID; expected_id = value; break;
    default: break;
    }
    if (parsed.kind != expected || (expected != ARM6_REPLY_ACK && parsed.id != expected_id))
        return ARM6_EPROTO;
    if (reply) *reply = parsed;
    return ARM6_OK;
}

static int validate_axis(const arm6_axis_t *axis)
{
    if (!axis) return ARM6_EINVAL;
    if (!direct_id(axis->id) || !isfinite(axis->degree_min) || !isfinite(axis->degree_max) ||
        axis->degree_min >= axis->degree_max || !isfinite(axis->degree_max - axis->degree_min) ||
        axis->pulse_min >= axis->pulse_max || axis->pulse_max > 9999 ||
        (axis->reversed != 0 && axis->reversed != 1)) return ARM6_ECONFIG;
    return ARM6_OK;
}

int arm6_validate_axes(const arm6_axis_t axes[ARM6_AXES])
{
    size_t i, j;
    int result;
    if (!axes) return ARM6_EINVAL;
    for (i = 0; i < ARM6_AXES; ++i) {
        result = validate_axis(&axes[i]);
        if (result != ARM6_OK) return result;
        for (j = 0; j < i; ++j)
            if (axes[j].id == axes[i].id) return ARM6_ECONFIG;
    }
    return ARM6_OK;
}

int arm6_angle_to_position(const arm6_axis_t *axis, double angle, unsigned *position)
{
    double fraction, raw;
    int result;
    if (!position || !isfinite(angle)) return ARM6_EINVAL;
    result = validate_axis(axis);
    if (result != ARM6_OK) return result;
    if (angle < axis->degree_min || angle > axis->degree_max) return ARM6_ERANGE;
    fraction = (angle - axis->degree_min) / (axis->degree_max - axis->degree_min);
    if (axis->reversed) fraction = 1.0 - fraction;
    raw = axis->pulse_min + fraction * (axis->pulse_max - axis->pulse_min);
    *position = (unsigned)floor(raw + 0.5);
    return ARM6_OK;
}

int arm6_position_to_angle(const arm6_axis_t *axis, unsigned position, double *angle)
{
    double fraction;
    int result;
    if (!angle) return ARM6_EINVAL;
    result = validate_axis(axis);
    if (result != ARM6_OK) return result;
    if (position < axis->pulse_min || position > axis->pulse_max) return ARM6_ERANGE;
    fraction = (double)(position - axis->pulse_min) / (axis->pulse_max - axis->pulse_min);
    if (axis->reversed) fraction = 1.0 - fraction;
    *angle = axis->degree_min + fraction * (axis->degree_max - axis->degree_min);
    return ARM6_OK;
}

int arm6_move_axis(arm6_bus_t *bus, const arm6_axis_t *axis, double angle, unsigned ms)
{
    unsigned position;
    int result = arm6_angle_to_position(axis, angle, &position);
    if (result != ARM6_OK) return result;
    return arm6_execute(bus, axis->id, ARM6_MOVE, position, ms, NULL);
}

int arm6_move_all(arm6_bus_t *bus, const arm6_axis_t axes[ARM6_AXES],
                  const double angles[ARM6_AXES], unsigned ms)
{
    unsigned positions[ARM6_AXES];
    size_t i;
    int result;
    if (!bus || !bus->write_all || !angles) return ARM6_EINVAL;
    if (ms > 50000) return ARM6_ERANGE;
    result = arm6_validate_axes(axes);
    if (result != ARM6_OK) return result;
    for (i = 0; i < ARM6_AXES; ++i) {
        result = arm6_angle_to_position(&axes[i], angles[i], &positions[i]);
        if (result != ARM6_OK) return result;
    }
    for (i = 0; i < ARM6_AXES; ++i) {
        result = arm6_execute(bus, axes[i].id, ARM6_MOVE, positions[i], ms, NULL);
        if (result != ARM6_OK) return result;
    }
    return ARM6_OK;
}

const char *arm6_error_string(int error)
{
    switch (error) {
    case ARM6_OK: return "success";
    case ARM6_EINVAL: return "invalid argument";
    case ARM6_ERANGE: return "value out of range or output buffer too small";
    case ARM6_EIO: return "input/output failure";
    case ARM6_ETIMEOUT: return "operation timed out";
    case ARM6_EPROTO: return "malformed or unexpected device reply";
    case ARM6_ENOTSUP: return "operation not supported";
    case ARM6_ECONFIG: return "invalid or duplicate axis calibration";
    default: return "unknown error";
    }
}
