#include "arm6.h"
#include "arm6_config.h"
#ifdef ARM6_HAS_LINUX_SERIAL
#include "arm6_serial.h"
#endif
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    const arm6_config_t *config;
    unsigned positions[ARM6_AXES];
    char reply[ARM6_FRAME_CAP];
} simulator_t;

static int sim_flush(void *context) {
    simulator_t *sim = context;
    sim->reply[0] = '\0';
    return ARM6_OK;
}

static int sim_write(void *context, const char *data, size_t length,
                     unsigned timeout_ms) {
    simulator_t *sim = context;
    (void)timeout_ms;
    char frame[ARM6_FRAME_CAP];
    if (length >= sizeof frame) return ARM6_EINVAL;
    memcpy(frame, data, length);
    frame[length] = '\0';
    printf("SIM TX %.*s\\r\\n\n", (int)strcspn(frame, "\r\n"), frame);
    unsigned id = 0;
    int offset = 0;
    if (sscanf(frame, "#%uP%n", &id, &offset) != 1 || offset == 0)
        return ARM6_EPROTO;
    if (id == 255) return ARM6_OK;
    for (size_t i = 0; i < ARM6_AXES; ++i) {
        if (sim->config->axes[i].id != id) continue;
        if (strncmp(frame + offset, "RAD", 3) == 0) {
            snprintf(sim->reply, sizeof sim->reply, "#%03uP%04u", id, sim->positions[i]);
        } else {
            unsigned position = 0, duration = 0;
            if (sscanf(frame + offset, "%uT%u", &position, &duration) == 2)
                sim->positions[i] = position;
            else
                snprintf(sim->reply, sizeof sim->reply, "#OK");
        }
        return ARM6_OK;
    }
    return ARM6_ETIMEOUT;
}

static int sim_read(void *context, char *line, size_t capacity,
                    unsigned timeout_ms) {
    simulator_t *sim = context;
    (void)timeout_ms;
    size_t n = strlen(sim->reply);
    if (!n) return ARM6_ETIMEOUT;
    if (n >= capacity) return ARM6_EPROTO;
    memcpy(line, sim->reply, n + 1);
    sim->reply[0] = '\0';
    return (int)n;
}

static void usage(FILE *out) {
    fputs("Usage: arm6_cli [--config FILE] [--simulate | --hardware] COMMAND\n"
          "  status                         Read all six positions\n"
          "  move AXIS ANGLE [MS]            Move axis 1..6\n"
          "  pose A1 A2 A3 A4 A5 A6 [MS]     Send six sequential targets\n"
          "  stop                           Broadcast immediate stop\n"
          "Default: --simulate, --config config/arm6.conf.\n"
          "Hardware movement requires verified calibration (calibrated=1).\n"
          "Opening a connection sends no motion. A pose is not synchronized.\n", out);
}

static int parse_unsigned(const char *text, unsigned maximum, unsigned *value) {
    if (!text || !*text) return ARM6_EINVAL;
    for (const char *p = text; *p; ++p)
        if (*p < '0' || *p > '9') return ARM6_EINVAL;
    errno = 0;
    char *end;
    unsigned long number = strtoul(text, &end, 10);
    if (errno || *end || number > maximum) return ARM6_ERANGE;
    *value = (unsigned)number;
    return ARM6_OK;
}

static int parse_angle(const char *text, double *value) {
    if (!text || !*text) return ARM6_EINVAL;
    errno = 0;
    char *end;
    double number = strtod(text, &end);
    if (errno || end == text || *end || !isfinite(number)) return ARM6_EINVAL;
    *value = number;
    return ARM6_OK;
}

int main(int argc, char **argv) {
    const char *config_path = "config/arm6.conf";
    int hardware = 0, mode_seen = 0, argument = 1;
    while (argument < argc && strncmp(argv[argument], "--", 2) == 0) {
        if (strcmp(argv[argument], "--help") == 0) { usage(stdout); return 0; }
        if (strcmp(argv[argument], "--config") == 0 && argument + 1 < argc) {
            config_path = argv[++argument];
        } else if (strcmp(argv[argument], "--hardware") == 0 ||
                   strcmp(argv[argument], "--simulate") == 0) {
            if (mode_seen) { fputs("Choose one execution mode.\n", stderr); return 2; }
            hardware = strcmp(argv[argument], "--hardware") == 0;
            mode_seen = 1;
        } else { usage(stderr); return 2; }
        ++argument;
    }
    if (argument == argc) { usage(stderr); return 2; }
    const char *command = argv[argument++];
    int remaining = argc - argument;
    enum { CMD_STATUS, CMD_MOVE, CMD_POSE, CMD_STOP } action;
    if (strcmp(command, "status") == 0 && remaining == 0) action = CMD_STATUS;
    else if (strcmp(command, "move") == 0 && (remaining == 2 || remaining == 3)) action = CMD_MOVE;
    else if (strcmp(command, "pose") == 0 && (remaining == 6 || remaining == 7)) action = CMD_POSE;
    else if (strcmp(command, "stop") == 0 && remaining == 0) action = CMD_STOP;
    else { usage(stderr); return 2; }

    arm6_config_t config;
    char detail[256];
    int result = arm6_config_load(config_path, &config, detail, sizeof detail);
    if (result < 0) { fprintf(stderr, "Config: %s\n", detail); return 2; }
    unsigned axis = 0, duration = config.duration_ms;
    double angles[ARM6_AXES] = {0};
    if (action == CMD_MOVE) {
        if (parse_unsigned(argv[argument], ARM6_AXES, &axis) < 0 || axis == 0 ||
            parse_angle(argv[argument + 1], &angles[0]) < 0 ||
            (remaining == 3 && parse_unsigned(argv[argument + 2], 50000, &duration) < 0)) {
            fputs("Invalid axis, finite angle, or duration (0..50000 ms).\n", stderr); return 2;
        }
        unsigned position;
        result = arm6_angle_to_position(&config.axes[axis - 1], angles[0], &position);
    } else if (action == CMD_POSE) {
        for (size_t i = 0; i < ARM6_AXES; ++i) {
            unsigned position;
            if (parse_angle(argv[argument + (int)i], &angles[i]) < 0 ||
                arm6_angle_to_position(&config.axes[i], angles[i], &position) < 0) {
                fputs("All six pose targets must be finite and within configured limits.\n", stderr);
                return 2;
            }
        }
        if (remaining == 7 && parse_unsigned(argv[argument + 6], 50000, &duration) < 0) {
            fputs("Duration must be 0..50000 ms.\n", stderr); return 2;
        }
    }
    if (result < 0) { fprintf(stderr, "Target: %s\n", arm6_error_string(result)); return 2; }
    if (hardware && (action == CMD_MOVE || action == CMD_POSE) && !config.calibrated) {
        fputs("Hardware motion blocked: verify axis calibration and set calibrated=1.\n", stderr);
        return 2;
    }

    simulator_t sim;
    memset(&sim, 0, sizeof sim);
    sim.config = &config;
    for (size_t i = 0; i < ARM6_AXES; ++i)
        sim.positions[i] = (config.axes[i].pulse_min + config.axes[i].pulse_max) / 2;
    arm6_bus_t bus = {&sim, sim_write, sim_read, sim_flush, config.timeout_ms};
#ifdef ARM6_HAS_LINUX_SERIAL
    arm6_serial_t serial = {.fd = -1};
    if (hardware) {
        result = arm6_serial_open(&serial, config.device, config.baud);
        if (result < 0) {
            fprintf(stderr, "Open %s at %u baud: %s\n", config.device, config.baud, arm6_error_string(result));
            return 1;
        }
        bus = arm6_serial_bus(&serial, config.timeout_ms);
    }
#else
    if (hardware) { fputs("Hardware serial support requires Linux.\n", stderr); return 1; }
#endif
    if (!hardware) puts("SIMULATION: no serial device opened; positions are synthetic.");
    if (action == CMD_STATUS) {
        for (size_t i = 0; i < ARM6_AXES; ++i) {
            arm6_reply_t reply;
            result = arm6_execute(&bus, config.axes[i].id, ARM6_READ_POSITION, 0, 0, &reply);
            if (result < 0) { fprintf(stderr, "Axis %zu (ID %u): ", i + 1, config.axes[i].id); break; }
            double angle;
            int mapped = arm6_position_to_angle(&config.axes[i], reply.position, &angle);
            if (mapped < 0)
                printf("axis=%zu id=%u P=%04u angle=outside-configured-range\n", i + 1, config.axes[i].id, reply.position);
            else
                printf("axis=%zu id=%u P=%04u angle=%.2f deg%s\n", i + 1, config.axes[i].id,
                       reply.position, angle, config.calibrated ? "" : " (unverified mapping)");
        }
    } else if (action == CMD_MOVE) {
        result = arm6_move_axis(&bus, &config.axes[axis - 1], angles[0], duration);
    } else if (action == CMD_POSE) {
        result = arm6_move_all(&bus, config.axes, angles, duration);
        if (result < 0) fputs("Pose interrupted: earlier axes may already be moving.\n", stderr);
    } else {
        result = arm6_execute(&bus, 255, ARM6_STOP, 0, 0, NULL);
    }
#ifdef ARM6_HAS_LINUX_SERIAL
    if (hardware) arm6_serial_close(&serial);
#endif
    if (result < 0) { fprintf(stderr, "%s\n", arm6_error_string(result)); return 1; }
    if (action != CMD_STATUS)
        puts(hardware ? "Command sent; protocol provides no motion/stop acknowledgement."
                      : "Simulated command complete.");
    return 0;
}
