#include "arm6.h"

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(condition) do { \
    ++checks; \
    if (!(condition)) { \
        fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #condition); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

static void format_matches(unsigned id, arm6_command_t cmd, unsigned value,
                           unsigned ms, const char *expected)
{
    char frame[ARM6_FRAME_CAP];
    int n = arm6_format_command(frame, sizeof(frame), id, cmd, value, ms);
    CHECK(n == (int)strlen(expected));
    CHECK(strcmp(frame, expected) == 0);
}

static void test_format(void)
{
    static const struct { arm6_command_t cmd; unsigned value; const char *text; } cases[] = {
        { ARM6_MOVE, 1500, "#1P1500T100\r\n" },
        { ARM6_READ_POSITION, 0, "#1PRAD\r\n" },
        { ARM6_TORQUE_OFF, 0, "#1PULK\r\n" },
        { ARM6_TORQUE_ON, 0, "#1PULR\r\n" },
        { ARM6_SET_ID, 2, "#1PID002\r\n" },
        { ARM6_SET_BAUD, 1, "#1PBD1\r\n" },
        { ARM6_SET_BOOT_POSITION, 0, "#1PCSD\r\n" },
        { ARM6_DISABLE_BOOT_POSITION, 0, "#1PCSM\r\n" },
        { ARM6_RESTORE_BOOT_POSITION, 0, "#1PCSR\r\n" },
        { ARM6_STOP, 0, "#1PDST\r\n" },
        { ARM6_PAUSE, 0, "#1PDPT\r\n" },
        { ARM6_CONTINUE, 0, "#1PDCT\r\n" },
        { ARM6_READ_TELEMETRY, 0, "#1PRTE\r\n" },
        { ARM6_READ_VERSION, 0, "#1PVER\r\n" },
        { ARM6_SET_CENTER, 0, "#1PSCK\r\n" },
        { ARM6_SET_MIN, 0, "#1PSMI\r\n" },
        { ARM6_SET_MAX, 0, "#1PSMX\r\n" },
        { ARM6_SET_MODE, 1, "#1PMOD1\r\n" },
        { ARM6_SET_STALL_PROTECTION, 0, "#1PSBH=0\r\n" },
        { ARM6_FACTORY_RESET, 0, "#1PCLE\r\n" },
        { ARM6_FACTORY_RESET_KEEP_ID, 0, "#1PCLE0\r\n" },
        { ARM6_SET_TEMPERATURE_LIMIT, 999, "#1PSTB=0999\r\n" }
    };
    char frame[ARM6_FRAME_CAP] = "untouched";
    size_t i;
    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
        format_matches(1, cases[i].cmd, cases[i].value, 100, cases[i].text);
    format_matches(254, ARM6_MOVE, 0, 0, "#254P0T0\r\n");
    format_matches(255, ARM6_MOVE, 9999, 50000, "#255P9999T50000\r\n");
    format_matches(255, ARM6_STOP, 0, 0, "#255PDST\r\n");
    format_matches(1, ARM6_SET_ID, 1, 0, "#1PID001\r\n");
    format_matches(1, ARM6_SET_ID, 254, 0, "#1PID254\r\n");
    format_matches(1, ARM6_SET_BAUD, 8, 0, "#1PBD8\r\n");
    format_matches(1, ARM6_SET_MODE, 8, 0, "#1PMOD8\r\n");
    format_matches(1, ARM6_SET_STALL_PROTECTION, 1, 0, "#1PSBH=1\r\n");
    format_matches(1, ARM6_SET_TEMPERATURE_LIMIT, 0, 0, "#1PSTB=0000\r\n");
    format_matches(1, ARM6_SET_TEMPERATURE_LIMIT, 9999, 0, "#1PSTB=9999\r\n");
    CHECK(arm6_format_command(frame, sizeof(frame), 0, ARM6_STOP, 0, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 256, ARM6_STOP, 0, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), UINT_MAX, ARM6_STOP, 0, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_MOVE, 10000, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_MOVE, 0, 50001) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_ID, 0, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_ID, 255, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_BAUD, 0, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_BAUD, 9, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_MODE, 0, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_MODE, 9, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_STALL_PROTECTION, 2, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, ARM6_SET_TEMPERATURE_LIMIT, 10000, 0) == ARM6_ERANGE);
    CHECK(arm6_format_command(frame, sizeof(frame), 255, ARM6_READ_POSITION, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(frame, sizeof(frame), 255, ARM6_READ_TELEMETRY, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(frame, sizeof(frame), 255, ARM6_READ_VERSION, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, (arm6_command_t)-1, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(frame, sizeof(frame), 1, (arm6_command_t)999, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(NULL, sizeof(frame), 1, ARM6_STOP, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(frame, 0, 1, ARM6_STOP, 0, 0) == ARM6_EINVAL);
    CHECK(arm6_format_command(frame, 8, 1, ARM6_STOP, 0, 0) == ARM6_ERANGE);
    CHECK(strcmp(frame, "untouched") == 0);
    CHECK(arm6_format_command(frame, 9, 1, ARM6_STOP, 0, 0) == 8);
    CHECK(strcmp(frame, "#1PDST\r\n") == 0);
}

static void test_parse(void)
{
    static const char *bad[] = {
        "", "#", "#OKx", " #OK", "#OK ", "#OK!!", "#OK\r\n\r\n", "#OK\nX",
        "OK", "#ok", "#000P1500", "#255P1500", "#256P1500", "#01P1500",
        "#0001P1500", "#001P150", "#001P15000", "#001P-150", "#001P+150",
        "#001P15x0", "#001P1500x", "#001P1500\r\nx", "#001P1500!x",
        "#000P", "#255P", "#002Px", "#002p", "#01xP1500",
        "#001T125-08.4", "#001T12500-08.4", "#001T1250+08.4", "#001T1250-8.4",
        "#001T1250-008.4", "#001T1250-08", "#001T1250-08.44", "#001T1250-08,4",
        "#001T1250-08.4x", "#001T12x0-08.4", "#001T1250-nan", "#001T1250-inf",
        "#001PV", "#001PV.99", "#001PV0.", "#001PV0.99x", "#001PVnan",
        "#001PVinf", "#001PV+0.99", "#001PV0.9.9", "#001PV0,99", "#001PV 0.99",
        "#001PV00000000000000000000000000000.99"
    };
    char huge[ARM6_FRAME_CAP + 2];
    arm6_reply_t reply;
    size_t i;
    CHECK(arm6_parse_reply("#OK", &reply) == ARM6_OK && reply.kind == ARM6_REPLY_ACK);
    CHECK(arm6_parse_reply("#OK\r\n", &reply) == ARM6_OK);
    CHECK(arm6_parse_reply("#OK!", &reply) == ARM6_OK);
    CHECK(arm6_parse_reply("#OK!\r\n", &reply) == ARM6_OK);
    CHECK(arm6_parse_reply("#OK\n", &reply) == ARM6_OK);
    CHECK(arm6_parse_reply("#001P0980\r\n", &reply) == ARM6_OK);
    CHECK(reply.kind == ARM6_REPLY_POSITION && reply.id == 1 && reply.position == 980);
    CHECK(arm6_parse_reply("#254P9999!", &reply) == ARM6_OK);
    CHECK(reply.id == 254 && reply.position == 9999);
    CHECK(arm6_parse_reply("#001P0000", &reply) == ARM6_OK && reply.position == 0);
    CHECK(arm6_parse_reply("#002P", &reply) == ARM6_OK);
    CHECK(reply.kind == ARM6_REPLY_ID && reply.id == 2);
    CHECK(arm6_parse_reply("#001T1250-08.4\r\n", &reply) == ARM6_OK);
    CHECK(reply.kind == ARM6_REPLY_TELEMETRY && reply.temperature_raw == 1250);
    CHECK(fabs(reply.voltage - 8.4) < 1e-12);
    CHECK(arm6_parse_reply("#254T0000-00.0", &reply) == ARM6_OK);
    CHECK(reply.id == 254 && reply.temperature_raw == 0 && reply.voltage == 0);
    CHECK(arm6_parse_reply("#001T9999-99.9", &reply) == ARM6_OK);
    CHECK(reply.temperature_raw == 9999 && fabs(reply.voltage - 99.9) < 1e-12);
    CHECK(arm6_parse_reply("#001PV0.99\r\n", &reply) == ARM6_OK);
    CHECK(reply.kind == ARM6_REPLY_VERSION && strcmp(reply.version, "0.99") == 0);
    CHECK(arm6_parse_reply("#254PV123.456!", &reply) == ARM6_OK);
    CHECK(reply.id == 254 && strcmp(reply.version, "123.456") == 0);
    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
        CHECK(arm6_parse_reply(bad[i], &reply) == ARM6_EPROTO);
    memset(huge, '0', sizeof(huge));
    huge[sizeof(huge) - 1] = '\0';
    CHECK(arm6_parse_reply(huge, &reply) == ARM6_EPROTO);
    CHECK(arm6_parse_reply(NULL, &reply) == ARM6_EINVAL);
    CHECK(arm6_parse_reply("#OK", NULL) == ARM6_EINVAL);
}

typedef struct {
    const char *response;
    int flush_result, write_result, read_result, read_override;
    unsigned fail_write_number, flushes, writes, reads;
    char frames[ARM6_AXES + 1][ARM6_FRAME_CAP];
    char events[64];
    size_t event_count;
    unsigned last_timeout;
} fake_t;

static void event(fake_t *fake, char kind)
{
    if (fake->event_count + 1 < sizeof(fake->events)) {
        fake->events[fake->event_count++] = kind;
        fake->events[fake->event_count] = '\0';
    }
}

static int fake_flush(void *context)
{
    fake_t *fake = context;
    ++fake->flushes;
    event(fake, 'F');
    return fake->flush_result;
}

static int fake_write(void *context, const char *frame, size_t length, unsigned timeout)
{
    fake_t *fake = context;
    event(fake, 'W');
    fake->last_timeout = timeout;
    CHECK(length < ARM6_FRAME_CAP);
    CHECK(fake->writes < ARM6_AXES + 1);
    memcpy(fake->frames[fake->writes], frame, length);
    fake->frames[fake->writes][length] = '\0';
    ++fake->writes;
    if (fake->fail_write_number && fake->writes != fake->fail_write_number) return ARM6_OK;
    return fake->write_result;
}

static int fake_read(void *context, char *line, size_t cap, unsigned timeout)
{
    fake_t *fake = context;
    size_t length = fake->response ? strlen(fake->response) : 0;
    event(fake, 'R');
    ++fake->reads;
    fake->last_timeout = timeout;
    if (length < cap) memcpy(line, fake->response ? fake->response : "", length);
    if (fake->read_override) return fake->read_result;
    return (int)length;
}

static arm6_bus_t setup_bus(fake_t *fake, const char *response)
{
    arm6_bus_t bus = { fake, fake_write, fake_read, fake_flush, 321 };
    memset(fake, 0, sizeof(*fake));
    fake->response = response;
    return bus;
}

static void test_execute(void)
{
    fake_t fake;
    arm6_bus_t bus = setup_bus(&fake, "#001P0980");
    arm6_reply_t reply;
    CHECK(arm6_execute(&bus, 1, ARM6_READ_POSITION, 0, 0, &reply) == ARM6_OK);
    CHECK(reply.position == 980 && reply.id == 1);
    CHECK(strcmp(fake.events, "FWR") == 0 && fake.last_timeout == 321);
    CHECK(strcmp(fake.frames[0], "#1PRAD\r\n") == 0);
    bus = setup_bus(&fake, "#OK\r\n");
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_OK);
    CHECK(fake.flushes == 1 && fake.writes == 1 && fake.reads == 1);
    bus = setup_bus(&fake, "#002P");
    CHECK(arm6_execute(&bus, 1, ARM6_SET_ID, 2, 0, &reply) == ARM6_OK);
    CHECK(reply.kind == ARM6_REPLY_ID && reply.id == 2);
    bus = setup_bus(&fake, "#001T1250-08.4");
    CHECK(arm6_execute(&bus, 1, ARM6_READ_TELEMETRY, 0, 0, &reply) == ARM6_OK);
    CHECK(reply.temperature_raw == 1250);
    bus = setup_bus(&fake, "#001PV0.99");
    CHECK(arm6_execute(&bus, 1, ARM6_READ_VERSION, 0, 0, NULL) == ARM6_OK);

    bus = setup_bus(&fake, "#002P1500");
    CHECK(arm6_execute(&bus, 1, ARM6_READ_POSITION, 0, 0, NULL) == ARM6_EPROTO);
    CHECK(fake.writes == 1 && fake.reads == 1);
    bus = setup_bus(&fake, "#002T1250-08.4");
    CHECK(arm6_execute(&bus, 1, ARM6_READ_TELEMETRY, 0, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#002PV0.99");
    CHECK(arm6_execute(&bus, 1, ARM6_READ_VERSION, 0, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#001P");
    CHECK(arm6_execute(&bus, 1, ARM6_SET_ID, 2, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#OK");
    CHECK(arm6_execute(&bus, 1, ARM6_READ_POSITION, 0, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#001P1500");
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#OKjunk");
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EPROTO);

    bus = setup_bus(&fake, "#OK");
    bus.read_line = NULL;
    CHECK(arm6_execute(&bus, 1, ARM6_MOVE, 1500, 100, NULL) == ARM6_OK);
    CHECK(strcmp(fake.events, "FW") == 0 && fake.reads == 0);
    bus = setup_bus(&fake, NULL);
    bus.read_line = NULL;
    CHECK(arm6_execute(&bus, 255, ARM6_STOP, 0, 0, NULL) == ARM6_OK);
    CHECK(strcmp(fake.events, "FW") == 0 && fake.reads == 0);
    bus = setup_bus(&fake, NULL);
    CHECK(arm6_execute(&bus, 255, ARM6_READ_POSITION, 0, 0, NULL) == ARM6_EINVAL);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    CHECK(arm6_execute(&bus, 1, ARM6_MOVE, 10000, 100, NULL) == ARM6_ERANGE);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    bus.read_line = NULL;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EINVAL);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    bus.write_all = NULL;
    CHECK(arm6_execute(&bus, 1, ARM6_MOVE, 1500, 100, NULL) == ARM6_EINVAL);
    CHECK(arm6_execute(NULL, 1, ARM6_MOVE, 1500, 100, NULL) == ARM6_EINVAL);

    bus = setup_bus(&fake, "#OK");
    fake.flush_result = ARM6_EIO;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EIO);
    CHECK(fake.flushes == 1 && fake.writes == 0 && fake.reads == 0);
    bus = setup_bus(&fake, "#OK");
    fake.write_result = ARM6_ETIMEOUT;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_ETIMEOUT);
    CHECK(fake.writes == 1 && fake.reads == 0);
    bus = setup_bus(&fake, "#OK");
    fake.read_override = 1;
    fake.read_result = ARM6_ETIMEOUT;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_ETIMEOUT);
    CHECK(fake.writes == 1 && fake.reads == 1);
    bus = setup_bus(&fake, "#OK");
    fake.read_override = 1;
    fake.read_result = ARM6_EIO;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EIO);
    bus = setup_bus(&fake, "#OK");
    fake.flush_result = 1;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EIO);
    bus = setup_bus(&fake, "#OK");
    fake.write_result = 1;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EIO);
    bus = setup_bus(&fake, "");
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#OK");
    fake.read_override = 1;
    fake.read_result = ARM6_FRAME_CAP;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EPROTO);
    fake.read_result = 4; /* Embedded NUL / inconsistent callback length. */
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_EPROTO);
    bus = setup_bus(&fake, "#OK");
    bus.flush_input = NULL;
    CHECK(arm6_execute(&bus, 1, ARM6_STOP, 0, 0, NULL) == ARM6_OK);
    CHECK(strcmp(fake.events, "WR") == 0);
}

static void fill_axes(arm6_axis_t axes[ARM6_AXES])
{
    unsigned i;
    for (i = 0; i < ARM6_AXES; ++i) {
        axes[i].id = i + 1;
        axes[i].degree_min = -90;
        axes[i].degree_max = 90;
        axes[i].pulse_min = 1000;
        axes[i].pulse_max = 2000;
        axes[i].reversed = 0;
    }
}

static void test_calibration(void)
{
    arm6_axis_t axes[ARM6_AXES], axis;
    unsigned position, p;
    double angle;
    int reverse;
    fill_axes(axes);
    axis = axes[0];
    CHECK(arm6_validate_axes(axes) == ARM6_OK);
    CHECK(arm6_angle_to_position(&axis, -90, &position) == ARM6_OK && position == 1000);
    CHECK(arm6_angle_to_position(&axis, 90, &position) == ARM6_OK && position == 2000);
    CHECK(arm6_angle_to_position(&axis, 0, &position) == ARM6_OK && position == 1500);
    CHECK(arm6_angle_to_position(&axis, 45, &position) == ARM6_OK && position == 1750);
    CHECK(arm6_position_to_angle(&axis, 1750, &angle) == ARM6_OK && angle == 45);
    for (reverse = 0; reverse <= 1; ++reverse) {
        axis.reversed = reverse;
        for (p = 1000; p <= 2000; ++p) {
            CHECK(arm6_position_to_angle(&axis, p, &angle) == ARM6_OK);
            CHECK(arm6_angle_to_position(&axis, angle, &position) == ARM6_OK);
            CHECK(position == p);
        }
    }
    CHECK(arm6_angle_to_position(&axis, -90, &position) == ARM6_OK && position == 2000);
    CHECK(arm6_angle_to_position(&axis, 90, &position) == ARM6_OK && position == 1000);
    CHECK(arm6_angle_to_position(&axis, -90.001, &position) == ARM6_ERANGE);
    CHECK(arm6_angle_to_position(&axis, 90.001, &position) == ARM6_ERANGE);
    CHECK(arm6_angle_to_position(&axis, NAN, &position) == ARM6_EINVAL);
    CHECK(arm6_angle_to_position(&axis, INFINITY, &position) == ARM6_EINVAL);
    CHECK(arm6_angle_to_position(&axis, -INFINITY, &position) == ARM6_EINVAL);
    CHECK(arm6_angle_to_position(NULL, 0, &position) == ARM6_EINVAL);
    CHECK(arm6_angle_to_position(&axis, 0, NULL) == ARM6_EINVAL);
    CHECK(arm6_position_to_angle(&axis, 999, &angle) == ARM6_ERANGE);
    CHECK(arm6_position_to_angle(&axis, 2001, &angle) == ARM6_ERANGE);
    CHECK(arm6_position_to_angle(&axis, UINT_MAX, &angle) == ARM6_ERANGE);
    CHECK(arm6_position_to_angle(NULL, 1500, &angle) == ARM6_EINVAL);
    CHECK(arm6_position_to_angle(&axis, 1500, NULL) == ARM6_EINVAL);
    CHECK(arm6_validate_axes(NULL) == ARM6_EINVAL);
    axes[5].id = 1;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].id = 0;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].id = 255;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].degree_min = NAN;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].degree_max = INFINITY;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].degree_max = -90;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].degree_min = 100;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].degree_min = -DBL_MAX; axes[5].degree_max = DBL_MAX;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].pulse_max = 1000;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].pulse_min = 2001;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].pulse_max = 10000;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].reversed = 2;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].reversed = -1;
    CHECK(arm6_validate_axes(axes) == ARM6_ECONFIG);
    fill_axes(axes); axes[5].pulse_min = 0; axes[5].pulse_max = 9999;
    CHECK(arm6_validate_axes(axes) == ARM6_OK);
}

static void test_movement(void)
{
    arm6_axis_t axes[ARM6_AXES];
    double angles[ARM6_AXES] = { -90, -45, 0, 45, 90, 0 };
    fake_t fake;
    arm6_bus_t bus = setup_bus(&fake, NULL);
    fill_axes(axes);
    CHECK(arm6_move_all(&bus, axes, angles, 100) == ARM6_OK);
    CHECK(fake.writes == 6 && fake.flushes == 6 && fake.reads == 0);
    CHECK(strcmp(fake.events, "FWFWFWFWFWFW") == 0);
    CHECK(strcmp(fake.frames[0], "#1P1000T100\r\n") == 0);
    CHECK(strcmp(fake.frames[1], "#2P1250T100\r\n") == 0);
    CHECK(strcmp(fake.frames[2], "#3P1500T100\r\n") == 0);
    CHECK(strcmp(fake.frames[3], "#4P1750T100\r\n") == 0);
    CHECK(strcmp(fake.frames[4], "#5P2000T100\r\n") == 0);
    CHECK(strcmp(fake.frames[5], "#6P1500T100\r\n") == 0);
    bus = setup_bus(&fake, NULL);
    angles[5] = 91;
    CHECK(arm6_move_all(&bus, axes, angles, 100) == ARM6_ERANGE);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    angles[5] = NAN;
    CHECK(arm6_move_all(&bus, axes, angles, 100) == ARM6_EINVAL);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    angles[5] = 0;
    axes[5].id = 1;
    CHECK(arm6_move_all(&bus, axes, angles, 100) == ARM6_ECONFIG);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    fill_axes(axes);
    CHECK(arm6_move_all(&bus, axes, angles, 50001) == ARM6_ERANGE);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    CHECK(arm6_move_all(&bus, NULL, angles, 100) == ARM6_EINVAL);
    CHECK(arm6_move_all(&bus, axes, NULL, 100) == ARM6_EINVAL);
    CHECK(arm6_move_all(NULL, axes, angles, 100) == ARM6_EINVAL);
    CHECK(arm6_move_axis(&bus, &axes[0], 91, 100) == ARM6_ERANGE);
    CHECK(arm6_move_axis(&bus, &axes[0], 0, 50001) == ARM6_ERANGE);
    CHECK(fake.writes == 0 && fake.flushes == 0);
    CHECK(arm6_move_axis(&bus, &axes[0], 0, 0) == ARM6_OK);
    CHECK(strcmp(fake.frames[0], "#1P1500T0\r\n") == 0);
    bus = setup_bus(&fake, NULL);
    fake.fail_write_number = 3;
    fake.write_result = ARM6_EIO;
    CHECK(arm6_move_all(&bus, axes, angles, 100) == ARM6_EIO);
    CHECK(fake.writes == 3 && fake.flushes == 3 && fake.reads == 0);
}

int main(void)
{
    int error;
    test_format();
    test_parse();
    test_execute();
    test_calibration();
    test_movement();
    for (error = ARM6_ECONFIG; error <= ARM6_OK; ++error)
        CHECK(arm6_error_string(error) && strlen(arm6_error_string(error)) > 0);
    CHECK(strcmp(arm6_error_string(123), "unknown error") == 0);
    printf("arm6 core: %u checks passed\n", checks);
    return EXIT_SUCCESS;
}
