/* Native GTK 3 control panel. All serial operations belong to worker_main(). */
#include "arm6.h"
#include "arm6_config.h"
#include "arm6_serial.h"
#include <gtk/gtk.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TARGET_INTERVAL_US (100 * 1000)
#define POLL_US (500 * 1000)
#define MAX_EVENTS 256
#define MAX_LOG_LINES 150
#define GUI_TIMEOUT_MAX_MS 1000U

typedef struct App App;
typedef struct {
    App *app;
    unsigned index;
    GtkAdjustment *adjustment;
    GtkWidget *feedback;
    GtkWidget *read_button;
} AxisView;

typedef enum { EVENT_LOG, EVENT_POSITION } EventKind;
typedef struct {
    EventKind kind;
    char message[384];
    unsigned axis, position;
    gboolean simulation;
    guint64 generation;
} Event;

typedef struct {
    GMutex mutex;
    GCond condition;
    gboolean quit, done;
    gboolean want_connected, connected, simulation, armed, poll;
    guint64 generation;
    arm6_config_t config;
    unsigned move_mask, read_mask;
    double targets[ARM6_AXES];
    gint64 due[ARM6_AXES];
    unsigned durations[ARM6_AXES];
    gboolean stop_pending, stop_inflight;
    char status[256];
    unsigned simulated_moves, simulated_stops, real_opens;
} Shared;

struct App {
    arm6_config_t config;
    const char *config_path;
    Shared shared;
    GAsyncQueue *events;
    GThread *worker;
    GtkWidget *window, *device, *baud, *duration, *simulation, *connection;
    GtkWidget *arm, *poll, *stop, *status, *notice, *log_view;
    GtkTextBuffer *log_buffer;
    AxisView axes[ARM6_AXES];
    gboolean refreshing, closing, smoke_test;
    unsigned smoke_stage;
    gint64 smoke_start;
    int exit_code;
};

static const unsigned baud_rates[] = {
    9600, 19200, 38400, 57600, 115200, 128000, 256000, 1000000
};

static void post_event(App *app, Event *event)
{
    if (g_async_queue_length(app->events) >= MAX_EVENTS) {
        g_free(event);
        return;
    }
    g_async_queue_push(app->events, event);
}

static void post_log(App *app, const char *message)
{
    Event *event = g_new0(Event, 1);
    event->kind = EVENT_LOG;
    g_strlcpy(event->message, message, sizeof(event->message));
    post_event(app, event);
}

static void post_position(App *app, unsigned axis, unsigned position, gboolean sim,
                          guint64 generation)
{
    Event *event = g_new0(Event, 1);
    event->kind = EVENT_POSITION;
    event->axis = axis;
    event->position = position;
    event->simulation = sim;
    event->generation = generation;
    post_event(app, event);
}

static void post_command(App *app, unsigned id, arm6_command_t cmd,
                         unsigned value, unsigned duration, gboolean simulation)
{
    char frame[ARM6_FRAME_CAP], message[384];
    int n = arm6_format_command(frame, sizeof(frame), id, cmd, value, duration);
    if (n < 0) return;
    while (n > 0 && (frame[n - 1] == '\r' || frame[n - 1] == '\n')) --n;
    frame[n] = '\0';
    g_snprintf(message, sizeof(message), "%s %s\\r\\n",
               simulation ? "模拟 TX" : "TX", frame);
    post_log(app, message);
}

/* Caller holds the shared mutex. Disarming never creates a movement. */
static void clear_movement(Shared *shared)
{
    shared->move_mask = 0;
    shared->armed = FALSE;
}

static void worker_failure(App *app, guint64 generation, int error,
                           const char *operation)
{
    char message[384];
    g_snprintf(message, sizeof(message), "%s失败：%s；输出已关闭，待发送动作已清除。",
               operation, arm6_error_string(error));
    g_mutex_lock(&app->shared.mutex);
    if (app->shared.generation == generation) {
        clear_movement(&app->shared);
        app->shared.read_mask = 0;
        app->shared.stop_pending = FALSE;
        app->shared.stop_inflight = FALSE;
        app->shared.connected = FALSE;
        app->shared.want_connected = FALSE;
        g_strlcpy(app->shared.status, message, sizeof(app->shared.status));
    }
    g_mutex_unlock(&app->shared.mutex);
    post_log(app, message);
}

static gpointer worker_main(gpointer data)
{
    App *app = data;
    Shared *shared = &app->shared;
    arm6_serial_t serial = { .fd = -1 };
    arm6_bus_t bus;
    arm6_config_t config;
    guint64 local_generation = G_MAXUINT64;
    gboolean connected = FALSE, simulation = TRUE;
    unsigned simulated_positions[ARM6_AXES] = { 0 };
    unsigned next_axis = 0, next_poll_axis = 0;
    gint64 next_poll = 0;

    memset(&bus, 0, sizeof(bus));
    for (;;) {
        gint64 now;
        int action = 0; /* 1 stop, 2 move, 3 read */
        unsigned axis = 0, duration = 0, position = 0;
        double angle = 0.0;
        int result;

        g_mutex_lock(&shared->mutex);
        if (shared->quit) {
            g_mutex_unlock(&shared->mutex);
            break;
        }
        if (shared->generation != local_generation) {
            gboolean wanted = shared->want_connected;
            local_generation = shared->generation;
            config = shared->config;
            simulation = shared->simulation;
            shared->connected = FALSE;
            clear_movement(shared);
            shared->read_mask = 0;
            shared->stop_pending = FALSE;
            shared->stop_inflight = FALSE;
            g_mutex_unlock(&shared->mutex);

            arm6_serial_close(&serial);
            connected = FALSE;
            if (!wanted) continue;
            if (simulation) {
                result = ARM6_OK;
                for (unsigned i = 0; i < ARM6_AXES; ++i)
                    simulated_positions[i] = config.axes[i].pulse_min +
                        (config.axes[i].pulse_max - config.axes[i].pulse_min) / 2U;
            } else {
                g_mutex_lock(&shared->mutex);
                shared->real_opens++;
                g_mutex_unlock(&shared->mutex);
                result = arm6_serial_open(&serial, config.device, config.baud);
                if (result == ARM6_OK)
                    bus = arm6_serial_bus(&serial,
                        MIN(config.timeout_ms, GUI_TIMEOUT_MAX_MS));
            }
            if (result != ARM6_OK) {
                worker_failure(app, local_generation, result, "连接串口");
                continue;
            }
            g_mutex_lock(&shared->mutex);
            if (shared->generation == local_generation && shared->want_connected &&
                !shared->quit) {
                connected = shared->connected = TRUE;
                g_strlcpy(shared->status, simulation ? "模拟连接已建立" : "串口已连接 · 实机输出未启用",
                          sizeof(shared->status));
            }
            g_mutex_unlock(&shared->mutex);
            if (!connected) arm6_serial_close(&serial);
            else post_log(app, simulation ? "模拟连接：未打开任何串口。" : "串口连接成功；连接本身不发送动作。" );
            next_poll = g_get_monotonic_time() + POLL_US;
            continue;
        }

        if (!connected || !shared->connected) {
            g_cond_wait_until(&shared->condition, &shared->mutex,
                              g_get_monotonic_time() + 50000);
            g_mutex_unlock(&shared->mutex);
            if (connected) {
                arm6_serial_close(&serial);
                connected = FALSE;
            }
            continue;
        }
        now = g_get_monotonic_time();
        if (shared->stop_pending) {
            shared->stop_pending = FALSE;
            shared->stop_inflight = TRUE;
            clear_movement(shared);
            shared->read_mask = 0;
            action = 1;
        } else if (simulation || (shared->armed && config.calibrated)) {
            for (unsigned i = 0; i < ARM6_AXES; ++i) {
                unsigned candidate = (next_axis + i) % ARM6_AXES;
                if ((shared->move_mask & (1U << candidate)) &&
                    shared->due[candidate] <= now) {
                    axis = candidate;
                    angle = shared->targets[axis];
                    duration = shared->durations[axis];
                    shared->move_mask &= ~(1U << axis);
                    next_axis = (axis + 1U) % ARM6_AXES;
                    action = 2;
                    break;
                }
            }
        } else shared->move_mask = 0;

        if (action == 0) {
            for (unsigned i = 0; i < ARM6_AXES; ++i) {
                if (shared->read_mask & (1U << i)) {
                    axis = i;
                    shared->read_mask &= ~(1U << i);
                    action = 3;
                    break;
                }
            }
        }
        if (action == 0 && shared->poll && now >= next_poll) {
            axis = next_poll_axis;
            next_poll_axis = (next_poll_axis + 1U) % ARM6_AXES;
            action = 3;
            next_poll = now + POLL_US;
        }
        if (action == 0) {
            g_cond_wait_until(&shared->condition, &shared->mutex, now + 20000);
            g_mutex_unlock(&shared->mutex);
            continue;
        }
        g_mutex_unlock(&shared->mutex);

        /* Recheck cancellation immediately before beginning an IO transaction.
         * A transaction already in progress is bounded but cannot be preempted. */
        g_mutex_lock(&shared->mutex);
        gboolean valid = !shared->quit && shared->connected &&
            shared->generation == local_generation &&
            (action == 1 || !shared->stop_pending) &&
            (action != 2 || (!shared->stop_pending &&
                           (simulation || (shared->armed && config.calibrated))));
        g_mutex_unlock(&shared->mutex);
        if (!valid) continue;

        if (action == 1) {
            post_command(app, 255, ARM6_STOP, 0, 0, simulation);
            result = simulation ? ARM6_OK :
                arm6_execute(&bus, 255, ARM6_STOP, 0, 0, NULL);
            if (result == ARM6_OK) {
                g_mutex_lock(&shared->mutex);
                if (simulation) shared->simulated_stops++;
                if (shared->generation == local_generation) {
                    shared->stop_inflight = FALSE;
                    g_strlcpy(shared->status, "软件停止指令已发送 · 实机输出已关闭",
                              sizeof(shared->status));
                }
                g_mutex_unlock(&shared->mutex);
                post_log(app, "软件停止：无广播应答，不能据此确认机械臂已停止；不是硬件急停。" );
            }
        } else if (action == 2) {
            result = arm6_angle_to_position(&config.axes[axis], angle, &position);
            if (result == ARM6_OK) {
                post_command(app, config.axes[axis].id, ARM6_MOVE, position,
                             duration, simulation);
                result = simulation ? ARM6_OK :
                    arm6_move_axis(&bus, &config.axes[axis], angle, duration);
            }
            if (result == ARM6_OK && simulation) {
                simulated_positions[axis] = position;
                g_mutex_lock(&shared->mutex);
                shared->simulated_moves++;
                g_mutex_unlock(&shared->mutex);
                post_position(app, axis, position, TRUE, local_generation);
            }
        } else {
            arm6_reply_t reply;
            post_command(app, config.axes[axis].id, ARM6_READ_POSITION, 0, 0,
                         simulation);
            result = simulation ? ARM6_OK : arm6_execute(&bus,
                config.axes[axis].id, ARM6_READ_POSITION, 0, 0, &reply);
            if (result == ARM6_OK)
                post_position(app, axis, simulation ? simulated_positions[axis] :
                              reply.position, simulation, local_generation);
        }
        if (result != ARM6_OK) {
            /* A failed read or move must not swallow a stop explicitly
             * requested while that transaction was pending. Try it once, with
             * a fresh deadline, before closing the failed connection. */
            gboolean requested_stop = FALSE;
            g_mutex_lock(&shared->mutex);
            if (action != 1 && !simulation && !shared->quit && shared->connected &&
                shared->generation == local_generation && shared->stop_pending) {
                requested_stop = TRUE;
                shared->stop_pending = FALSE;
                shared->stop_inflight = TRUE;
                clear_movement(shared);
                shared->read_mask = 0;
            }
            g_mutex_unlock(&shared->mutex);
            if (requested_stop) {
                post_command(app, 255, ARM6_STOP, 0, 0, FALSE);
                int stop_result = arm6_execute(&bus, 255, ARM6_STOP, 0, 0, NULL);
                if (stop_result == ARM6_OK)
                    post_log(app, "通信失败后已尝试发送请求的软件停止；广播无应答，停止状态仍需确认。" );
                else {
                    char stop_message[256];
                    g_snprintf(stop_message, sizeof(stop_message),
                        "通信失败后请求的软件停止发送失败：%s。", arm6_error_string(stop_result));
                    post_log(app, stop_message);
                }
            }
            worker_failure(app, local_generation, result,
                           action == 3 ? "读取位置" : "发送指令");
            arm6_serial_close(&serial);
            connected = FALSE;
        }
    }
    arm6_serial_close(&serial);
    g_mutex_lock(&shared->mutex);
    shared->connected = FALSE;
    shared->done = TRUE;
    g_mutex_unlock(&shared->mutex);
    return NULL;
}

static void append_log(App *app, const char *message)
{
    GtkTextIter end, start, cutoff;
    GDateTime *now = g_date_time_new_now_local();
    char *time = g_date_time_format(now, "%H:%M:%S");
    char *line = g_strdup_printf("%s  %s\n", time, message);
    gtk_text_buffer_get_end_iter(app->log_buffer, &end);
    gtk_text_buffer_insert(app->log_buffer, &end, line, -1);
    gint lines = gtk_text_buffer_get_line_count(app->log_buffer);
    if (lines > MAX_LOG_LINES) {
        gtk_text_buffer_get_start_iter(app->log_buffer, &start);
        gtk_text_buffer_get_iter_at_line(app->log_buffer, &cutoff,
                                         lines - MAX_LOG_LINES);
        gtk_text_buffer_delete(app->log_buffer, &start, &cutoff);
    }
    gtk_text_buffer_get_end_iter(app->log_buffer, &end);
    gtk_text_view_scroll_to_iter(GTK_TEXT_VIEW(app->log_view), &end,
                                 0.0, FALSE, 0.0, 1.0);
    g_free(line);
    g_free(time);
    g_date_time_unref(now);
}

static void on_target_changed(GtkAdjustment *adjustment, gpointer data)
{
    AxisView *view = data;
    App *app = view->app;
    if (app->refreshing || app->closing) return;
    g_mutex_lock(&app->shared.mutex);
    if (app->shared.connected && (app->shared.simulation ||
        (app->shared.armed && app->shared.config.calibrated))) {
        unsigned i = view->index;
        app->shared.targets[i] = gtk_adjustment_get_value(adjustment);
        app->shared.durations[i] = (unsigned)gtk_spin_button_get_value_as_int(
                                    GTK_SPIN_BUTTON(app->duration));
        if (!(app->shared.move_mask & (1U << i)))
            app->shared.due[i] = g_get_monotonic_time() + TARGET_INTERVAL_US;
        app->shared.move_mask |= 1U << i;
        g_cond_signal(&app->shared.condition);
    }
    g_mutex_unlock(&app->shared.mutex);
}

static void on_read_axis(GtkButton *button, gpointer data)
{
    AxisView *view = data;
    (void)button;
    g_mutex_lock(&view->app->shared.mutex);
    if (view->app->shared.connected) {
        view->app->shared.read_mask |= 1U << view->index;
        g_cond_signal(&view->app->shared.condition);
    }
    g_mutex_unlock(&view->app->shared.mutex);
}

static void on_connection(GtkButton *button, gpointer data)
{
    App *app = data;
    Shared *shared = &app->shared;
    (void)button;
    g_mutex_lock(&shared->mutex);
    clear_movement(shared);
    shared->read_mask = 0;
    shared->stop_pending = FALSE;
    shared->stop_inflight = FALSE;
    if (shared->want_connected || shared->connected) {
        shared->want_connected = FALSE;
        shared->connected = FALSE;
        g_strlcpy(shared->status, "已断开 · 待发送动作已清除", sizeof(shared->status));
    } else {
        gint selected = gtk_combo_box_get_active(GTK_COMBO_BOX(app->baud));
        shared->config = app->config;
        shared->config.baud = baud_rates[selected >= 0 ? selected : 4];
        g_strlcpy(shared->config.device, gtk_entry_get_text(GTK_ENTRY(app->device)),
                  sizeof(shared->config.device));
        shared->simulation = app->smoke_test ||
            gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(app->simulation));
        shared->want_connected = TRUE;
        g_strlcpy(shared->status, "正在连接…", sizeof(shared->status));
    }
    shared->generation++;
    g_cond_signal(&shared->condition);
    g_mutex_unlock(&shared->mutex);
    for (unsigned i = 0; i < ARM6_AXES; ++i)
        gtk_label_set_text(GTK_LABEL(app->axes[i].feedback), "位置未读取");
}

static void on_arm(GtkToggleButton *button, gpointer data)
{
    App *app = data;
    if (app->refreshing) return;
    gboolean requested = gtk_toggle_button_get_active(button);
    g_mutex_lock(&app->shared.mutex);
    clear_movement(&app->shared);
    app->shared.armed = requested && app->shared.connected &&
        !app->shared.simulation && app->shared.config.calibrated &&
        !app->shared.stop_pending && !app->shared.stop_inflight;
    gboolean enabled = app->shared.armed;
    if (app->shared.armed)
        g_strlcpy(app->shared.status, "实机输出已启用 · 调整目标角度才会发送动作",
                  sizeof(app->shared.status));
    else if (app->shared.connected && !app->shared.simulation)
        g_strlcpy(app->shared.status, "实机输出未启用 · 可读取位置和发送软件停止",
                  sizeof(app->shared.status));
    g_mutex_unlock(&app->shared.mutex);
    append_log(app, enabled ? "启用实机输出：未发送动作；仅后续角度调整生效。" :
               "关闭实机输出：待发送动作已清除；已发出的动作不会被撤回。" );
}

static void on_poll(GtkToggleButton *button, gpointer data)
{
    App *app = data;
    g_mutex_lock(&app->shared.mutex);
    app->shared.poll = gtk_toggle_button_get_active(button);
    g_cond_signal(&app->shared.condition);
    g_mutex_unlock(&app->shared.mutex);
}

static void on_stop(GtkButton *button, gpointer data)
{
    App *app = data;
    (void)button;
    g_mutex_lock(&app->shared.mutex);
    clear_movement(&app->shared);
    app->shared.read_mask = 0;
    if (app->shared.connected) {
        app->shared.stop_pending = TRUE;
        g_strlcpy(app->shared.status, "软件停止待发送 · 待发送动作已清除",
                  sizeof(app->shared.status));
        g_cond_signal(&app->shared.condition);
    }
    g_mutex_unlock(&app->shared.mutex);
}

static void request_quit(App *app)
{
    if (app->closing) return;
    app->closing = TRUE;
    g_mutex_lock(&app->shared.mutex);
    clear_movement(&app->shared);
    app->shared.quit = TRUE;
    g_cond_signal(&app->shared.condition);
    g_mutex_unlock(&app->shared.mutex);
    gtk_widget_hide(app->window);
    /* The UI loop stays responsive until the worker exits. Userspace waits
     * have timeouts; kernel driver calls have no hard realtime guarantee.
     * Closing the program does not send a stop or turn off servo torque. */
}

static gboolean on_delete(GtkWidget *widget, GdkEvent *event, gpointer data)
{
    (void)widget;
    (void)event;
    request_quit(data);
    return TRUE;
}

static gboolean on_key(GtkWidget *widget, GdkEventKey *event, gpointer data)
{
    (void)widget;
    if (event->keyval == GDK_KEY_Escape) {
        on_stop(NULL, data);
        return TRUE;
    }
    return FALSE;
}

static void run_smoke_stage(App *app)
{
    gint64 elapsed = g_get_monotonic_time() - app->smoke_start;
    if (app->smoke_stage == 0) {
        on_connection(NULL, app);
        app->smoke_stage++;
    } else if (app->smoke_stage == 1 && elapsed > 250000) {
        gboolean connected;
        g_mutex_lock(&app->shared.mutex);
        connected = app->shared.connected;
        g_mutex_unlock(&app->shared.mutex);
        if (connected) {
            for (unsigned i = 0; i < ARM6_AXES; ++i) {
                const arm6_axis_t *axis = &app->config.axes[i];
                gtk_adjustment_set_value(app->axes[i].adjustment,
                    axis->degree_min + 0.6 * (axis->degree_max - axis->degree_min));
                on_read_axis(NULL, &app->axes[i]);
            }
            app->smoke_stage++;
        }
    } else if (app->smoke_stage == 2 && elapsed > 750000) {
        on_stop(NULL, app);
        app->smoke_stage++;
    } else if (elapsed > 1300000) {
        g_mutex_lock(&app->shared.mutex);
        gboolean passed = app->shared.simulation &&
            app->shared.simulated_moves == ARM6_AXES &&
            app->shared.simulated_stops == 1 &&
            app->shared.real_opens == 0 && !app->shared.armed;
        g_mutex_unlock(&app->shared.mutex);
        app->exit_code = passed ? 0 : 1;
        g_print("GTK simulation smoke test: %s (no hardware IO)\n", passed ? "PASS" : "FAIL");
        request_quit(app);
    }
}

static gboolean refresh_ui(gpointer data)
{
    App *app = data;
    Event *event;
    unsigned processed = 0;
    gboolean connected, wanted, simulation, armed, done, stopping;
    char status[256];
    while (processed++ < MAX_EVENTS && (event = g_async_queue_try_pop(app->events))) {
        if (event->kind == EVENT_LOG) append_log(app, event->message);
        else if (event->axis < ARM6_AXES) {
            g_mutex_lock(&app->shared.mutex);
            gboolean current = app->shared.connected &&
                event->generation == app->shared.generation;
            g_mutex_unlock(&app->shared.mutex);
            if (!current) {
                g_free(event);
                continue;
            }
            double angle;
            char text[160];
            int result = arm6_position_to_angle(&app->config.axes[event->axis],
                                                event->position, &angle);
            if (result == ARM6_OK)
                g_snprintf(text, sizeof(text), "%s %.1f°  ·  P%04u",
                           event->simulation ? "模拟位置" : "读取位置", angle, event->position);
            else
                g_snprintf(text, sizeof(text), "%s P%04u · 超出标定范围",
                           event->simulation ? "模拟位置" : "读取位置", event->position);
            gtk_label_set_text(GTK_LABEL(app->axes[event->axis].feedback), text);
        }
        g_free(event);
    }
    g_mutex_lock(&app->shared.mutex);
    connected = app->shared.connected;
    wanted = app->shared.want_connected;
    simulation = app->shared.simulation;
    armed = app->shared.armed;
    done = app->shared.done;
    stopping = app->shared.stop_pending || app->shared.stop_inflight;
    g_strlcpy(status, app->shared.status, sizeof(status));
    g_mutex_unlock(&app->shared.mutex);
    if (app->closing) {
        if (done) {
            gtk_main_quit();
            return G_SOURCE_REMOVE;
        }
        return G_SOURCE_CONTINUE;
    }
    app->refreshing = TRUE;
    gtk_label_set_text(GTK_LABEL(app->status), status);
    gtk_widget_set_sensitive(app->device, !wanted && !connected);
    gtk_widget_set_sensitive(app->baud, !wanted && !connected);
    gtk_widget_set_sensitive(app->simulation, !app->smoke_test && !wanted && !connected);
    gtk_button_set_label(GTK_BUTTON(app->connection), wanted || connected ? "断开连接" : "连接");
    gtk_widget_set_sensitive(app->arm, connected && !simulation &&
                             app->config.calibrated && !stopping);
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(app->arm), armed);
    gtk_widget_set_sensitive(app->stop, connected);
    for (unsigned i = 0; i < ARM6_AXES; ++i)
        gtk_widget_set_sensitive(app->axes[i].read_button, connected);
    const char *notice;
    if (!app->config.calibrated)
        notice = "未完成标定：实机动作已锁定。请按实物设置配置文件的 ID、角度 / P 值映射，再设置 calibrated=1。模拟、读回和软件停止仍可使用。";
    else if (connected && simulation)
        notice = "模拟模式：调整目标角度可预览指令。模拟位置由程序生成，不是硬件反馈。";
    else if (armed)
        notice = "实机输出已启用。每轴最多约 10 Hz 发送最新目标角度；六轴依次发送，不保证同步到达。";
    else
        notice = "实机输出默认关闭。连接和启用输出均不发送动作；只有启用后再次调整目标角度才会驱动舵机。";
    gtk_label_set_text(GTK_LABEL(app->notice), notice);
    app->refreshing = FALSE;
    if (app->smoke_test) run_smoke_stage(app);
    return G_SOURCE_CONTINUE;
}

static void style(GtkWidget *widget, const char *class_name)
{
    gtk_style_context_add_class(gtk_widget_get_style_context(widget), class_name);
}

static GtkWidget *label(const char *text, const char *class_name)
{
    GtkWidget *widget = gtk_label_new(text);
    gtk_label_set_xalign(GTK_LABEL(widget), 0.0f);
    if (class_name) style(widget, class_name);
    return widget;
}

static void pack(GtkWidget *box, GtkWidget *child, gboolean expand)
{
    gtk_box_pack_start(GTK_BOX(box), child, expand, expand, 0);
}

static GtkWidget *make_axis_card(App *app, unsigned index)
{
    AxisView *view = &app->axes[index];
    const arm6_axis_t *axis = &app->config.axes[index];
    char text[160];
    GtkWidget *card = gtk_box_new(GTK_ORIENTATION_VERTICAL, 9);
    GtkWidget *heading = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    GtkWidget *input = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 6);
    view->app = app;
    view->index = index;
    style(card, "card");
    gtk_container_set_border_width(GTK_CONTAINER(card), 16);
    gtk_widget_set_hexpand(card, TRUE);
    g_snprintf(text, sizeof(text), "关节 %u", index + 1U);
    pack(heading, label(text, "axis-title"), TRUE);
    g_snprintf(text, sizeof(text), "ID %03u", axis->id);
    pack(heading, label(text, "badge"), FALSE);
    pack(card, heading, FALSE);
    pack(card, label("目标角度", "muted"), FALSE);
    view->adjustment = gtk_adjustment_new(
        (axis->degree_min + axis->degree_max) * 0.5,
        axis->degree_min, axis->degree_max, 0.5, 5.0, 0.0);
    GtkWidget *scale = gtk_scale_new(GTK_ORIENTATION_HORIZONTAL, view->adjustment);
    gtk_scale_set_draw_value(GTK_SCALE(scale), FALSE);
    gtk_scale_add_mark(GTK_SCALE(scale), axis->degree_min, GTK_POS_BOTTOM, NULL);
    gtk_scale_add_mark(GTK_SCALE(scale), axis->degree_max, GTK_POS_BOTTOM, NULL);
    pack(card, scale, FALSE);
    GtkWidget *spin = gtk_spin_button_new(view->adjustment, 0.5, 1);
    gtk_spin_button_set_numeric(GTK_SPIN_BUTTON(spin), TRUE);
    gtk_widget_set_hexpand(spin, TRUE);
    pack(input, spin, TRUE);
    pack(input, label("°", "muted"), FALSE);
    view->read_button = gtk_button_new_with_label("读取位置");
    pack(input, view->read_button, FALSE);
    pack(card, input, FALSE);
    g_snprintf(text, sizeof(text), "%.1f° — %.1f°  |  P%04u — P%04u%s",
               axis->degree_min, axis->degree_max, axis->pulse_min, axis->pulse_max,
               axis->reversed ? " 反向" : "");
    GtkWidget *range = label(text, "small");
    gtk_label_set_line_wrap(GTK_LABEL(range), TRUE);
    pack(card, range, FALSE);
    view->feedback = label("位置未读取", "feedback");
    pack(card, view->feedback, FALSE);
    gtk_widget_set_tooltip_text(view->feedback,
        "读取值不会更改目标角度。显示的是最近一次读回，舵机运动时可能已经变化。" );
    g_signal_connect(view->adjustment, "value-changed", G_CALLBACK(on_target_changed), view);
    g_signal_connect(view->read_button, "clicked", G_CALLBACK(on_read_axis), view);
    return card;
}

static void build_ui(App *app)
{
    static const char css[] =
        "window { background: #edf2f8; color: #192b42; font-family: 'Noto Sans CJK SC', sans-serif; font-size: 13px; }"
        ".header { background: #10243b; color: #fff; padding: 20px 24px; }"
        ".brand { font-size: 26px; font-weight: bold; color: #fff; }"
        ".subtitle { color: #b2c6dc; font-size: 13px; }"
        ".card { background: #fff; border-radius: 10px; border: 1px solid #dce5ef; }"
        ".axis-title { font-size: 18px; font-weight: bold; }"
        ".muted { color: #53667c; }"
        ".small { color: #60748b; font-size: 11px; }"
        ".badge { color: #1d619c; background: #e8f2ff; border-radius: 5px; padding: 3px 7px; font-weight: bold; }"
        ".feedback { color: #23675c; font-size: 12px; }"
        ".notice { background: #fff4d9; color: #765013; border-radius: 7px; padding: 12px 15px; }"
        ".status { color: #214970; font-weight: bold; }"
        "button { border-radius: 6px; padding: 7px 10px; }"
        "button.primary { background: #236ac3; background-image: none; color: #fff; border-color: #236ac3; }"
        "button.danger { background: #bd3445; background-image: none; color: #fff; border-color: #bd3445; font-weight: bold; padding: 12px; }"
        "button:disabled { opacity: 0.5; }"
        "entry { padding: 6px; border-radius: 5px; }"
        "scale trough { min-height: 5px; background: #dce7f3; border-radius: 3px; }"
        "scale highlight { background: #2877cd; }"
        "textview, textview text { background: #14263c; color: #c5d9ed; font-family: monospace; font-size: 11px; }";
    GtkCssProvider *provider = gtk_css_provider_new();
    gtk_css_provider_load_from_data(provider, css, -1, NULL);
    gtk_style_context_add_provider_for_screen(gdk_screen_get_default(),
        GTK_STYLE_PROVIDER(provider), GTK_STYLE_PROVIDER_PRIORITY_APPLICATION);
    g_object_unref(provider);

    app->window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(app->window), "ARM6 · 六轴机械臂控制台");
    gtk_window_set_default_size(GTK_WINDOW(app->window), 1160, 860);
    gtk_widget_set_size_request(app->window, 760, 580);
    g_signal_connect(app->window, "delete-event", G_CALLBACK(on_delete), app);
    g_signal_connect(app->window, "key-press-event", G_CALLBACK(on_key), app);
    GtkWidget *root = gtk_box_new(GTK_ORIENTATION_VERTICAL, 0);
    gtk_container_add(GTK_CONTAINER(app->window), root);
    GtkWidget *header = gtk_box_new(GTK_ORIENTATION_VERTICAL, 5);
    style(header, "header");
    pack(header, label("ARM6   六轴机械臂控制台", "brand"), FALSE);
    pack(header, label("串口总线舵机  /  独立目标角度  /  原生 GTK 界面", "subtitle"), FALSE);
    pack(root, header, FALSE);
    GtkWidget *scroll = gtk_scrolled_window_new(NULL, NULL);
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(scroll), GTK_POLICY_AUTOMATIC, GTK_POLICY_AUTOMATIC);
    pack(root, scroll, TRUE);
    GtkWidget *body = gtk_box_new(GTK_ORIENTATION_VERTICAL, 14);
    gtk_container_set_border_width(GTK_CONTAINER(body), 18);
    gtk_container_add(GTK_CONTAINER(scroll), body);
    app->notice = label("", NULL);
    style(app->notice, "notice");
    gtk_label_set_line_wrap(GTK_LABEL(app->notice), TRUE);
    gtk_label_set_max_width_chars(GTK_LABEL(app->notice), 115);
    pack(body, app->notice, FALSE);
    GtkWidget *main_row = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 14);
    pack(body, main_row, FALSE);
    GtkWidget *connection = gtk_box_new(GTK_ORIENTATION_VERTICAL, 7);
    style(connection, "card");
    gtk_container_set_border_width(GTK_CONTAINER(connection), 16);
    gtk_widget_set_size_request(connection, 235, -1);
    gtk_widget_set_valign(connection, GTK_ALIGN_FILL);
    pack(main_row, connection, FALSE);
    pack(connection, label("连接与输出", "axis-title"), FALSE);
    app->simulation = gtk_check_button_new_with_label("模拟模式（不打开串口）");
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(app->simulation), TRUE);
    pack(connection, app->simulation, FALSE);
    pack(connection, label("串口设备", "muted"), FALSE);
    app->device = gtk_entry_new();
    gtk_entry_set_text(GTK_ENTRY(app->device), app->config.device);
    gtk_entry_set_max_length(GTK_ENTRY(app->device), 255);
    gtk_entry_set_width_chars(GTK_ENTRY(app->device), 20);
    pack(connection, app->device, FALSE);
    pack(connection, label("波特率 · 8N1", "muted"), FALSE);
    app->baud = gtk_combo_box_text_new();
    for (unsigned i = 0; i < G_N_ELEMENTS(baud_rates); ++i) {
        char text[24];
        g_snprintf(text, sizeof(text), "%u", baud_rates[i]);
        gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(app->baud), text);
        if (baud_rates[i] == app->config.baud)
            gtk_combo_box_set_active(GTK_COMBO_BOX(app->baud), (gint)i);
    }
    pack(connection, app->baud, FALSE);
    app->connection = gtk_button_new_with_label("连接");
    style(app->connection, "primary");
    pack(connection, app->connection, FALSE);
    g_signal_connect(app->connection, "clicked", G_CALLBACK(on_connection), app);
    pack(connection, gtk_separator_new(GTK_ORIENTATION_HORIZONTAL), FALSE);
    pack(connection, label("运动时间（ms）", "muted"), FALSE);
    app->duration = gtk_spin_button_new_with_range(0, 50000, 50);
    gtk_spin_button_set_value(GTK_SPIN_BUTTON(app->duration), app->config.duration_ms);
    pack(connection, app->duration, FALSE);
    app->arm = gtk_check_button_new_with_label("启用实机输出");
    pack(connection, app->arm, FALSE);
    g_signal_connect(app->arm, "toggled", G_CALLBACK(on_arm), app);
    app->poll = gtk_check_button_new_with_label("轮询读取位置");
    pack(connection, app->poll, FALSE);
    g_signal_connect(app->poll, "toggled", G_CALLBACK(on_poll), app);
    GtkWidget *poll_hint = label("每 0.5 秒读取一轴\n六轴完整刷新约 3 秒", "small");
    pack(connection, poll_hint, FALSE);
    GtkWidget *axes = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(axes), 12);
    gtk_grid_set_column_spacing(GTK_GRID(axes), 12);
    gtk_grid_set_column_homogeneous(GTK_GRID(axes), TRUE);
    gtk_widget_set_hexpand(axes, TRUE);
    pack(main_row, axes, TRUE);
    for (unsigned i = 0; i < ARM6_AXES; ++i)
        gtk_grid_attach(GTK_GRID(axes), make_axis_card(app, i),
                         (gint)(i % 3U), (gint)(i / 3U), 1, 1);
    GtkWidget *bottom = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 16);
    gtk_container_set_border_width(GTK_CONTAINER(bottom), 16);
    pack(root, bottom, FALSE);
    GtkWidget *status_column = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
    app->status = label("尚未连接 · 默认模拟模式", "status");
    gtk_label_set_line_wrap(GTK_LABEL(app->status), TRUE);
    pack(status_column, app->status, FALSE);
    GtkWidget *stop_hint = label("软件停止使用广播 #255PDST；不能替代硬件急停。断开连接 / 退出程序不会停止已发出的动作。", "small");
    gtk_label_set_line_wrap(GTK_LABEL(stop_hint), TRUE);
    gtk_label_set_max_width_chars(GTK_LABEL(stop_hint), 80);
    pack(status_column, stop_hint, FALSE);
    pack(bottom, status_column, TRUE);
    app->stop = gtk_button_new_with_label("软件停止  ·  Esc");
    style(app->stop, "danger");
    pack(bottom, app->stop, FALSE);
    g_signal_connect(app->stop, "clicked", G_CALLBACK(on_stop), app);
    pack(body, label("通信日志 · 保留最近 150 行", "muted"), FALSE);
    GtkWidget *log_scroll = gtk_scrolled_window_new(NULL, NULL);
    gtk_widget_set_size_request(log_scroll, -1, 115);
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(log_scroll), GTK_POLICY_AUTOMATIC, GTK_POLICY_AUTOMATIC);
    app->log_view = gtk_text_view_new();
    gtk_text_view_set_editable(GTK_TEXT_VIEW(app->log_view), FALSE);
    gtk_text_view_set_cursor_visible(GTK_TEXT_VIEW(app->log_view), FALSE);
    gtk_text_view_set_left_margin(GTK_TEXT_VIEW(app->log_view), 10);
    gtk_text_view_set_right_margin(GTK_TEXT_VIEW(app->log_view), 10);
    gtk_text_view_set_top_margin(GTK_TEXT_VIEW(app->log_view), 8);
    gtk_container_add(GTK_CONTAINER(log_scroll), app->log_view);
    app->log_buffer = gtk_text_view_get_buffer(GTK_TEXT_VIEW(app->log_view));
    pack(body, log_scroll, TRUE);
    gtk_widget_show_all(app->window);
    char message[384];
    g_snprintf(message, sizeof(message), "配置：%s；%s。",
        app->config_path ? app->config_path : "内置演示配置",
        app->config.calibrated ? "已标记为完成标定" : "未标定，实机动作锁定");
    append_log(app, message);
    append_log(app, "目标值与读回值分开显示。连接、启用输出、重连均不会自动驱动舵机。" );
}

static void print_usage(const char *program)
{
    g_print("Usage: %s [--config FILE] [--smoke-test | --self-test]\n"
            "Native GTK3 six-axis controller. Starts in simulation mode.\n"
            "--smoke-test uses simulation only and exits automatically.\n", program);
}

int main(int argc, char **argv)
{
    App app;
    memset(&app, 0, sizeof(app));
    arm6_config_defaults(&app.config);
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--config") == 0 && i + 1 < argc)
            app.config_path = argv[++i];
        else if (strcmp(argv[i], "--smoke-test") == 0 || strcmp(argv[i], "--self-test") == 0)
            app.smoke_test = TRUE;
        else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            print_usage(argv[0]);
            return 2;
        }
    }
    if (app.config_path) {
        char error[256];
        int result = arm6_config_load(app.config_path, &app.config, error, sizeof(error));
        if (result != ARM6_OK) {
            fprintf(stderr, "Invalid config: %s (%s)\n", error, arm6_error_string(result));
            return 2;
        }
    }
    if (arm6_config_validate(&app.config) != ARM6_OK) {
        fprintf(stderr, "Invalid configuration; refusing to start.\n");
        return 2;
    }
    if (!gtk_init_check(NULL, NULL)) {
        fprintf(stderr, "GTK display unavailable. Run on the Raspberry Pi desktop,\n"
                        "or use xvfb-run -a arm6_gui --smoke-test for a simulation test.\n");
        return 2;
    }
    g_mutex_init(&app.shared.mutex);
    g_cond_init(&app.shared.condition);
    app.shared.config = app.config;
    app.shared.simulation = TRUE;
    g_strlcpy(app.shared.status, "尚未连接 · 默认模拟模式", sizeof(app.shared.status));
    app.events = g_async_queue_new_full(g_free);
    build_ui(&app);
    app.worker = g_thread_new("arm6-serial", worker_main, &app);
    app.smoke_start = g_get_monotonic_time();
    g_timeout_add(50, refresh_ui, &app);
    gtk_main();
    g_thread_join(app.worker);
    gtk_widget_destroy(app.window);
    g_async_queue_unref(app.events);
    g_cond_clear(&app.shared.condition);
    g_mutex_clear(&app.shared.mutex);
    return app.exit_code;
}
