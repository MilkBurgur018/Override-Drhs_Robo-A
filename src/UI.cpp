/*
LVGL rule of thumb: only touch LVGL objects from LVGL callbacks / timers.
Everything that changes on screen is updated from ONE lv_timer (ui_tick),
and other tasks talk to the UI through UI_Log() (a mutex-protected queue).
*/
#include "main.h"
#include "liblvgl/lvgl.h"
#include "globals.hpp"
#include "auton.hpp"
#include "UI.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <vector>
//sum config, contexpr to speed up compile-time evaluation
static constexpr uint32_t AUTON_TIME_DEFAULT_MS = 15000;  // debug-screen timer limit at boot (arrows change it)
static constexpr uint32_t AUTON_TIME_MIN_MS     = 1000;
static constexpr uint32_t AUTON_TIME_MAX_MS     = 60000;
static constexpr uint32_t AUTON_TIME_STEP_MS    = 1000;   // one arrow tap (keep a multiple of 1000, the label shows whole seconds)
static constexpr uint32_t TICK_MS         = 100;    // how often the screen refreshes
static constexpr double   MOTOR_HOT_C     = 55.0;   // V5 motors start to throttle here
static constexpr double   BATTERY_LOW_PCT = 25.0;
static constexpr size_t   LOG_MAX_LINES   = 40;     // lines kept in the Events console
static constexpr size_t   LOG_MAX_PENDING = 64;     // queue size between tasks and the UI
//colors
static constexpr uint32_t COL_BG     = 0x10151C;
static constexpr uint32_t COL_CARD   = 0x1B2330;
static constexpr uint32_t COL_TEXT   = 0xE8EDF3;
static constexpr uint32_t COL_MUTED  = 0x8A97A8;
static constexpr uint32_t COL_ACCENT = 0x2F81F7;
static constexpr uint32_t COL_GOOD   = 0x3FB950;
static constexpr uint32_t COL_WARN   = 0xD29922;
static constexpr uint32_t COL_BAD    = 0xF85149;
// hex to lv_color_t conversion
static lv_color_t C(uint32_t hex) { return lv_color_hex(hex); }

//enum for tabs, connects tab name to index of list.
enum Tab { TAB_AUTON, TAB_DRIVER, TAB_SENSORS, TAB_MOTORS, TAB_EVENTS };

// shared styles (must live forever, hence static)
static lv_style_t st_card, st_btn, st_btn_sel, st_btn_off;

//TABS

// screens / tabs
static lv_obj_t* main_screen;
static lv_obj_t* tabview;
static lv_obj_t* tab_page[5];

// Auton tab
static lv_obj_t* auton_buttons[AUTON_SLOTS];
static lv_obj_t* auton_dialogue;
static lv_obj_t* next_btn;

// Driver tab (value labels of each card)
static lv_obj_t *drv_mode, *drv_lift, *drv_spin, *drv_angle, *drv_batt, *drv_ctrl;

// Sensors tab
static lv_obj_t *sen_imu, *sen_vert, *sen_horiz, *sen_x, *sen_y, *sen_theta;

// Motors tab
static lv_obj_t* motor_table;

// Events tab
static lv_obj_t* event_console;

// Debug screen
enum DbgState { DBG_READY, DBG_RUNNING, DBG_STOPPING, DBG_DONE, DBG_STOPPED, DBG_TIMEUP };
static lv_obj_t* debug_screen;
static lv_obj_t *dbg_name, *dbg_timer, *dbg_bar, *dbg_status, *dbg_pose;
static lv_obj_t *dbg_run_btn, *dbg_stop_btn, *dbg_back_btn;
static lv_obj_t *dbg_limit_lbl, *dbg_limit_down, *dbg_limit_up, *dbg_auto_btn, *dbg_auto_lbl;
static std::atomic<int>      dbg_state{DBG_READY};
static std::atomic<uint32_t> dbg_start_ms{0};
static std::atomic<uint32_t> dbg_elapsed_ms{0};   // frozen value once finished/stopped
static std::atomic<uint32_t> dbg_limit_ms{AUTON_TIME_DEFAULT_MS};  // timer length (progress bar + optional auto-stop)
static std::atomic<bool>     dbg_auto_stop{false};  // option: stop the run when the timer reaches the limit
static std::atomic<bool>     dbg_stop_req{false};   // set by the Stop button, acted on by the supervisor task
static std::unique_ptr<pros::Task> dbg_task;      // the task running the auton itself

// PID tuning screen (reached from the Sensors tab's Next button)
enum TuneGain { LAT_KP, LAT_KD, ANG_KP, ANG_KD, TUNE_COUNT };
static constexpr float TUNE_STEP = 1.0f;          // one arrow tap changes a gain by this much
static lv_obj_t* tune_screen;
static lv_obj_t* tune_val_lbl[TUNE_COUNT];        // the 4 value displays
static lv_obj_t *tune_status, *tune_reinit_btn, *tune_back_btn;
static float tune_val[TUNE_COUNT];                // what the screen shows (staged by the arrows)
static float tune_applied[TUNE_COUNT];            // what the chassis PIDs are really using

// Event log: any task pushes into log_pending, the UI tick moves it to the console
static pros::Mutex log_mutex;
static std::deque<std::string> log_pending;
static std::deque<std::string> log_lines;

// LVGL's built-in printf has floats disabled in lv_conf.h (LV_SPRINTF_DISABLE_FLOAT),
// so numbers are formatted with the normal snprintf and handed over as text.
static void set_text(lv_obj_t* label, const char* txt) {
    if (std::strcmp(lv_label_get_text(label), txt) != 0) lv_label_set_text(label, txt);  // skip needless redraws
}

// value label of a card: text + color in one go
static void set_card(lv_obj_t* label, const char* txt, uint32_t color = COL_TEXT) {
    set_text(label, txt);
    lv_obj_set_style_text_color(label, C(color), 0);
}

// "12.3" or "---" when the sensor returned PROS_ERR_F (infinity) / NaN
static void fmt_num(char* out, size_t n, double v, int decimals) {
    if (!std::isfinite(v)) std::snprintf(out, n, "---");
    else                   std::snprintf(out, n, "%.*f", decimals, v);
}

// rotation sensors report centidegrees, PROS_ERR on failure
static double centideg_to_deg(int32_t c) { return c == PROS_ERR ? NAN : c / 100.0; }

static void set_enabled(lv_obj_t* obj, bool enabled) {
    bool is_disabled = lv_obj_has_state(obj, LV_STATE_DISABLED);
    if (enabled && is_disabled)       lv_obj_remove_state(obj, LV_STATE_DISABLED);
    else if (!enabled && !is_disabled) lv_obj_add_state(obj, LV_STATE_DISABLED);
}

static void init_styles() {
    lv_style_init(&st_card);
    lv_style_set_bg_color(&st_card, C(COL_CARD));
    lv_style_set_bg_opa(&st_card, LV_OPA_COVER);
    lv_style_set_radius(&st_card, 8);
    lv_style_set_border_width(&st_card, 0);
    lv_style_set_pad_all(&st_card, 8);

    lv_style_init(&st_btn);
    lv_style_set_bg_color(&st_btn, C(COL_CARD));
    lv_style_set_bg_opa(&st_btn, LV_OPA_COVER);
    lv_style_set_radius(&st_btn, 8);
    lv_style_set_border_width(&st_btn, 2);
    lv_style_set_border_color(&st_btn, C(0x2B3646));
    lv_style_set_shadow_width(&st_btn, 0);
    lv_style_set_text_color(&st_btn, C(COL_TEXT));

    lv_style_init(&st_btn_sel);                       // applied in LV_STATE_CHECKED
    lv_style_set_bg_color(&st_btn_sel, C(COL_ACCENT));
    lv_style_set_border_color(&st_btn_sel, C(0x8FB8F7));

    lv_style_init(&st_btn_off);                       // applied in LV_STATE_DISABLED
    lv_style_set_bg_color(&st_btn_off, C(COL_BG));
    lv_style_set_border_color(&st_btn_off, C(COL_CARD));
    lv_style_set_text_color(&st_btn_off, C(0x4A5566));
}

static void style_button(lv_obj_t* btn) {
    lv_obj_add_style(btn, &st_btn, 0);
    lv_obj_add_style(btn, &st_btn_sel, LV_STATE_CHECKED);
    lv_obj_add_style(btn, &st_btn_off, LV_STATE_DISABLED);
}

// button + centered label in one call
static lv_obj_t* make_button(lv_obj_t* parent, const char* text) {
    lv_obj_t* btn = lv_button_create(parent);
    style_button(btn);
    lv_obj_t* label = lv_label_create(btn);
    lv_label_set_text(label, text);
    lv_label_set_long_mode(label, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(label, LV_PCT(90));
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(label);
    return btn;
}

// strips the padding / border / scrolling every tab page gets by default
static void reset_tab_page(lv_obj_t* page) {
    lv_obj_set_scroll_dir(page, LV_DIR_NONE);
    lv_obj_set_style_pad_all(page, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_gap(page, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(page, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(page, C(COL_BG), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(page, LV_OPA_COVER, LV_PART_MAIN);
}

// A 3x2 wrap-grid of cards (136x112 each by default). Returns the container.
static lv_obj_t* make_card_grid(lv_obj_t* parent, int32_t height = LV_PCT(100)) {
    lv_obj_t* grid = lv_obj_create(parent);
    lv_obj_set_size(grid, LV_PCT(100), height);
    lv_obj_set_style_bg_opa(grid, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(grid, 0, 0);
    lv_obj_set_style_pad_all(grid, 2, 0);
    lv_obj_set_style_pad_gap(grid, 4, 0);
    lv_obj_remove_flag(grid, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(grid, LV_FLEX_FLOW_ROW_WRAP);
    return grid;
}

// One stat card: small grey title on top, big value in the middle.
// Returns the VALUE label so the update function can change it.
static lv_obj_t* make_card(lv_obj_t* grid, const char* title, int32_t height = 112) {
    lv_obj_t* card = lv_obj_create(grid);
    lv_obj_set_size(card, 136, height);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_style(card, &st_card, 0);

    lv_obj_t* t = lv_label_create(card);
    lv_label_set_text(t, title);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t, C(COL_MUTED), 0);
    lv_obj_align(t, LV_ALIGN_TOP_LEFT, 0, 0);

    lv_obj_t* v = lv_label_create(card);
    lv_label_set_text(v, "---");
    lv_label_set_long_mode(v, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(v, LV_PCT(100));
    lv_obj_set_style_text_font(v, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(v, C(COL_TEXT), 0);
    lv_obj_set_style_text_align(v, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(v, LV_ALIGN_CENTER, 0, 8);
    return v;
}

// ---- Motor list: one place that knows which motors exist ------------------
struct MotorSrc  { const char* name; pros::MotorGroup* group; pros::Motor* single; };
struct MotorInfo { char name[20]; int port; double temp; double rpm; };

static const MotorSrc MOTOR_SRCS[] = {
    {"L Drive",   &left_mg,   nullptr},
    {"R Drive",   &right_mg,  nullptr},
    {"Lift",      &lift,      nullptr},
    {"Claw Ang",  nullptr,    &claw_angle},
    {"Banshee",   nullptr,    &banshee},
};
static constexpr int MAX_MOTORS = 16;

// Fills `out` with every motor's name/port/temp/rpm. Returns how many.
static int read_motors(MotorInfo* out, int max) {
    int n = 0;
    for (const MotorSrc& s : MOTOR_SRCS) {
        if (s.group) {
            std::vector<int8_t> ports = s.group->get_port_all();
            std::vector<double> temps = s.group->get_temperature_all();
            std::vector<double> vels  = s.group->get_actual_velocity_all();
            for (size_t i = 0; i < ports.size() && n < max; i++, n++) {
                if (ports.size() > 1) std::snprintf(out[n].name, sizeof out[n].name, "%s %d", s.name, (int)i + 1);
                else                  std::snprintf(out[n].name, sizeof out[n].name, "%s", s.name);
                out[n].port = std::abs((int)ports[i]);
                out[n].temp = i < temps.size() ? temps[i] : NAN;
                out[n].rpm  = i < vels.size()  ? vels[i]  : NAN;
            }
        } else if (n < max) {
            std::snprintf(out[n].name, sizeof out[n].name, "%s", s.name);
            out[n].port = std::abs((int)s.single->get_port());
            out[n].temp = s.single->get_temperature();
            out[n].rpm  = s.single->get_actual_velocity();
            n++;
        }
    }
    return n;
}

// ============================================================================
// 4. TAB BUILDERS
// ============================================================================

// ---------------------------------------------------------------- Auton tab
static void select_auton(int idx) {
    AutonIndex = idx;                                    // <- this is what autonomous() reads
    for (int i = 0; i < AUTON_SLOTS; i++) {
        if (i == idx) lv_obj_add_state(auton_buttons[i], LV_STATE_CHECKED);
        else          lv_obj_remove_state(auton_buttons[i], LV_STATE_CHECKED);
    }
    char buf[48];
    std::snprintf(buf, sizeof buf, "Selected: %s", autons[idx].name);
    lv_label_set_text(auton_dialogue, buf);
    lv_obj_set_style_text_color(auton_dialogue, C(COL_GOOD), 0);
    set_enabled(next_btn, true);
    UI_Log("Auton selected: %s", autons[idx].name);
}

static void on_auton_btn(lv_event_t* e) {
    int idx = (int)(intptr_t)lv_event_get_user_data(e);   // index we attached when creating the button
    select_auton(idx);
}

static void show_debug_screen();   // defined in section 5

static void on_next_btn(lv_event_t*) {
    if (AutonIndex >= 0) show_debug_screen();
}

static void build_auton_tab(lv_obj_t* page) {
    // 420 x 200 grid of 3 columns x 2 rows, 140 x 100 each
    static int32_t col_dsc[] = {140, 140, 140, LV_GRID_TEMPLATE_LAST};
    static int32_t row_dsc[] = {100, 100, LV_GRID_TEMPLATE_LAST};

    lv_obj_t* grid = lv_obj_create(page);
    lv_obj_set_size(grid, 420, 200);
    lv_obj_align(grid, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_opa(grid, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(grid, 4, 0);
    lv_obj_set_style_pad_gap(grid, 4, 0);
    lv_obj_set_style_border_width(grid, 0, 0);
    lv_obj_remove_flag(grid, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_grid_dsc_array(grid, col_dsc, row_dsc);

    for (int i = 0; i < AUTON_SLOTS; i++) {
        auton_buttons[i] = make_button(grid, autons[i].name);
        lv_obj_set_grid_cell(auton_buttons[i], LV_GRID_ALIGN_STRETCH, i % 3, 1,
                                                LV_GRID_ALIGN_STRETCH, i / 3, 1);
        if (autons[i].run) lv_obj_add_event_cb(auton_buttons[i], on_auton_btn, LV_EVENT_CLICKED, (void*)(intptr_t)i);
        else               lv_obj_add_state(auton_buttons[i], LV_STATE_DISABLED);   // empty slot
    }

    // bottom bar (420 x 40): dialogue on the left, Next on the right
    auton_dialogue = lv_label_create(page);
    lv_label_set_text(auton_dialogue, "No autonomous selected.");
    lv_obj_set_style_text_color(auton_dialogue, C(COL_MUTED), 0);
    lv_obj_align(auton_dialogue, LV_ALIGN_BOTTOM_LEFT, 8, -12);

    next_btn = make_button(page, "Next");
    lv_obj_set_size(next_btn, 70, 36);
    lv_obj_align(next_btn, LV_ALIGN_BOTTOM_RIGHT, -4, -2);
    lv_obj_add_event_cb(next_btn, on_next_btn, LV_EVENT_CLICKED, nullptr);
    set_enabled(next_btn, false);                         // nothing to go to until something is selected

    // if AutonIndex was set before the UI came up, reflect it
    if (AutonIndex >= 0 && AutonIndex < AUTON_SLOTS && autons[AutonIndex].run) select_auton(AutonIndex);
}

// --------------------------------------------------------------- Driver tab
static void build_driver_tab(lv_obj_t* page) {
    lv_obj_t* grid = make_card_grid(page);
    drv_mode  = make_card(grid, "MODE");
    drv_lift  = make_card(grid, "LIFT");
    drv_spin  = make_card(grid, "CLAW SPIN");
    drv_angle = make_card(grid, "CLAW ANGLE");
    drv_batt  = make_card(grid, "BATTERY");
    drv_ctrl  = make_card(grid, "CONTROLLER");
}

static void update_driver() {
    // mode (who is driving the robot right now)
    if (autonDebugRunning)                     set_card(drv_mode, "Auton Dbg", COL_WARN);
    else if (!pros::competition::is_connected()) set_card(drv_mode, "Practice", COL_TEXT);
    else if (pros::competition::is_disabled())   set_card(drv_mode, "Disabled", COL_BAD);
    else if (pros::competition::is_autonomous()) set_card(drv_mode, "Auton", COL_WARN);
    else                                         set_card(drv_mode, "Driver", COL_GOOD);

    // lift: L2 = up (+), L1 = down (-). Judged from actual motor speed.
    std::vector<double> v = lift.get_actual_velocity_all();
    double avg = 0;
    for (double x : v) avg += x;
    if (!v.empty()) avg /= v.size();
    if (avg > 5)       set_card(drv_lift, "UP", COL_GOOD);
    else if (avg < -5) set_card(drv_lift, "DOWN", COL_ACCENT);
    else               set_card(drv_lift, "HOLD", COL_MUTED);

    // banshee claw spin: X = forward, A = reverse
    double sv = banshee.get_actual_velocity();
    if (sv > 5)       set_card(drv_spin, "FORWARD", COL_GOOD);
    else if (sv < -5) set_card(drv_spin, "REVERSE", COL_ACCENT);
    else              set_card(drv_spin, "OFF", COL_MUTED);

    // claw angle: B toggles between two positions (see Ideas.txt).
    // ASSUMPTION: bool starts false = "Down" (intake), true = "Level" (grab).
    set_card(drv_angle, banshee_pos_bool ? "LEVEL" : "DOWN", COL_TEXT);

    char buf[24];
    double batt = pros::battery::get_capacity();
    std::snprintf(buf, sizeof buf, "%.0f%%", batt);
    set_card(drv_batt, buf, batt < BATTERY_LOW_PCT ? COL_BAD : COL_GOOD);

    if (master.is_connected()) {
        std::snprintf(buf, sizeof buf, "Linked %d%%", (int)master.get_battery_level());
        set_card(drv_ctrl, buf, COL_GOOD);
    } else {
        set_card(drv_ctrl, "LOST", COL_BAD);
    }
}

//Sensors tab
static void show_tune_screen();   // defined in section 5b

static void on_sensors_next(lv_event_t*) {
    show_tune_screen();
}

static void build_sensors_tab(lv_obj_t* page) {
    // 420 x 200 grid (cards 96 tall) so the bottom 40px bar is free for Next, like the Auton tab
    lv_obj_t* grid = make_card_grid(page, 200);
    sen_imu   = make_card(grid, "IMU HEADING", 96);
    sen_vert  = make_card(grid, "VERT WHEEL (deg)", 96);
    sen_horiz = make_card(grid, "HORIZ WHEEL (deg)", 96);
    sen_x     = make_card(grid, "ODOM X (in)", 96);
    sen_y     = make_card(grid, "ODOM Y (in)", 96);
    sen_theta = make_card(grid, "ODOM THETA", 96);

    lv_obj_t* next = make_button(page, "Next");
    lv_obj_set_size(next, 70, 36);
    lv_obj_align(next, LV_ALIGN_BOTTOM_RIGHT, -4, -2);
    lv_obj_add_event_cb(next, on_sensors_next, LV_EVENT_CLICKED, nullptr);
}

static void update_sensors() {
    char buf[24];

    if (imu.is_calibrating()) set_card(sen_imu, "Calib...", COL_WARN);
    else { fmt_num(buf, sizeof buf, imu.get_heading(), 1); set_card(sen_imu, buf); }

    fmt_num(buf, sizeof buf, centideg_to_deg(para_rot.get_position()), 1);
    set_card(sen_vert, buf);
    fmt_num(buf, sizeof buf, centideg_to_deg(the_hozzy_one.get_position()), 1);
    set_card(sen_horiz, buf);

    lemlib::Pose pose = chassis.getPose();   // x, y in inches, theta in degrees
    fmt_num(buf, sizeof buf, pose.x, 2);     set_card(sen_x, buf);
    fmt_num(buf, sizeof buf, pose.y, 2);     set_card(sen_y, buf);
    fmt_num(buf, sizeof buf, pose.theta, 1); set_card(sen_theta, buf);
}

//Motors tab
static void build_motors_tab(lv_obj_t* page) {
    MotorInfo motors[MAX_MOTORS];
    int count = read_motors(motors, MAX_MOTORS);

    motor_table = lv_table_create(page);
    lv_table_set_column_count(motor_table, 4);
    lv_table_set_row_count(motor_table, count + 1);          // +1 header row
    lv_table_set_column_width(motor_table, 0, 150);
    lv_table_set_column_width(motor_table, 1, 70);
    lv_table_set_column_width(motor_table, 2, 100);
    lv_table_set_column_width(motor_table, 3, 100);
    lv_obj_set_size(motor_table, 420, LV_SIZE_CONTENT);
    lv_obj_remove_flag(motor_table, LV_OBJ_FLAG_SCROLLABLE);

    // dark transparent look
    lv_obj_set_style_bg_opa(motor_table, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(motor_table, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(motor_table, LV_OPA_TRANSP, LV_PART_ITEMS);
    lv_obj_set_style_text_color(motor_table, C(COL_TEXT), LV_PART_ITEMS);
    lv_obj_set_style_border_color(motor_table, C(COL_CARD), LV_PART_ITEMS);
    lv_obj_set_style_pad_ver(motor_table, 3, LV_PART_ITEMS);

    lv_table_set_cell_value(motor_table, 0, 0, "Motor");
    lv_table_set_cell_value(motor_table, 0, 1, "Port");
    lv_table_set_cell_value(motor_table, 0, 2, "Temp");
    lv_table_set_cell_value(motor_table, 0, 3, "RPM");
    for (int i = 0; i < count; i++) {
        lv_table_set_cell_value(motor_table, i + 1, 0, motors[i].name);
        lv_table_set_cell_value_fmt(motor_table, i + 1, 1, "%d", motors[i].port);
    }
}

static void update_motors() {
    MotorInfo motors[MAX_MOTORS];
    int count = read_motors(motors, MAX_MOTORS);
    char buf[24];
    for (int i = 0; i < count; i++) {
        if (std::isfinite(motors[i].temp)) {
            std::snprintf(buf, sizeof buf, "%.0f C%s", motors[i].temp, motors[i].temp >= MOTOR_HOT_C ? " !" : "");
        } else std::snprintf(buf, sizeof buf, "---");
        lv_table_set_cell_value(motor_table, i + 1, 2, buf);

        fmt_num(buf, sizeof buf, motors[i].rpm, 0);
        lv_table_set_cell_value(motor_table, i + 1, 3, buf);
    }
}

// --------------------------------------------------------------- Events tab
static void build_events_tab(lv_obj_t* page) {
    event_console = lv_textarea_create(page);
    lv_obj_set_size(event_console, LV_PCT(100), LV_PCT(100));
    lv_textarea_set_text_selection(event_console, false);
    lv_textarea_set_cursor_click_pos(event_console, false);
    lv_obj_set_style_bg_color(event_console, C(0x0B0F14), 0);
    lv_obj_set_style_border_width(event_console, 0, 0);
    lv_obj_set_style_radius(event_console, 0, 0);
    lv_obj_set_style_text_color(event_console, C(0x7CE38B), 0);        // terminal green
    lv_obj_set_style_text_font(event_console, &lv_font_montserrat_12, 0);
}

// Called from ANY task. Only queues; the UI tick draws it.
void UI_Log(const char* fmt, ...) {
    char msg[96];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(msg, sizeof msg, fmt, args);
    va_end(args);

    uint32_t t = pros::millis();
    char line[128];
    std::snprintf(line, sizeof line, "[%02u:%02u.%u] %s",
                  (unsigned)(t / 60000), (unsigned)((t / 1000) % 60), (unsigned)((t / 100) % 10), msg);

    std::lock_guard<pros::Mutex> lock(log_mutex);
    if (log_pending.size() >= LOG_MAX_PENDING) log_pending.pop_front();
    log_pending.emplace_back(line);
}

// UI tick only: move queued lines into the console
static void drain_log() {
    {
        std::lock_guard<pros::Mutex> lock(log_mutex);
        if (log_pending.empty()) return;
        for (auto& l : log_pending) log_lines.push_back(std::move(l));
        log_pending.clear();
    }
    while (log_lines.size() > LOG_MAX_LINES) log_lines.pop_front();

    std::string text;
    for (const auto& l : log_lines) { text += l; text += '\n'; }
    lv_textarea_set_text(event_console, text.c_str());
    lv_textarea_set_cursor_pos(event_console, LV_TEXTAREA_CURSOR_LAST);   // keep scrolled to newest
}

// Watches robot state and logs changes. Runs every tick regardless of tab.
static void poll_events(uint32_t tick) {
    static bool first = true;
    static int  last_mode = -1;
    static bool last_ctrl = false, last_cal = false, batt_low = false;
    static bool hot[MAX_MOTORS] = {};

    // competition / driver state
    int mode;
    if (!pros::competition::is_connected())     mode = 0;
    else if (pros::competition::is_disabled())  mode = 1;
    else if (pros::competition::is_autonomous()) mode = 2;
    else                                        mode = 3;
    if (mode != last_mode) {
        static const char* names[] = {"Practice (no comp ctrl)", "Disabled", "Autonomous", "Driver control"};
        UI_Log("Mode: %s", names[mode]);
        last_mode = mode;
    }

    bool ctrl = master.is_connected();
    if (first || ctrl != last_ctrl) { UI_Log("Controller %s", ctrl ? "connected" : "DISCONNECTED"); last_ctrl = ctrl; }

    bool cal = imu.is_calibrating();
    if (cal != last_cal) { UI_Log(cal ? "IMU calibrating..." : "IMU calibrated"); last_cal = cal; }

    // slower checks, once per second
    if (tick % (1000 / TICK_MS) == 0) {
        double batt = pros::battery::get_capacity();
        if (!batt_low && batt < BATTERY_LOW_PCT)  { UI_Log("Battery LOW: %.0f%%", batt); batt_low = true; }
        else if (batt_low && batt > BATTERY_LOW_PCT + 5) batt_low = false;

        MotorInfo motors[MAX_MOTORS];
        int count = read_motors(motors, MAX_MOTORS);
        for (int i = 0; i < count; i++) {
            bool h = std::isfinite(motors[i].temp) && motors[i].temp >= MOTOR_HOT_C;
            if (h && !hot[i])       UI_Log("%s (port %d) HOT: %.0f C", motors[i].name, motors[i].port, motors[i].temp);
            else if (!h && hot[i])  UI_Log("%s (port %d) cooled down", motors[i].name, motors[i].port);
            hot[i] = h;
        }
    }
    first = false;
}

// ============================================================================
// 5. AUTON DEBUG SCREEN  (run an auton from the brain, no field controller)
// ============================================================================

// Runs in its own task: autons block (chassis.turnToHeading waits, etc.) and
// would freeze the touchscreen if run from a button callback.
static void debug_task_fn(void*) {
    int idx = AutonIndex;
    if (idx >= 0 && idx < AUTON_SLOTS && autons[idx].run) autons[idx].run();

    // The auton returned by itself. Only one of "finish" and "stop" can win this race:
    int expected = DBG_RUNNING;
    if (dbg_state.compare_exchange_strong(expected, DBG_DONE)) {
        dbg_elapsed_ms = pros::millis() - dbg_start_ms;
        autonDebugRunning = false;                   // hands the robot back to opcontrol
        UI_Log("Debug run done in %.1fs", dbg_elapsed_ms / 1000.0);
        return;
    }
    // Lost the race: the supervisor is stopping us and is about to remove() this task.
    // Park here (not returning) so the task handle stays valid until it does.
    while (true) pros::delay(1000);
}

// Kills the running auton AND its LemLib motions, and leaves LemLib usable afterwards,
// so tuning kP/kD never needs a program restart.
//
// Why not just task->remove()? Every synchronous LemLib motion (turnToHeading, moveToPoint,
// ...) takes an internal mutex when it starts and gives it back when it ends. Deleting the
// task in the middle of a motion means that mutex is never given back, so the NEXT motion
// waits on it forever and the chassis stays "in motion" until the program is restarted.
//
// So instead: cancel the motions first (their loops exit and release the mutex themselves),
// and only delete the task at an instant when LemLib reports nothing running. This runs in
// the supervisor task, which has a HIGHER priority than the auton task, so between the
// isInMotion() check and remove() the auton task cannot sneak in and start another motion.
static void stop_auton_run(bool time_up) {
    int expected = DBG_RUNNING;
    if (!dbg_state.compare_exchange_strong(expected, DBG_STOPPING)) return;   // auton already finished
    uint32_t elapsed = pros::millis() - dbg_start_ms;
    dbg_elapsed_ms = elapsed;                        // the on-screen timer freezes here

    bool clean = false;
    for (int i = 0; i < 50 && !clean; i++) {         // each pass ~10 ms, give up after ~0.5 s
        chassis.cancelAllMotions();                  // running motion loops notice, stop the drive, exit
        clean = !chassis.isInMotion();               // false if the auton already started another motion
    }
    if (dbg_task) dbg_task->remove();                // no blocking call between the check above and this
    if (!clean) {
        chassis.cancelAllMotions();                  // best effort: at least clear LemLib's flags
        UI_Log("Stop: auton was force-killed mid-motion. If the next run hangs, restart the program");
    }

    // stop everything an auton might be driving
    left_mg.brake();
    right_mg.brake();
    lift.brake();
    banshee.brake();
    intake.brake();
    claw_angle.brake();

    if (time_up) UI_Log("Time limit reached - auton stopped at %.1fs", elapsed / 1000.0);
    else         UI_Log("Debug run STOPPED at %.1fs", elapsed / 1000.0);
    dbg_state = time_up ? DBG_TIMEUP : DBG_STOPPED;  // last: this is what re-enables Run / Back
    autonDebugRunning = false;                       // opcontrol gets the robot back
}

// One per run. Watches the Stop button and the (optional) time limit, 10 ms resolution.
static void supervisor_fn(void*) {
    while (dbg_state == DBG_RUNNING) {
        bool stop_pressed = dbg_stop_req;
        bool time_up = dbg_auto_stop && (pros::millis() - dbg_start_ms >= dbg_limit_ms);
        if (stop_pressed || time_up) {
            stop_auton_run(!stop_pressed);           // the button wins if both happen at once
            return;
        }
        pros::delay(10);
    }
}

static void on_dbg_run(lv_event_t*) {
    int s = dbg_state;
    if (s == DBG_RUNNING || s == DBG_STOPPING || AutonIndex < 0) return;
    UI_Log("Debug run: %s", autons[AutonIndex].name);
    dbg_stop_req = false;
    dbg_start_ms = pros::millis();
    dbg_elapsed_ms = 0;
    dbg_state = DBG_RUNNING;
    autonDebugRunning = true;                        // opcontrol stops driving while this is true
    dbg_task = std::make_unique<pros::Task>(debug_task_fn, nullptr, "auton_debug");
    // the supervisor must outrank the auton task (see stop_auton_run); it ends itself when the run ends
    pros::Task supervisor(supervisor_fn, nullptr, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "auton_stop");
}

// Stop only raises a flag; the supervisor task does the actual work (it blocks for a few ms,
// which a touchscreen callback shouldn't).
static void on_dbg_stop(lv_event_t*) {
    if (dbg_state != DBG_RUNNING) return;
    dbg_stop_req = true;
}

// Timer limit: shows the value, greys the arrow that has hit its end stop.
static void update_dbg_limit() {
    uint32_t limit = dbg_limit_ms;
    char buf[16];
    std::snprintf(buf, sizeof buf, "%u s", (unsigned)(limit / 1000));
    set_text(dbg_limit_lbl, buf);
    set_enabled(dbg_limit_down, limit > AUTON_TIME_MIN_MS);
    set_enabled(dbg_limit_up,   limit < AUTON_TIME_MAX_MS);
}

static void on_dbg_limit_up(lv_event_t*) {
    uint32_t v = dbg_limit_ms;
    dbg_limit_ms = (v + AUTON_TIME_STEP_MS <= AUTON_TIME_MAX_MS) ? v + AUTON_TIME_STEP_MS : AUTON_TIME_MAX_MS;
    update_dbg_limit();
}

static void on_dbg_limit_down(lv_event_t*) {
    uint32_t v = dbg_limit_ms;
    dbg_limit_ms = (v >= AUTON_TIME_MIN_MS + AUTON_TIME_STEP_MS) ? v - AUTON_TIME_STEP_MS : AUTON_TIME_MIN_MS;
    update_dbg_limit();
}

// Auto-stop toggle (a checkable button: blue = ON)
static void on_dbg_auto(lv_event_t* e) {
    lv_obj_t* btn = (lv_obj_t*)lv_event_get_target(e);
    bool on = lv_obj_has_state(btn, LV_STATE_CHECKED);
    dbg_auto_stop = on;
    lv_label_set_text(dbg_auto_lbl, on ? "Auto-stop: ON" : "Auto-stop: OFF");
    UI_Log("Auto-stop at time limit: %s", on ? "ON" : "OFF");
}

static void on_dbg_back(lv_event_t*) {
    if (dbg_state == DBG_RUNNING) return;
    lv_screen_load(main_screen);
}

static void build_debug_screen() {
    debug_screen = lv_obj_create(nullptr);                       // nullptr parent = a whole new screen
    lv_obj_set_style_bg_color(debug_screen, C(COL_BG), 0);
    lv_obj_set_style_bg_opa(debug_screen, LV_OPA_COVER, 0);
    lv_obj_remove_flag(debug_screen, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* title = lv_label_create(debug_screen);
    lv_label_set_text(title, "AUTON DEBUG");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(title, C(COL_MUTED), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 12, 10);

    dbg_name = lv_label_create(debug_screen);
    lv_label_set_text(dbg_name, "-");
    lv_obj_set_style_text_font(dbg_name, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(dbg_name, C(COL_TEXT), 0);
    lv_obj_align(dbg_name, LV_ALIGN_TOP_RIGHT, -12, 10);

    dbg_timer = lv_label_create(debug_screen);
    lv_label_set_text(dbg_timer, "0.0 s");
    lv_obj_set_style_text_font(dbg_timer, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(dbg_timer, C(COL_TEXT), 0);
    lv_obj_align(dbg_timer, LV_ALIGN_TOP_MID, 0, 40);

    dbg_bar = lv_bar_create(debug_screen);
    lv_obj_set_size(dbg_bar, 456, 14);
    lv_obj_align(dbg_bar, LV_ALIGN_TOP_MID, 0, 80);
    lv_bar_set_range(dbg_bar, 0, 1000);
    lv_bar_set_value(dbg_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(dbg_bar, C(COL_CARD), LV_PART_MAIN);
    lv_obj_set_style_bg_color(dbg_bar, C(COL_ACCENT), LV_PART_INDICATOR);

    dbg_status = lv_label_create(debug_screen);
    lv_label_set_text(dbg_status, "Ready");
    lv_obj_set_style_text_color(dbg_status, C(COL_MUTED), 0);
    lv_obj_align(dbg_status, LV_ALIGN_TOP_LEFT, 12, 102);

    dbg_pose = lv_label_create(debug_screen);
    lv_label_set_text(dbg_pose, "X ---   Y ---   H ---");
    lv_obj_set_style_text_color(dbg_pose, C(COL_TEXT), 0);
    lv_obj_align(dbg_pose, LV_ALIGN_TOP_RIGHT, -12, 102);

    // time-limit row:  TIME LIMIT  [down] 15 s [up]            [Auto-stop: OFF]
    lv_obj_t* row = lv_obj_create(debug_screen);
    lv_obj_set_size(row, 456, 50);
    lv_obj_align(row, LV_ALIGN_TOP_MID, 0, 124);
    lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_style(row, &st_card, 0);
    lv_obj_set_style_pad_all(row, 4, 0);

    lv_obj_t* row_title = lv_label_create(row);
    lv_label_set_text(row_title, "TIME LIMIT");
    lv_obj_set_style_text_font(row_title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(row_title, C(COL_MUTED), 0);
    lv_obj_align(row_title, LV_ALIGN_LEFT_MID, 4, 0);

    dbg_limit_down = make_button(row, LV_SYMBOL_DOWN);
    lv_obj_set_size(dbg_limit_down, 46, 36);
    lv_obj_align(dbg_limit_down, LV_ALIGN_LEFT_MID, 80, 0);
    lv_obj_add_event_cb(dbg_limit_down, on_dbg_limit_down, LV_EVENT_CLICKED, nullptr);

    dbg_limit_lbl = lv_label_create(row);
    lv_label_set_text(dbg_limit_lbl, "-");
    lv_label_set_long_mode(dbg_limit_lbl, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(dbg_limit_lbl, 56);
    lv_obj_set_style_text_align(dbg_limit_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(dbg_limit_lbl, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(dbg_limit_lbl, C(COL_TEXT), 0);
    lv_obj_align(dbg_limit_lbl, LV_ALIGN_LEFT_MID, 128, 0);

    dbg_limit_up = make_button(row, LV_SYMBOL_UP);
    lv_obj_set_size(dbg_limit_up, 46, 36);
    lv_obj_align(dbg_limit_up, LV_ALIGN_LEFT_MID, 186, 0);
    lv_obj_add_event_cb(dbg_limit_up, on_dbg_limit_up, LV_EVENT_CLICKED, nullptr);

    dbg_auto_btn = make_button(row, dbg_auto_stop ? "Auto-stop: ON" : "Auto-stop: OFF");
    dbg_auto_lbl = lv_obj_get_child(dbg_auto_btn, 0);
    lv_obj_set_size(dbg_auto_btn, 150, 36);
    lv_obj_align(dbg_auto_btn, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_add_flag(dbg_auto_btn, LV_OBJ_FLAG_CHECKABLE);            // click toggles LV_STATE_CHECKED
    if (dbg_auto_stop) lv_obj_add_state(dbg_auto_btn, LV_STATE_CHECKED);
    lv_obj_add_event_cb(dbg_auto_btn, on_dbg_auto, LV_EVENT_VALUE_CHANGED, nullptr);
    update_dbg_limit();

    // bottom row: Run | Stop | Back
    dbg_run_btn = make_button(debug_screen, "Run");
    lv_obj_set_size(dbg_run_btn, 140, 50);
    lv_obj_align(dbg_run_btn, LV_ALIGN_BOTTOM_LEFT, 12, -10);
    lv_obj_set_style_bg_color(dbg_run_btn, C(0x238636), 0);
    lv_obj_add_event_cb(dbg_run_btn, on_dbg_run, LV_EVENT_CLICKED, nullptr);

    dbg_stop_btn = make_button(debug_screen, "Stop");
    lv_obj_set_size(dbg_stop_btn, 140, 50);
    lv_obj_align(dbg_stop_btn, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_set_style_bg_color(dbg_stop_btn, C(0xDA3633), 0);
    lv_obj_add_event_cb(dbg_stop_btn, on_dbg_stop, LV_EVENT_CLICKED, nullptr);

    dbg_back_btn = make_button(debug_screen, "Back");
    lv_obj_set_size(dbg_back_btn, 140, 50);
    lv_obj_align(dbg_back_btn, LV_ALIGN_BOTTOM_RIGHT, -12, -10);
    lv_obj_add_event_cb(dbg_back_btn, on_dbg_back, LV_EVENT_CLICKED, nullptr);
}

static void show_debug_screen() {
    lv_label_set_text(dbg_name, autons[AutonIndex].name);
    if (dbg_state != DBG_RUNNING && dbg_state != DBG_STOPPING) dbg_state = DBG_READY;
    lv_screen_load(debug_screen);
}

static void update_debug() {
    int state = dbg_state;
    uint32_t limit = dbg_limit_ms;
    uint32_t elapsed = (state == DBG_RUNNING) ? pros::millis() - dbg_start_ms : dbg_elapsed_ms.load();

    char buf[48];
    std::snprintf(buf, sizeof buf, "%.1f s / %.1f s", elapsed / 1000.0, limit / 1000.0);
    set_text(dbg_timer, buf);
    uint32_t pct = elapsed >= limit ? 1000 : elapsed * 1000 / limit;
    lv_bar_set_value(dbg_bar, pct, LV_ANIM_OFF);
    // bar turns red if the auton runs longer than the time limit
    lv_obj_set_style_bg_color(dbg_bar, C(elapsed > limit ? COL_BAD : COL_ACCENT), LV_PART_INDICATOR);

    switch (state) {
        case DBG_RUNNING:  set_card(dbg_status, "Running...",  COL_WARN);   break;
        case DBG_STOPPING: set_card(dbg_status, "Stopping...", COL_WARN);   break;
        case DBG_DONE:     set_card(dbg_status, "Done",        COL_GOOD);   break;
        case DBG_STOPPED:  set_card(dbg_status, "Stopped",     COL_BAD);    break;
        case DBG_TIMEUP:   set_card(dbg_status, "Time up - stopped", COL_WARN); break;
        default:           set_card(dbg_status, "Ready",       COL_MUTED);  break;
    }

    lemlib::Pose pose = chassis.getPose();
    char x[16], y[16], h[16];
    fmt_num(x, sizeof x, pose.x, 1);
    fmt_num(y, sizeof y, pose.y, 1);
    fmt_num(h, sizeof h, pose.theta, 1);
    std::snprintf(buf, sizeof buf, "X %s   Y %s   H %s", x, y, h);
    set_text(dbg_pose, buf);

    bool busy = (state == DBG_RUNNING || state == DBG_STOPPING);
    set_enabled(dbg_run_btn, !busy);
    set_enabled(dbg_stop_btn, state == DBG_RUNNING);
    set_enabled(dbg_back_btn, !busy);
}

// ============================================================================
// 5b. PID TUNING SCREEN  (kP / kD of the lateral + angular controllers)
// ============================================================================
// The arrows only change the numbers on screen (orange = not applied yet).
// "Reinitialize" pushes them into the chassis. These are RAM-only: after a
// power cycle the robot goes back to the values in globals.cpp, so copy the
// final numbers there once you are happy with them.

// "10", "2.5", "0.25" - trailing zeros trimmed
static void fmt_gain(char* out, size_t n, float v) {
    std::snprintf(out, n, "%.2f", v);
    char* end = out + std::strlen(out);
    while (end > out && end[-1] == '0') *--end = '\0';
    if (end > out && end[-1] == '.') *--end = '\0';
}

// Swapping the PIDs while a motion is using them would be a data race.
static bool tune_locked() {
    bool comp_auton = pros::competition::is_connected() && !pros::competition::is_disabled()
                      && pros::competition::is_autonomous();
    return autonDebugRunning || comp_auton || chassis.isInMotion();
}

static void update_tune() {
    char buf[16];
    bool dirty = false;
    for (int i = 0; i < TUNE_COUNT; i++) {
        bool changed = std::fabs(tune_val[i] - tune_applied[i]) > 0.0001f;
        dirty = dirty || changed;
        fmt_gain(buf, sizeof buf, tune_val[i]);
        set_card(tune_val_lbl[i], buf, changed ? COL_WARN : COL_TEXT);
    }
    bool locked = tune_locked();
    if (locked)     set_card(tune_status, "Robot moving - locked", COL_BAD);
    else if (dirty) set_card(tune_status, "Unapplied changes",     COL_WARN);
    else            set_card(tune_status, "Applied",               COL_GOOD);
    set_enabled(tune_reinit_btn, !locked);
}

static void on_tune_up(lv_event_t* e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    tune_val[i] += TUNE_STEP;
    update_tune();
}

static void on_tune_down(lv_event_t* e) {
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    tune_val[i] = std::max(0.0f, tune_val[i] - TUNE_STEP);   // a negative gain is never what you want
    update_tune();
}

static void on_tune_reinit(lv_event_t*) {
    if (tune_locked()) return;
    // lemlib::PID keeps its gains in const members, so they can't be assigned.
    // Rebuild both PIDs in place instead (this also clears their integral / last error).
    // kI and the anti-windup range are kept from globals.cpp.
    lemlib::PID& lat = chassis.lateralPID;
    lat.~PID();
    new (&lat) lemlib::PID(tune_val[LAT_KP], lateral_controller.kI, tune_val[LAT_KD], lateral_controller.windupRange, true);
    lemlib::PID& ang = chassis.angularPID;
    ang.~PID();
    new (&ang) lemlib::PID(tune_val[ANG_KP], angular_controller.kI, tune_val[ANG_KD], angular_controller.windupRange, true);

    for (int i = 0; i < TUNE_COUNT; i++) tune_applied[i] = tune_val[i];
    char a[4][16];
    for (int i = 0; i < TUNE_COUNT; i++) fmt_gain(a[i], sizeof a[i], tune_applied[i]);
    UI_Log("PID reinit  Lat kP %s kD %s | Ang kP %s kD %s", a[LAT_KP], a[LAT_KD], a[ANG_KP], a[ANG_KD]);
    update_tune();
}

static void on_tune_back(lv_event_t*) {
    lv_screen_load(main_screen);          // main screen is still on the Sensors tab
}

// One row inside a controller card:  kP  [down]  value  [up]
static void make_gain_row(lv_obj_t* card, const char* name, int32_t y, TuneGain id) {
    lv_obj_t* row = lv_obj_create(card);
    lv_obj_set_size(row, 208, 44);
    lv_obj_align(row, LV_ALIGN_TOP_LEFT, 0, y);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* nm = lv_label_create(row);
    lv_label_set_text(nm, name);
    lv_obj_set_style_text_color(nm, C(COL_MUTED), 0);
    lv_obj_align(nm, LV_ALIGN_LEFT_MID, 0, 0);

    lv_obj_t* down = make_button(row, LV_SYMBOL_DOWN);
    lv_obj_set_size(down, 52, 40);
    lv_obj_align(down, LV_ALIGN_LEFT_MID, 32, 0);
    lv_obj_add_event_cb(down, on_tune_down, LV_EVENT_CLICKED, (void*)(intptr_t)id);

    lv_obj_t* val = lv_label_create(row);
    lv_label_set_text(val, "---");
    lv_label_set_long_mode(val, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(val, 64);
    lv_obj_set_style_text_align(val, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(val, C(COL_TEXT), 0);
    lv_obj_align(val, LV_ALIGN_LEFT_MID, 86, 0);
    tune_val_lbl[id] = val;

    lv_obj_t* up = make_button(row, LV_SYMBOL_UP);
    lv_obj_set_size(up, 52, 40);
    lv_obj_align(up, LV_ALIGN_LEFT_MID, 152, 0);
    lv_obj_add_event_cb(up, on_tune_up, LV_EVENT_CLICKED, (void*)(intptr_t)id);
}

// A titled card holding the kP and kD rows of one controller
static void make_tune_card(const char* title, int32_t x, TuneGain kp, TuneGain kd) {
    lv_obj_t* card = lv_obj_create(tune_screen);
    lv_obj_set_size(card, 224, 138);
    lv_obj_align(card, LV_ALIGN_TOP_LEFT, x, 34);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_style(card, &st_card, 0);

    lv_obj_t* t = lv_label_create(card);
    lv_label_set_text(t, title);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t, C(COL_MUTED), 0);
    lv_obj_align(t, LV_ALIGN_TOP_LEFT, 0, 0);

    make_gain_row(card, "kP", 20, kp);
    make_gain_row(card, "kD", 72, kd);
}

static void build_tune_screen() {
    // start from whatever globals.cpp configured
    tune_applied[LAT_KP] = lateral_controller.kP;   tune_applied[LAT_KD] = lateral_controller.kD;
    tune_applied[ANG_KP] = angular_controller.kP;   tune_applied[ANG_KD] = angular_controller.kD;
    for (int i = 0; i < TUNE_COUNT; i++) tune_val[i] = tune_applied[i];

    tune_screen = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(tune_screen, C(COL_BG), 0);
    lv_obj_set_style_bg_opa(tune_screen, LV_OPA_COVER, 0);
    lv_obj_remove_flag(tune_screen, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* title = lv_label_create(tune_screen);
    lv_label_set_text(title, "PID TUNING");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(title, C(COL_MUTED), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 12, 10);

    tune_status = lv_label_create(tune_screen);
    lv_label_set_text(tune_status, "Applied");
    lv_obj_set_style_text_font(tune_status, &lv_font_montserrat_16, 0);
    lv_obj_align(tune_status, LV_ALIGN_TOP_RIGHT, -12, 10);

    make_tune_card("LATERAL (inches)",  12,  LAT_KP, LAT_KD);
    make_tune_card("ANGULAR (degrees)", 244, ANG_KP, ANG_KD);

    // bottom row: Reinitialize | Back
    tune_reinit_btn = make_button(tune_screen, "Reinitialize");
    lv_obj_set_size(tune_reinit_btn, 300, 50);
    lv_obj_align(tune_reinit_btn, LV_ALIGN_BOTTOM_LEFT, 12, -10);
    lv_obj_set_style_bg_color(tune_reinit_btn, C(0x238636), 0);
    lv_obj_add_event_cb(tune_reinit_btn, on_tune_reinit, LV_EVENT_CLICKED, nullptr);

    tune_back_btn = make_button(tune_screen, "Back");
    lv_obj_set_size(tune_back_btn, 140, 50);
    lv_obj_align(tune_back_btn, LV_ALIGN_BOTTOM_RIGHT, -12, -10);
    lv_obj_add_event_cb(tune_back_btn, on_tune_back, LV_EVENT_CLICKED, nullptr);

    update_tune();
}

static void show_tune_screen() {
    update_tune();
    lv_screen_load(tune_screen);
}

// ============================================================================
// 6. PERIODIC UPDATE + UI_Init()
// ============================================================================

// Runs every TICK_MS inside the LVGL task, so touching widgets here is safe.
static void ui_tick(lv_timer_t*) {
    static uint32_t tick = 0;
    tick++;

    poll_events(tick);
    drain_log();

    if (lv_screen_active() == debug_screen) { update_debug(); return; }
    if (lv_screen_active() == tune_screen)  { update_tune();  return; }

    // only refresh the tab that's actually on screen
    switch (lv_tabview_get_tab_active(tabview)) {
        case TAB_DRIVER:  update_driver();  break;
        case TAB_SENSORS: update_sensors(); break;
        case TAB_MOTORS:  update_motors();  break;
        default: break;
    }
}

void UI_Init() {
    init_styles();
    main_screen = lv_screen_active();

    // ---- tabview: tab bar on the left, 60px wide
    tabview = lv_tabview_create(main_screen);
    lv_tabview_set_tab_bar_position(tabview, LV_DIR_LEFT);
    lv_tabview_set_tab_bar_size(tabview, 60);
    lv_obj_set_style_bg_color(tabview, C(COL_BG), 0);

    tab_page[TAB_AUTON]   = lv_tabview_add_tab(tabview, "Auton");
    tab_page[TAB_DRIVER]  = lv_tabview_add_tab(tabview, "Driver");
    tab_page[TAB_SENSORS] = lv_tabview_add_tab(tabview, "Sensors");
    tab_page[TAB_MOTORS]  = lv_tabview_add_tab(tabview, "Motors");
    tab_page[TAB_EVENTS]  = lv_tabview_add_tab(tabview, "Events");

    // no swiping between tabs - it fights with taps, and with the console scrolling
    lv_obj_remove_flag(lv_tabview_get_content(tabview), LV_OBJ_FLAG_SCROLLABLE);

    // ---- tab bar styling
    lv_obj_t* bar = lv_tabview_get_tab_bar(tabview);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_set_style_pad_gap(bar, 0, 0);
    lv_obj_set_style_bg_color(bar, C(0x0B0F14), 0);
    lv_obj_set_style_text_font(bar, &lv_font_montserrat_12, LV_PART_ITEMS);
    lv_obj_set_style_text_color(bar, C(COL_MUTED), LV_PART_ITEMS);
    lv_obj_set_style_bg_color(bar, C(0x0B0F14), LV_PART_ITEMS);
    lv_obj_set_style_border_width(bar, 0, LV_PART_ITEMS);
    // selector = part + state; cast so the compiler doesn't complain about mixing two enums
    const lv_style_selector_t items_checked = (lv_style_selector_t)LV_PART_ITEMS | (lv_style_selector_t)LV_STATE_CHECKED;
    lv_obj_set_style_bg_color(bar, C(COL_ACCENT), items_checked);
    lv_obj_set_style_text_color(bar, C(COL_TEXT), items_checked);

    for (int i = 0; i < 5; i++) reset_tab_page(tab_page[i]);

    // ---- fill each tab
    build_auton_tab(tab_page[TAB_AUTON]);
    build_driver_tab(tab_page[TAB_DRIVER]);
    build_sensors_tab(tab_page[TAB_SENSORS]);
    build_motors_tab(tab_page[TAB_MOTORS]);
    build_events_tab(tab_page[TAB_EVENTS]);
    build_debug_screen();
    build_tune_screen();

    // ---- start refreshing
    lv_timer_create(ui_tick, TICK_MS, nullptr);
    UI_Log("UI ready");
}
