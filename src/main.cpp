// -------- Custom EKF odometry setup -------- //
#include "main.h"
#include "mvlib/api.hpp"
#include "mvlib/Optional/customOdom.hpp"
#include "ekf.hpp"
// `ekf` is defined in ekf.cpp (declared extern in ekf.hpp)

// ---------------- Robot configuration ----------------
// Negative port = reversed motor.
pros::Controller controller_1(pros::E_CONTROLLER_MASTER);

// Drive: 600 RPM blue. Each side = one 5.5W + two 11W motors.
pros::MotorGroup left_drive({-2, -3, -4}, pros::v5::MotorGears::blue); // 5.5W: 2 | 11W: 3, 4
pros::MotorGroup right_drive({1, 5, 6}, pros::v5::MotorGears::blue);    // 5.5W: 1 | 11W: 5, 6
pros::Motor toggle(7);                                                // TOGGLE, port 7 (hold RIGHT / Y)
pros::Motor gripper(8, pros::v5::MotorGears::green);                  // port 8
pros::MotorGroup DR4B({-9, 10}, pros::v5::MotorGears::red);           // port 9 reversed, port 10
pros::Imu imu(12);                                                    // inertial sensor, port 12
pros::Rotation vertical_tracker(11);                                  // tracking wheel, forward/back
pros::Rotation horizontal_tracker(13);                                // tracking wheel, sideways

// Odometry geometry (used for MotionView position)
constexpr double WHEEL_DIAMETER_IN = 2.75;       // drive wheel size, inches
constexpr double DRIVE_GEAR_RATIO = 450.0 / 600.0; // wheel RPM / motor RPM
constexpr double TRACK_WIDTH_IN = 11.5;          // left-to-right wheel distance, inches

// Tracking wheels. If a reading goes the wrong way, flip its *_REVERSED.
// Push forward  -> Y should go UP.   Wrong? flip VERTICAL_REVERSED.
// Push right    -> X should go UP.   Wrong? flip HORIZONTAL_REVERSED.
// Tuned: push 48 in, new diameter = old * 48 / reading
constexpr double VERTICAL_WHEEL_DIAMETER_IN = 1.993;   // 2.0 * 48 / 48.18 (2026-12-01)
constexpr double HORIZONTAL_WHEEL_DIAMETER_IN = 1.970; // 2.0 * 48 / 48.73 (2026-12-01)
constexpr double VERTICAL_OFFSET_IN = -0.01;     // + = right of turning center (measured 2026-12-01)
constexpr double HORIZONTAL_OFFSET_IN = 5.01;     // + = behind turning center  (measured 2026-12-01)
constexpr bool VERTICAL_REVERSED = false;
constexpr bool HORIZONTAL_REVERSED = true;  // pushing left read +X (2026-12-01)

// IMU scale = true degrees / IMU degrees. Tune with the Y + UP 10-turn test.
// 10-turn test: IMU read 3595.7, robot was ~45 deg past start -> 3645 / 3595.7 (2026-12-01)
constexpr double IMU_SCALE = 1.0137;

constexpr double DEADBAND = 5;          // percent
constexpr double MECHANISM_SPEED = 100; // percent
constexpr int GRIP_HOLD_VOLTAGE = 25;    // -127..127, small push to keep the gripper open
constexpr double NORMAL_DRIVE_SCALE = 0.60; // normal driving speed (60%)
constexpr double BOOST_DRIVE_SCALE = 1.00;  // hold R2: full power, for pushing opponents

// Smooth drive (slew rate), percent change allowed per 20 ms loop.
// Lower = smoother but slower to respond.
constexpr double ACCEL_STEP = 10.0;  // speeding up: 0 -> 60% in ~0.12 s
constexpr double BOOST_ACCEL_STEP = 20.0;  // holding R2: 0 -> 100% in ~0.1 s, for ramming

// Motor temperature warning (V5 motors cut power to 50% at 55 C, 0% at 70 C).
constexpr double HOT_TEMP_C = 55.0;
constexpr double DECEL_STEP = 10.0;  // slowing down / reversing: 60 -> 0% in ~0.12 s (was 3 = felt sticky)
constexpr double DRIVE_RPM = 600;       // blue 6:1
constexpr double GREEN_RPM = 200;       // green 18:1
constexpr double RED_RPM = 100;         // red 36:1

// VEX controller axes report -127..127; convert to -100..100 percent.
static double axis_percent(pros::controller_analog_e_t axis) {
  return controller_1.get_analog(axis) * 100.0 / 127.0;
}

// Move `current` toward `target` by at most ACCEL_STEP when speeding up,
// or DECEL_STEP when slowing down / reversing (reversing passes through 0).
static double slew_drive(double current, double target, double accel_step) {
    const bool speeding_up = (current >= 0 && target > current) || (current <= 0 && target < current);
    const double step = speeding_up ? accel_step : DECEL_STEP;
    if (target > current) return std::min(current + step, target);
    if (target < current) return std::max(current - step, target);
    return current;
}

// Hottest motor in a group, in C (ignores unplugged motors). 0 if none.
static double max_temp(pros::MotorGroup& mg) {
    double hottest = 0;
    for (double t : mg.get_temperature_all())
        if (std::isfinite(t) && t < 200) hottest = std::max(hottest, t);
    return hottest;
}

static double motor_temp(pros::Motor& m) {
    const double t = m.get_temperature();
    return (std::isfinite(t) && t < 200) ? t : 0;
}

// Shows motor temperatures on the controller screen and rumbles when any
// motor is hot. The controller only accepts one screen/rumble command every
// ~50 ms, so each call does just one thing, cycling through them.
static void update_controller_screen() {
    static int slot = 0;
    static uint32_t last_ms = 0;
    static uint32_t last_rumble_ms = 0;
    if (pros::millis() - last_ms < 60) return;
    last_ms = pros::millis();

    const double dl = max_temp(left_drive), dr = max_temp(right_drive);
    const double lift = max_temp(DR4B), grip = motor_temp(gripper), tgl = motor_temp(toggle);
    const bool hot = std::max({dl, dr, lift, grip, tgl}) >= HOT_TEMP_C;

    switch (slot) {
        case 0: controller_1.print(0, 0, "DRV L%2.0f R%2.0f   ", dl, dr); break;
        case 1: controller_1.print(1, 0, "LFT%2.0f GRP%2.0f   ", lift, grip); break;
        case 2: controller_1.print(2, 0, "TGL%2.0f %s     ", tgl, hot ? "HOT!" : "ok  "); break;
        case 3:
            if (hot && pros::millis() - last_rumble_ms > 3000) {
                controller_1.rumble("---");
                last_rumble_ms = pros::millis();
            }
            break;
    }
    slot = (slot + 1) % 4;
}

// Percent -> RPM for move_velocity.
static int pct_to_rpm(double pct, double max_rpm) {
  return static_cast<int>(pct * max_rpm / 100.0);
}

// TEMPORARY (IMU scale test): spin clockwise until the IMU reads exactly
// 10 turns (3600 deg), then stop. If the robot isn't facing its starting
// direction afterwards, that leftover angle is the IMU's error.
static void imu_ten_turn_test() {
    auto& logger = mvlib::Logger::getInstance();
    constexpr double TARGET_DEG = 3600.0;
    logger.info("IMU test: spinning 10 turns clockwise...");
    DR4B.brake();
    gripper.brake();

    const double start = imu.get_rotation();
    const uint32_t startMs = pros::millis();
    while (pros::millis() - startMs < 30000) {  // safety timeout
        const double remaining = TARGET_DEG - (imu.get_rotation() - start) * IMU_SCALE;
        if (remaining <= 0.3) break;
        // Fast for most of it, slowing down near the end to stop accurately
        // (min 28 so it doesn't stall before reaching the target).
        const int power = static_cast<int>(std::clamp(remaining * 0.6, 28.0, 70.0));
        left_drive.move(power);
        right_drive.move(-power);
        pros::delay(10);
    }
    left_drive.brake();
    right_drive.brake();
    pros::delay(700);  // let it settle

    const double turned = (imu.get_rotation() - start) * IMU_SCALE;
    logger.info("IMU test done: IMU says %.1f deg (target 3600). Check robot vs start direction.",
                turned);
    ekf.setPose(0, 0, 0);
}

// ---------------- Brain screen field map (mini MotionView) ----------------
// Field is 144 x 144 in. (0, 0) = field center.
// +X = right, +Y = up on screen, heading 0 = up, clockwise +.
// Pick team colour (RED / BLUE) and start wall (LEFT / RIGHT / TOP / BOT of the
// map) with the buttons; tapping the map still sets a custom start spot.
// LEFT arrow on the controller resets the robot back to this start pose.
//
// Preset start: back against the chosen wall, at the middle of that wall
// (the seam between tile 3 and 4 of the 6 tiles), facing into the field.
constexpr double ROBOT_HALF_LENGTH_IN = 9.0;  // half of robot length front-to-back
static double start_x = 0, start_y = 0, start_theta = 0;
static int start_alliance = 0;  // 0 = RED, 1 = BLUE
static int start_side = 0;      // 0 = LEFT, 1 = RIGHT, 2 = TOP, 3 = BOTTOM wall; -1 = custom tap

// Shared with MotionView watches
static const char* g_auto_status = "idle";  // autonomous progress
static double g_pid_error = 0;              // current PID error (in or deg), for tuning

static std::string start_label() {
    static const char* SIDE[4] = {"LEFT", "RIGHT", "TOP", "BOT"};
    char buf[48];
    snprintf(buf, sizeof(buf), "%s %s (%.0f,%.0f,%.0f)", start_alliance == 1 ? "BLUE" : "RED",
             start_side >= 0 ? SIDE[start_side] : "CUSTOM", start_x, start_y, start_theta);
    return buf;
}

static void apply_preset_start() {
    constexpr double WALL = 72.0 - ROBOT_HALF_LENGTH_IN;
    switch (start_side) {
        case 0: start_x = -WALL; start_y = 0;     start_theta = 90;  break;  // left wall, face right
        case 1: start_x = WALL;  start_y = 0;     start_theta = 270; break;  // right wall, face left
        case 2: start_x = 0;     start_y = WALL;  start_theta = 180; break;  // top wall, face down
        case 3: start_x = 0;     start_y = -WALL; start_theta = 0;   break;  // bottom wall, face up
        default: break;
    }
}

// Field picture, generated into src/field_image.c
extern "C" {
extern const int FIELD_IMG_SIZE;
extern uint32_t FIELD_IMG[];
}

static void brain_map_task() {
    constexpr int FIELD_PX = 230;            // field square size on screen
    constexpr int FX = 5, FY = 5;            // top-left corner of the field
    constexpr double SCALE = FIELD_PX / 144.0;
    constexpr int CX = FX + FIELD_PX / 2, CY = FY + FIELD_PX / 2;
    // Buttons on the right: row 1 = alliance (2 buttons), row 2 = start wall (4 buttons).
    constexpr int BTN_X0 = 245, BTN_W = 116, SIDE_W = 58;
    static const char* SIDE_LABEL[4] = {"LEFT", "RIGHT", "TOP", "BOT"};
    constexpr int ROW1_Y = 118, ROW2_Y = 178, BTN_H = 52;
    auto draw_button = [](int x, int y, int w, int h, const char* label, uint32_t color, bool sel) {
        const uint32_t bg = sel ? color : 0x00303030;
        pros::screen::set_eraser(bg);
        pros::screen::erase_rect(x + 2, y, x + w - 3, y + h);
        if (sel) {
            pros::screen::set_pen(0x00FFFFFF);
            pros::screen::draw_rect(x + 2, y, x + w - 3, y + h);
        }
        pros::screen::set_pen(sel ? 0x00FFFFFF : color);
        pros::screen::print(pros::E_TEXT_MEDIUM, x + (w > 80 ? 14 : 6), y + 18, "%s", label);
    };
    apply_preset_start();
    ekf.setPose(start_x, start_y, start_theta);
    int32_t last_press_count = pros::screen::touch_status().press_count;
    bool was_down = false;
    constexpr int TRAIL_N = 200;
    int trail_x[TRAIL_N], trail_y[TRAIL_N];
    int trail_len = 0, trail_head = 0;
    uint32_t last_trail_ms = 0;

    while (true) {
        ::Pose p = ekf.getPose();
        double pos_sd, th_sd;
        ekf.getUncertainty(pos_sd, th_sd);

        // Robot position in screen pixels (clamped to the field)
        int rx = std::clamp(static_cast<int>(CX + p.x * SCALE), FX, FX + FIELD_PX);
        int ry = std::clamp(static_cast<int>(CY - p.y * SCALE), FY, FY + FIELD_PX);

        // Path trail: store a point every 100 ms
        if (p.valid && pros::millis() - last_trail_ms > 100) {
            trail_x[trail_head] = rx;
            trail_y[trail_head] = ry;
            trail_head = (trail_head + 1) % TRAIL_N;
            if (trail_len < TRAIL_N) trail_len++;
            last_trail_ms = pros::millis();
        }

        // Field picture (2026-2027 Override, same image MotionView uses)
        pros::screen::copy_area(FX, FY, FX + FIELD_IMG_SIZE - 1, FY + FIELD_IMG_SIZE - 1,
                                FIELD_IMG, FIELD_IMG_SIZE);

        // Trail
        pros::screen::set_pen(0x0000A0FF);
        for (int i = 0; i < trail_len; i++) {
            int k = (trail_head - trail_len + i + TRAIL_N) % TRAIL_N;
            pros::screen::draw_pixel(trail_x[k], trail_y[k]);
        }

        // Robot: dot + heading line
        const double th = p.theta * M_PI / 180.0;
        const int hx = static_cast<int>(rx + std::sin(th) * 15);
        const int hy = static_cast<int>(ry - std::cos(th) * 15);
        pros::screen::set_pen(0x00FF4040);
        pros::screen::fill_circle(rx, ry, 6);
        pros::screen::set_pen(0x00FFFF00);
        pros::screen::draw_line(rx, ry, hx, hy);

        // Start-pose marker (green cross) — where LEFT arrow resets to
        const int sx = static_cast<int>(CX + start_x * SCALE);
        const int sy = static_cast<int>(CY - start_y * SCALE);
        pros::screen::set_pen(0x0000FF00);
        pros::screen::draw_line(sx - 5, sy, sx + 5, sy);
        pros::screen::draw_line(sx, sy - 5, sx, sy + 5);

        // Numbers on the right
        pros::screen::set_pen(0x00FFFFFF);
        pros::screen::set_eraser(0x00000000);
        pros::screen::print(pros::E_TEXT_MEDIUM, 245, 8, "X %6.1f  Y %6.1f   ", p.x, p.y);
        pros::screen::print(pros::E_TEXT_MEDIUM, 245, 30, "H %6.1f deg      ", p.theta);
        pros::screen::print(pros::E_TEXT_MEDIUM, 245, 52, "+/- %.1f in %.1f deg   ", pos_sd, th_sd);
        pros::screen::print(pros::E_TEXT_MEDIUM, 245, 74, "Batt %d%%  %s   ",
                            static_cast<int>(pros::battery::get_capacity()),
                            p.valid ? "EKF OK" : "EKF wait");
        // Alliance + side buttons (start_alliance/side = -1 when a custom map tap is used)
        draw_button(BTN_X0, ROW1_Y, BTN_W, BTN_H, "RED", 0x00C02020, start_alliance == 0);
        draw_button(BTN_X0 + BTN_W, ROW1_Y, BTN_W, BTN_H, "BLUE", 0x002060E0, start_alliance == 1);
        for (int i = 0; i < 4; i++)
            draw_button(BTN_X0 + i * SIDE_W, ROW2_Y, SIDE_W, BTN_H, SIDE_LABEL[i], 0x00008000,
                        start_side == i);

        // ---- Touch input ----
        const auto touch = pros::screen::touch_status();
        const bool down = touch.touch_status == pros::E_TOUCH_PRESSED ||
                          touch.touch_status == pros::E_TOUCH_HELD;
        // New tap = press counter went up, or finger went from up to down.
        const bool new_tap = touch.touch_status != pros::E_TOUCH_ERROR &&
                             (touch.press_count != last_press_count || (down && !was_down));
        was_down = down;
        pros::screen::set_pen(0x00A0A0A0);
        pros::screen::set_eraser(0x00000000);
        pros::screen::print(pros::E_TEXT_SMALL, 245, 96, "touch %d  x%3d y%3d  n%d    ",
                            static_cast<int>(touch.touch_status), touch.x, touch.y,
                            static_cast<int>(touch.press_count));
        if (new_tap) {
            last_press_count = touch.press_count;
            const int tx = touch.x, ty = touch.y;
            bool changed = false;
            if (tx >= FX && tx <= FX + FIELD_PX && ty >= FY && ty <= FY + FIELD_PX) {
                // Tap on the field: custom start spot (rounded to 1 in), keep facing
                start_x = std::round((tx - CX) / SCALE);
                start_y = std::round((CY - ty) / SCALE);
                start_side = -1;  // no preset side highlighted
                changed = true;
            } else if (tx >= BTN_X0 && tx < BTN_X0 + 2 * BTN_W) {
                if (ty >= ROW1_Y && ty <= ROW1_Y + BTN_H) {
                    // Team colour; also jumps to that team's own wall (red = left, blue = right)
                    start_alliance = (tx - BTN_X0) / BTN_W;
                    start_side = start_alliance == 0 ? 0 : 1;
                    apply_preset_start();
                    changed = true;
                } else if (ty >= ROW2_Y && ty <= ROW2_Y + BTN_H) {
                    start_side = (tx - BTN_X0) / SIDE_W;  // 0..3
                    apply_preset_start();
                    changed = true;
                }
            }
            if (changed) {
                ekf.setPose(start_x, start_y, start_theta);
                trail_len = 0;  // clear old path
                mvlib::Logger::getInstance().info("Start pose set: %.0f, %.0f, %.0f",
                                                  start_x, start_y, start_theta);
            }
        }

        pros::delay(100);
    }
}

void initialize() {
    auto& logger = mvlib::Logger::getInstance();

    logger.setBuildDate(__DATE__);

    // Start odometry (calibrates the IMU, ~2 s — keep the robot still).
    ekf.start({
        .left = &left_drive,
        .right = &right_drive,
        .imu = &imu,
        .driveWheelDiameterIn = WHEEL_DIAMETER_IN,
        .driveGearRatio = DRIVE_GEAR_RATIO,
        .trackWidthIn = TRACK_WIDTH_IN,
        .vertical = &vertical_tracker,
        .verticalWheelDiameterIn = VERTICAL_WHEEL_DIAMETER_IN,
        .verticalOffsetIn = VERTICAL_OFFSET_IN,
        .verticalReversed = VERTICAL_REVERSED,
        .horizontal = &horizontal_tracker,
        .horizontalWheelDiameterIn = HORIZONTAL_WHEEL_DIAMETER_IN,
        .horizontalOffsetIn = HORIZONTAL_OFFSET_IN,
        .horizontalReversed = HORIZONTAL_REVERSED,
        .imuScale = IMU_SCALE,
    });

    // IMU calibration finished -> short double buzz on the controller.
    controller_1.rumble("..");
    pros::delay(60);  // controller needs ~50 ms between commands

    // Mini field map on the brain screen.
    pros::screen::set_eraser(0x00000000);
    pros::screen::erase();
    // Low priority so drawing never slows down driving.
    pros::Task brain_map(brain_map_task, TASK_PRIORITY_DEFAULT - 2, TASK_STACK_DEPTH_DEFAULT,
                         "brain map");

    // Send the robot position to MotionView.
    mvlib::setOdom([]() -> std::optional<mvlib::Pose> {
        ::Pose pose = ekf.getPose();
        if (!pose.valid) return std::nullopt;
        return mvlib::Pose{pose.x, pose.y, pose.theta};
    });

    // Drivetrain speed + motor temperature / battery warnings in MotionView.
    logger.setRobot({.leftDrivetrain = &left_drive, .rightDrivetrain = &right_drive});
    logger.setDefaultWatches({});

    // EKF uncertainty (1 std dev) — grows while driving, shrinks on corrections.
    logger.watch("EKF pos +/- in", mvlib::LogLevel::INFO, mvlib::WatchMode::onInterval, 500,
                 []() { double p, t; ekf.getUncertainty(p, t); return p; });
    logger.watch("EKF theta +/- deg", mvlib::LogLevel::INFO, mvlib::WatchMode::onInterval, 500,
                 []() { double p, t; ekf.getUncertainty(p, t); return t; });

    // Same info as the brain screen
    logger.watch("Start", mvlib::LogLevel::INFO, mvlib::WatchMode::onChange, 200,
                 []() { return start_label(); });
    logger.watch("Auto", mvlib::LogLevel::INFO, mvlib::WatchMode::onChange, 100,
                 []() { return std::string(g_auto_status); });
    logger.watch("PID error", mvlib::LogLevel::INFO, mvlib::WatchMode::onInterval, 50,
                 []() { return g_pid_error; });

    logger.start();

    gripper.set_brake_mode(pros::v5::MotorBrake::coast);  // no holding power when released
    DR4B.set_brake_mode_all(pros::v5::MotorBrake::hold);
    left_drive.set_brake_mode_all(pros::v5::MotorBrake::brake);
    right_drive.set_brake_mode_all(pros::v5::MotorBrake::brake);
}

void disabled() {}

void competition_initialize() {}

// ---------------- Autonomous: drive to the pin hole on the robot's right ----------------
// Pin holes (blue octagon bases on the field picture) sit on tile corners.
// Red team's holes: (-48,-24) and (-24,-48). Blue team's holes: (48,24) and (24,48).
constexpr double HOLE_POS[2][2][2] = {
    {{-48, -24}, {-24, -48}},  // RED
    {{48, 24}, {24, 48}},      // BLUE
};
constexpr double GRIPPER_REACH_IN = 10.0;   // robot centre -> gripper, stop this far before the hole
constexpr double AUTO_MAX_DRIVE_PCT = 60;   // top speed while driving
constexpr double AUTO_MAX_TURN_PCT = 50;    // top speed while turning in place

// ---------------- PID ----------------
// output = kP*error + kI*sum(error) + kD*(error change per 10 ms loop)
//   kP: push harder the further away you are       (too big = wobble / overshoot)
//   kI: slowly add push if stuck just short          (too big = overshoot, swings)
//   kD: brake as you approach / damp the wobble       (too big = jittery, slow)
// The integral only builds up inside `i_zone` of the target and resets when
// the error crosses zero, so it cannot wind up during long moves.
struct PIDGains {
    double kP, kI, kD;
    double i_zone;    // only integrate when |error| < this
    double exit_err;  // "arrived" when |error| < this ...
    uint32_t settle_ms;  // ... for this long
};

// Tune these (output is motor percent, error is inches or degrees).
// Test 1 (2026-12-04): drive 0.48 in/1.5 s, turn 90 stuck 1.82 deg (timeout),
// drive back stuck 0.52 in (timeout) -> more kI to push through the last bit.
constexpr PIDGains DRIVE_PID = {18.0, 0.4, 80.0, 3.0, 0.5, 100};   // per inch
constexpr PIDGains HEADING_PID = {2.0, 0.0, 10.0, 0.0, 0.0, 0};    // keep straight while driving, per degree
constexpr PIDGains TURN_PID = {2.8, 0.15, 16.0, 15.0, 1.0, 100};   // per degree

class MotionPID {
public:
    explicit MotionPID(const PIDGains& g) : g(g) {}
    double update(double error) {
        if (first) { prev = error; first = false; }
        if (g.kI != 0 && std::abs(error) < g.i_zone) integral += error;
        else integral = 0;
        if ((error > 0) != (prev > 0)) integral = 0;  // crossed the target
        const double deriv = error - prev;
        prev = error;
        return g.kP * error + g.kI * integral + g.kD * deriv;
    }
    // True once the error has stayed inside exit_err for settle_ms.
    bool settled(double error) {
        if (std::abs(error) < g.exit_err) {
            if (in_since == 0) in_since = pros::millis();
            return pros::millis() - in_since >= g.settle_ms;
        }
        in_since = 0;
        return false;
    }
private:
    PIDGains g;
    double integral = 0, prev = 0;
    bool first = true;
    uint32_t in_since = 0;
};

static double wrap180(double deg) {
    while (deg > 180) deg -= 360;
    while (deg < -180) deg += 360;
    return deg;
}

static void drive_pct(double left, double right) {
    left_drive.move(static_cast<int>(std::clamp(left, -100.0, 100.0) * 1.27));
    right_drive.move(static_cast<int>(std::clamp(right, -100.0, 100.0) * 1.27));
}

// Driver pushed a joystick -> cancel the auto run.
static bool driver_override() {
    return std::abs(controller_1.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) > 60 ||
           std::abs(controller_1.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)) > 60;
}

static void stop_drive() {
    left_drive.brake();
    right_drive.brake();
}

// Turn in place to face a heading (deg, 0 = +Y, clockwise +). Returns false if cancelled.
static bool turn_to_heading(double target_deg, uint32_t timeout_ms = 2000) {
    MotionPID pid(TURN_PID);
    const uint32_t start = pros::millis();
    while (pros::millis() - start < timeout_ms) {
        if (driver_override()) { stop_drive(); return false; }
        const double err = wrap180(target_deg - ekf.getPose().theta);
        g_pid_error = err;
        if (pid.settled(err)) break;
        const double t = std::clamp(pid.update(err), -AUTO_MAX_TURN_PCT, AUTO_MAX_TURN_PCT);
        drive_pct(t, -t);
        pros::delay(10);
    }
    stop_drive();
    return true;
}

// Drive straight `inches` (negative = backwards), holding the current heading.
static bool drive_distance(double inches, uint32_t timeout_ms = 3000) {
    MotionPID dist_pid(DRIVE_PID), head_pid(HEADING_PID);
    const ::Pose p0 = ekf.getPose();
    const double th0 = p0.theta * M_PI / 180.0;
    double out = 0;
    const uint32_t start = pros::millis();
    while (pros::millis() - start < timeout_ms) {
        if (driver_override()) { stop_drive(); return false; }
        const ::Pose p = ekf.getPose();
        // distance travelled along the starting direction
        const double travelled = (p.x - p0.x) * std::sin(th0) + (p.y - p0.y) * std::cos(th0);
        const double err = inches - travelled;
        g_pid_error = err;
        if (dist_pid.settled(err)) break;
        double f = std::clamp(dist_pid.update(err), -AUTO_MAX_DRIVE_PCT, AUTO_MAX_DRIVE_PCT);
        out = (std::abs(f) > std::abs(out)) ? out + std::clamp(f - out, -5.0, 5.0) : f;  // smooth start
        const double turn = std::clamp(head_pid.update(wrap180(p0.theta - p.theta)), -20.0, 20.0);
        drive_pct(out + turn, out - turn);
        pros::delay(10);
    }
    stop_drive();
    return true;
}

// Face the point, then drive to it, stopping `stop_short` inches before it.
// reverse = drive there backwards (back of the robot faces the point).
// timeout_ms = 0 -> picked from the distance and speed.
static bool drive_to_point(double tx, double ty, double stop_short,
                           double max_pct = AUTO_MAX_DRIVE_PCT, bool reverse = false,
                           uint32_t timeout_ms = 0) {
    ::Pose p = ekf.getPose();
    const double flip = reverse ? 180.0 : 0.0;
    const double face = std::atan2(tx - p.x, ty - p.y) * 180.0 / M_PI + flip;
    if (!turn_to_heading(face)) return false;

    if (timeout_ms == 0) {
        const double dist = std::hypot(tx - p.x, ty - p.y);
        timeout_ms = static_cast<uint32_t>(1500 + dist * 80.0 * (60.0 / std::max(max_pct, 10.0)));
    }
    const double dir = reverse ? -1.0 : 1.0;
    MotionPID dist_pid(DRIVE_PID), head_pid(HEADING_PID);
    double out = 0;
    const uint32_t start = pros::millis();
    while (pros::millis() - start < timeout_ms) {
        if (driver_override()) { stop_drive(); return false; }
        p = ekf.getPose();
        const double dx = tx - p.x, dy = ty - p.y;
        const double head_err = wrap180(std::atan2(dx, dy) * 180.0 / M_PI + flip - p.theta);
        // distance left along the way we are facing (goes negative if we overshoot -> backs up)
        const double err = std::hypot(dx, dy) * std::cos(head_err * M_PI / 180.0) - stop_short;
        g_pid_error = err;
        if (dist_pid.settled(err)) break;
        double f = std::clamp(dist_pid.update(err), -max_pct, max_pct);
        out = (std::abs(f) > std::abs(out)) ? out + std::clamp(f - out, -5.0, 5.0) : f;  // smooth start
        // steer toward the point, but not when very close (direction jumps around)
        double turn = 0;
        if (std::hypot(dx, dy) > stop_short + 4 && std::abs(head_err) < 90)
            turn = std::clamp(head_pid.update(head_err), -20.0, 20.0);
        drive_pct(dir * out + turn, dir * out - turn);
        pros::delay(10);
    }
    stop_drive();
    return true;
}

// ---------------- Path auto (from MotionView Planning) ----------------
// Copied from MotionView's planned path. x, y in inches, theta = facing at
// that point, speed = 0-127 (MotionView scale). Point 0 is the start pose:
// put the robot there before running.
struct PathPoint { double x, y, theta, speed; };
constexpr PathPoint PLANNED_PATH[] = {
    {61, 4, 270, 127},   // start
    {21, 14, 0, 30},
    {24, 28, 40, 80},
    {44, 46, 90, 90},
    {66, 46, 90, 90},
    {24, 47, 90, 90},
    {56.5, 40.9, 170, 127},
    {62, -1, 180, 127},
};

static void auto_planned_path() {
    auto& logger = mvlib::Logger::getInstance();
    constexpr int N = sizeof(PLANNED_PATH) / sizeof(PLANNED_PATH[0]);
    const PathPoint& s = PLANNED_PATH[0];
    ekf.setPose(s.x, s.y, s.theta);
    g_auto_status = "path";
    logger.info("PATH: start at %.1f, %.1f, %.0f", s.x, s.y, s.theta);

    for (int i = 1; i < N; i++) {
        const PathPoint& w = PLANNED_PATH[i];
        const ::Pose p = ekf.getPose();
        // Point behind us -> back up instead of turning all the way around.
        const double to_point = std::atan2(w.x - p.x, w.y - p.y) * 180.0 / M_PI;
        const bool reverse = std::abs(wrap180(to_point - p.theta)) > 100;
        const double max_pct = std::clamp(w.speed / 127.0 * 100.0, 20.0, 100.0);
        logger.info("PATH %d: to %.1f, %.1f %s @%.0f%%", i, w.x, w.y, reverse ? "(reverse)" : "", max_pct);
        if (!drive_to_point(w.x, w.y, 0, max_pct, reverse)) {
            logger.warn("PATH: cancelled by driver at point %d", i);
            g_auto_status = "cancelled";
            return;
        }
    }
    // Finish facing the last point's heading.
    turn_to_heading(PLANNED_PATH[N - 1].theta);
    const ::Pose p = ekf.getPose();
    logger.info("PATH: done at %.1f, %.1f, %.1f", p.x, p.y, p.theta);
    g_auto_status = "path done";
}

// PID test for tuning: forward 24, turn right 90, turn back, back 24.
static void pid_test() {
    auto& logger = mvlib::Logger::getInstance();
    g_auto_status = "PID test";
    const double h0 = ekf.getPose().theta;
    bool ok = true;
    uint32_t t = pros::millis();
    ok = ok && drive_distance(24);
    logger.info("PID drive 24: err %.2f in, %lu ms", g_pid_error, pros::millis() - t);
    pros::delay(300);
    t = pros::millis();
    ok = ok && turn_to_heading(h0 + 90);
    logger.info("PID turn 90: err %.2f deg, %lu ms", g_pid_error, pros::millis() - t);
    pros::delay(300);
    t = pros::millis();
    ok = ok && turn_to_heading(h0);
    logger.info("PID turn back: err %.2f deg, %lu ms", g_pid_error, pros::millis() - t);
    pros::delay(300);
    t = pros::millis();
    ok = ok && drive_distance(-24);
    logger.info("PID drive -24: err %.2f in, %lu ms", g_pid_error, pros::millis() - t);
    g_auto_status = ok ? "PID test done" : "cancelled";
}

// Nearest hole of our team that is on the right-hand side of the start pose.
static void pick_right_hole(double& hx, double& hy) {
    const int team = start_alliance == 1 ? 1 : 0;
    const double th = start_theta * M_PI / 180.0;
    double best = 1e9;
    hx = HOLE_POS[team][0][0];
    hy = HOLE_POS[team][0][1];
    for (int i = 0; i < 2; i++) {
        const double dx = HOLE_POS[team][i][0] - start_x, dy = HOLE_POS[team][i][1] - start_y;
        const double right = dx * std::cos(th) - dy * std::sin(th);  // + = robot's right
        const double dist = std::hypot(dx, dy);
        if (right > 0 && dist < best) {
            best = dist;
            hx = HOLE_POS[team][i][0];
            hy = HOLE_POS[team][i][1];
        }
    }
}

static void auto_right_hole() {
    auto& logger = mvlib::Logger::getInstance();
    double hx, hy;
    pick_right_hole(hx, hy);
    logger.info("AUTO: drive to pin hole (%.0f, %.0f)", hx, hy);
    g_auto_status = "driving to hole";
    if (!drive_to_point(hx, hy, GRIPPER_REACH_IN)) {
        logger.warn("AUTO: cancelled by driver");
        g_auto_status = "cancelled";
    } else {
        ::Pose p = ekf.getPose();
        logger.info("AUTO: done at %.1f, %.1f, %.1f", p.x, p.y, p.theta);
        g_auto_status = "done";
    }
    left_drive.brake();
    right_drive.brake();
}

void autonomous() {
    auto_right_hole();
}

void opcontrol() {
    double left_out = 0;   // current (smoothed) drive output, percent
    double right_out = 0;
    bool grip_open_latched = false;   // R1 tapped -> gripper stays open
    bool grip_open_holding = false;   // fully open, now just holding
    uint32_t grip_open_start_ms = 0;
    controller_1.clear();
    pros::delay(60);
    while (true) {
        // Arcade drive: left stick Y = forward/back, right stick X = turn
        double forward_input = axis_percent(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        double turn_input    = axis_percent(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        if (std::abs(forward_input) < DEADBAND) forward_input = 0;
        if (std::abs(turn_input) < DEADBAND) turn_input = 0;

        // Hold R2 = boost (full power + fast acceleration for ramming / pushing),
        // otherwise normal speed with smooth acceleration.
        const bool boost = controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        double drive_scale = boost ? BOOST_DRIVE_SCALE : NORMAL_DRIVE_SCALE;
        const double accel_step = boost ? BOOST_ACCEL_STEP : ACCEL_STEP;
        double left_pct = (forward_input + turn_input) * drive_scale;
        double right_pct = (forward_input - turn_input) * drive_scale;
        // If one side would go over 100%, scale BOTH down so the turn ratio stays
        // the same (clipping only one side made turns while driving feel off).
        const double biggest = std::max(std::abs(left_pct), std::abs(right_pct));
        if (biggest > 100.0) {
            left_pct *= 100.0 / biggest;
            right_pct *= 100.0 / biggest;
        }

        // Smooth speed up / slow down so the robot doesn't tip or lift its
        // wheels (and the tracking wheels stay on the ground).
        left_out = slew_drive(left_out, left_pct, accel_step);
        right_out = slew_drive(right_out, right_pct, accel_step);

        // Joysticks released -> stop immediately (brake), no slow-down ramp.
        if (forward_input == 0 && turn_input == 0) {
            left_out = 0;
            right_out = 0;
        }

        // Voltage control (move), so the 5.5W and 11W motors share the load
        // instead of fighting each other's speed controllers.
        if (left_out != 0) left_drive.move(static_cast<int>(left_out * 127.0 / 100.0));
        else left_drive.brake();
        if (right_out != 0) right_drive.move(static_cast<int>(right_out * 127.0 / 100.0));
        else right_drive.brake();

        // TOGGLE (port 7): hold RIGHT = spin one way, hold Y = spin the other way,
        // release = stop.
        if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) toggle.move(127);
        else if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) toggle.move(-127);
        else toggle.brake();

        // Gripper: tap R1 = open and stay open (latched), hold L1 = close.
        // While latched it opens at full speed until it stops moving (fully
        // open), then keeps a small voltage so it stays open without overheating.
        if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            grip_open_latched = true;
            grip_open_start_ms = pros::millis();
            grip_open_holding = false;
        }
        if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            grip_open_latched = false;
            gripper.move(127);  // full voltage = full squeezing force
        } else if (grip_open_latched) {
            const uint32_t elapsed = pros::millis() - grip_open_start_ms;
            if (!grip_open_holding &&
                ((elapsed > 300 && std::abs(gripper.get_actual_velocity()) < 5) || elapsed > 1500)) {
                grip_open_holding = true;  // reached fully open
            }
            if (grip_open_holding) gripper.move(-GRIP_HOLD_VOLTAGE);
            else gripper.move(-127);  // full voltage while opening
        } else {
            gripper.move(0);  // 0 volts = motor off (brake() actively holds speed 0)
        }

        // DR4B lift: Down arrow = lift up, B = lower
        if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            DR4B.move_velocity(pct_to_rpm(MECHANISM_SPEED, RED_RPM));
        } else if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
            DR4B.move_velocity(pct_to_rpm(-MECHANISM_SPEED, RED_RPM));
        } else {
            DR4B.brake();  // hold
        }

        // ---------- Odometry tools (for MotionView) ----------
        // LEFT arrow: reset position to (0, 0, 0)
        if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            ekf.setPose(start_x, start_y, start_theta);
            mvlib::Logger::getInstance().info("Pose reset to start: %.0f, %.0f, %.0f",
                                              start_x, start_y, start_theta);
        }

        // A: run the auto (drive to the pin hole on the right). Push a joystick to cancel.
        // Hold L2 + press A: PID test (forward 24, turn 90, turn back, back 24).
        // Hold X  + press A: follow the path planned in MotionView.
        if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            controller_1.rumble(".");
            if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) pid_test();
            else if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_X)) auto_planned_path();
            else auto_right_hole();
            left_out = right_out = 0;
        }

        // TEMPORARY - Hold L2 + press UP: IMU 10-turn test (robot spins by itself).
        if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_L2) &&
            controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            imu_ten_turn_test();
        }

        // Hold X + press UP: measure tracking wheel offsets.
        // The robot SPINS IN PLACE 2 turns right then 2 turns left — give it space.
        if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_X) &&
            controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            auto& logger = mvlib::Logger::getInstance();
            logger.info("Measuring tracking wheel offsets... robot will spin");
            DR4B.brake();
            gripper.move(0);
            EKF::OffsetResult r = ekf.measureOffsets();
            if (r.ok) {
                logger.info("OFFSETS: VERTICAL_OFFSET_IN = %.2f, HORIZONTAL_OFFSET_IN = %.2f",
                            r.verticalOffsetIn, r.horizontalOffsetIn);
            } else {
                logger.warn("Offset measurement failed: robot did not turn (check IMU / drive)");
            }
            ekf.setPose(0, 0, 0);
        }

        update_controller_screen();
        pros::delay(20);
    }
}