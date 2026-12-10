#pragma once

#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

// Robot pose. x/y in inches, theta in degrees (0 = facing +Y, clockwise positive).
// +X = to the robot's right at theta 0.
struct Pose {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    bool valid = false;
};

// Extended Kalman Filter for robot position.
//
// State: [x, y, theta]  with a 3x3 covariance P (how unsure we are).
//
// PREDICT (every 10 ms):
//   - forward/back distance  -> vertical tracking wheel (or drive encoders)
//   - sideways distance      -> horizontal tracking wheel (optional)
//   - change in heading      -> drive wheel difference (left - right) / track width
//   Uncertainty grows with distance travelled and with turning.
//
// UPDATE (correct the prediction with absolute measurements):
//   - IMU heading            -> every 10 ms (automatic)
//   - updatePosition()       -> call it with a GPS / distance-sensor fix (optional)
//
// Each measurement is weighted by how much we trust it (its variance) versus
// how unsure the prediction is, so a noisy sensor nudges the estimate and a
// precise one pulls it hard.
class EKF {
public:
    struct Config {
        pros::MotorGroup* left;
        pros::MotorGroup* right;
        pros::Imu* imu;                  // may be nullptr
        double driveWheelDiameterIn;     // drive wheel size, inches
        double driveGearRatio;           // wheel RPM / motor RPM (e.g. 450/600)
        double trackWidthIn;             // left-to-right drive wheel distance, inches

        pros::Rotation* vertical;        // may be nullptr
        double verticalWheelDiameterIn;
        double verticalOffsetIn;         // distance from turning center, + = right of center
        bool verticalReversed;

        pros::Rotation* horizontal;      // may be nullptr
        double horizontalWheelDiameterIn;
        double horizontalOffsetIn;       // distance from turning center, + = behind center
        bool horizontalReversed;

        // IMU scale: true degrees turned / degrees the IMU reports (1.0 = perfect).
        double imuScale = 1.0;
    };

    // Noise tuning. Bigger = trust that source less.
    struct Noise {
        // Process noise (prediction)
        double distVarPerIn = 0.0025;     // in^2 of position variance per inch travelled
        double turnVarPerRad = 0.05;      // rad^2 of heading variance per radian turned (drive-wheel heading slips a lot)
        double turnVarPerStep = 1e-6;     // rad^2 added every step even when still

        // Measurement noise
        double imuHeadingVar = 3e-5;      // rad^2 (~0.3 deg std dev)
    };

    // Calibrate the IMU (blocks ~2 s) and start the 10 ms update task.
    void start(const Config& cfg, const Noise& noise);
    void start(const Config& cfg);  // default noise

    // Thread-safe copy of the latest pose.
    Pose getPose();

    // Current uncertainty (1 std dev): position in inches, heading in degrees.
    void getUncertainty(double& posStdIn, double& thetaStdDeg);

    // Set the current pose (e.g. starting position for autonomous). Resets uncertainty.
    void setPose(double x, double y, double theta);

    // EKF measurement update with an absolute position fix, e.g. from a VEX GPS
    // sensor or distance sensors against the wall. stdDevIn = how accurate the
    // fix is (GPS is ~0.5-1 in when it sees the field strip well).
    void updatePosition(double x, double y, double stdDevIn);

    // Change the tracking wheel offsets at runtime.
    void setOffsets(double verticalOffsetIn, double horizontalOffsetIn);

    struct OffsetResult {
        double verticalOffsetIn;
        double horizontalOffsetIn;
        bool ok;
    };

    // Spin the robot in place (right, then left) and measure how far each
    // tracking wheel rolls per radian of turn -> its distance from the turning
    // center. Applies the result and returns it. Blocks for several seconds.
    OffsetResult measureOffsets();

private:
    void update();
    void predict(double dVertical, double dHorizontal, double dTheta, double dThetaGeom);
    void correctHeading(double measuredTheta, double var);
    double avgPositionDeg(pros::MotorGroup* mg);
    double rotationInches(pros::Rotation* sensor, double diameterIn, bool reversed, double& prevDeg);
    double imuHeadingRad(bool& ok);

    Config cfg{};
    Noise noise{};
    pros::Mutex mutex;
    pros::Task* task = nullptr;

    // EKF state (theta in radians internally) and covariance
    double x = 0.0, y = 0.0, theta = 0.0;
    double P[3][3] = {{0}};
    bool valid = false;

    double prevLeftDeg = 0.0;
    double prevRightDeg = 0.0;
    double prevVerticalDeg = 0.0;
    double prevHorizontalDeg = 0.0;
    double totalVerticalIn = 0.0;    // cumulative tracking wheel travel (for measureOffsets)
    double totalHorizontalIn = 0.0;
    double imuOffsetRad = 0.0;       // added to the IMU heading so setPose() can change theta
    double prevImuTheta = 0.0;
    bool havePrevImu = false;
    bool useImu = false;
    bool useVertical = false;
    bool useHorizontal = false;
};

extern EKF ekf;
