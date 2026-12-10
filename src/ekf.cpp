#include "ekf.hpp"
#include "api.h"  // PROS_ERR / PROS_ERR_F

#include <cmath>
#include <vector>

EKF ekf;

namespace {
constexpr double PI = 3.14159265358979323846;
double toRad(double deg) { return deg * PI / 180.0; }
double toDeg(double rad) { return rad * 180.0 / PI; }

// Wrap an angle difference to [-pi, pi] so 359 deg vs 1 deg counts as 2 deg apart.
double wrapPi(double a) {
    while (a > PI) a -= 2.0 * PI;
    while (a < -PI) a += 2.0 * PI;
    return a;
}
}  // namespace

// ------------------------------------------------------------------ sensors

double EKF::avgPositionDeg(pros::MotorGroup* mg) {
    std::vector<double> positions = mg->get_position_all();
    double sum = 0.0;
    int count = 0;
    for (double p : positions) {
        if (std::isfinite(p) && std::abs(p) < 1e7) {  // skip unplugged motors (PROS_ERR_F)
            sum += p;
            count++;
        }
    }
    return count > 0 ? sum / count : 0.0;
}

// Distance (inches) a tracking wheel rolled since the last call.
double EKF::rotationInches(pros::Rotation* sensor, double diameterIn, bool reversed, double& prevDeg) {
    const int32_t raw = sensor->get_position();  // centidegrees
    if (raw == PROS_ERR) return 0.0;
    const double deg = raw / 100.0 * (reversed ? -1.0 : 1.0);
    const double delta = deg - prevDeg;
    prevDeg = deg;
    return delta / 360.0 * PI * diameterIn;
}

// IMU heading in radians, clockwise positive, continuous (not wrapped).
double EKF::imuHeadingRad(bool& ok) {
    ok = false;
    if (!useImu) return 0.0;
    const double raw = cfg.imu->get_rotation();
    if (!std::isfinite(raw) || raw == PROS_ERR_F) return 0.0;
    ok = true;
    return toRad(raw * cfg.imuScale) + imuOffsetRad;
}

// ------------------------------------------------------------------ lifecycle

void EKF::start(const Config& config) { start(config, Noise{}); }

void EKF::start(const Config& config, const Noise& noiseCfg) {
    cfg = config;
    noise = noiseCfg;

    cfg.left->set_encoder_units_all(pros::v5::MotorEncoderUnits::degrees);
    cfg.right->set_encoder_units_all(pros::v5::MotorEncoderUnits::degrees);
    cfg.left->tare_position_all();
    cfg.right->tare_position_all();
    prevLeftDeg = 0.0;
    prevRightDeg = 0.0;

    useVertical = cfg.vertical != nullptr && cfg.vertical->reset_position() != PROS_ERR;
    useHorizontal = cfg.horizontal != nullptr && cfg.horizontal->reset_position() != PROS_ERR;
    prevVerticalDeg = 0.0;
    prevHorizontalDeg = 0.0;

    if (cfg.imu != nullptr) {
        // reset(true) blocks until calibration finishes (~2 s). Keep the robot still.
        useImu = cfg.imu->reset(true) != PROS_ERR && cfg.imu->is_installed();
    }

    setPose(0.0, 0.0, 0.0);

    if (task == nullptr) {
        task = new pros::Task([this]() {
            while (true) {
                update();
                pros::delay(10);
            }
        }, "ekf");
    }
}

// ------------------------------------------------------------------ EKF core

void EKF::update() {
    // Drive wheel travel -> heading change for the prediction
    const double leftDeg = avgPositionDeg(cfg.left);
    const double rightDeg = avgPositionDeg(cfg.right);
    const double driveScale = cfg.driveGearRatio * PI * cfg.driveWheelDiameterIn / 360.0;
    const double dLeft = (leftDeg - prevLeftDeg) * driveScale;
    const double dRight = (rightDeg - prevRightDeg) * driveScale;
    prevLeftDeg = leftDeg;
    prevRightDeg = rightDeg;

    // Tracking wheel travel -> distance for the prediction
    const double dVertical = useVertical
        ? rotationInches(cfg.vertical, cfg.verticalWheelDiameterIn, cfg.verticalReversed, prevVerticalDeg)
        : (dLeft + dRight) / 2.0;
    const double dHorizontal = useHorizontal
        ? rotationInches(cfg.horizontal, cfg.horizontalWheelDiameterIn, cfg.horizontalReversed, prevHorizontalDeg)
        : 0.0;

    // Heading change predicted from the drive wheels (clockwise positive)
    const double dThetaDrive = (dLeft - dRight) / cfg.trackWidthIn;

    bool imuOk = false;
    const double imuTheta = imuHeadingRad(imuOk);

    mutex.take();
    totalVerticalIn += dVertical;
    totalHorizontalIn += dHorizontal;

    // The tracking-wheel arc correction needs the real turn of this step; the
    // IMU's change is far more accurate than the drive wheels (which scrub), so
    // use it for the geometry when available.
    const double dThetaGeom = (imuOk && havePrevImu) ? wrapPi(imuTheta - prevImuTheta) : dThetaDrive;
    if (imuOk) { prevImuTheta = imuTheta; havePrevImu = true; }

    predict(dVertical, dHorizontal, dThetaDrive, dThetaGeom);
    if (imuOk) correctHeading(imuTheta, noise.imuHeadingVar);
    mutex.give();
}

// Prediction step. Must hold mutex.
//   dTheta     - predicted heading change (drive wheels) -> moves theta, grows P
//   dThetaGeom - best known turn this step -> used for the tracking-wheel arc math
void EKF::predict(double dV, double dH, double dTheta, double dThetaGeom) {
    // Robot-frame motion, arc-corrected for the tracking wheel offsets.
    double localY;  // forward
    double localX;  // right
    if (std::abs(dThetaGeom) < 1e-6) {
        localY = dV;
        localX = dH;
    } else {
        const double chord = 2.0 * std::sin(dThetaGeom / 2.0);
        localY = chord * (dV / dThetaGeom + cfg.verticalOffsetIn);
        localX = chord * (dH / dThetaGeom + cfg.horizontalOffsetIn);
    }

    const double m = theta + dThetaGeom / 2.0;  // mid-step heading
    const double s = std::sin(m), c = std::cos(m);

    // State transition f(state, input)
    x += localY * s + localX * c;
    y += localY * c - localX * s;
    theta += dTheta;

    // Jacobian F = df/dstate (only the theta column is non-trivial)
    const double F02 = localY * c - localX * s;   // dx/dtheta
    const double F12 = -localY * s - localX * c;  // dy/dtheta

    // P = F P F^T
    double FP[3][3];
    for (int j = 0; j < 3; j++) {
        FP[0][j] = P[0][j] + F02 * P[2][j];
        FP[1][j] = P[1][j] + F12 * P[2][j];
        FP[2][j] = P[2][j];
    }
    for (int i = 0; i < 3; i++) {
        P[i][0] = FP[i][0] + FP[i][2] * F02;
        P[i][1] = FP[i][1] + FP[i][2] * F12;
        P[i][2] = FP[i][2];
    }

    // + Q: uncertainty grows with distance travelled and with turning.
    const double dist = std::abs(dV) + std::abs(dH);
    P[0][0] += noise.distVarPerIn * dist;
    P[1][1] += noise.distVarPerIn * dist;
    P[2][2] += noise.turnVarPerRad * std::abs(dTheta) + noise.turnVarPerStep;
}

// Heading measurement update (H = [0 0 1]). Must hold mutex.
void EKF::correctHeading(double measuredTheta, double R) {
    const double innov = wrapPi(measuredTheta - theta);
    const double S = P[2][2] + R;
    const double K0 = P[0][2] / S;
    const double K1 = P[1][2] / S;
    const double K2 = P[2][2] / S;

    x += K0 * innov;
    y += K1 * innov;
    theta += K2 * innov;

    // P = (I - K H) P
    const double P2[3] = {P[2][0], P[2][1], P[2][2]};
    for (int j = 0; j < 3; j++) {
        P[0][j] -= K0 * P2[j];
        P[1][j] -= K1 * P2[j];
        P[2][j] -= K2 * P2[j];
    }
}

void EKF::updatePosition(double mx, double my, double stdDevIn) {
    const double R = stdDevIn * stdDevIn;
    mutex.take();
    // H = [[1 0 0], [0 1 0]]  ->  S = P[0:2][0:2] + R*I  (2x2)
    const double S00 = P[0][0] + R, S01 = P[0][1];
    const double S10 = P[1][0],     S11 = P[1][1] + R;
    const double det = S00 * S11 - S01 * S10;
    if (std::abs(det) < 1e-12) { mutex.give(); return; }
    const double i00 = S11 / det, i01 = -S01 / det;
    const double i10 = -S10 / det, i11 = S00 / det;

    // K = P H^T S^-1  (3x2)
    double K[3][2];
    for (int i = 0; i < 3; i++) {
        K[i][0] = P[i][0] * i00 + P[i][1] * i10;
        K[i][1] = P[i][0] * i01 + P[i][1] * i11;
    }

    const double ix = mx - x, iy = my - y;
    x += K[0][0] * ix + K[0][1] * iy;
    y += K[1][0] * ix + K[1][1] * iy;
    theta += K[2][0] * ix + K[2][1] * iy;

    // P = (I - K H) P
    const double r0[3] = {P[0][0], P[0][1], P[0][2]};
    const double r1[3] = {P[1][0], P[1][1], P[1][2]};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            P[i][j] -= K[i][0] * r0[j] + K[i][1] * r1[j];
    mutex.give();
}

// ------------------------------------------------------------------ public API

Pose EKF::getPose() {
    mutex.take();
    Pose p{x, y, toDeg(theta), valid};
    mutex.give();
    return p;
}

void EKF::getUncertainty(double& posStdIn, double& thetaStdDeg) {
    mutex.take();
    posStdIn = std::sqrt(std::max(0.0, (P[0][0] + P[1][1]) / 2.0));
    thetaStdDeg = toDeg(std::sqrt(std::max(0.0, P[2][2])));
    mutex.give();
}

void EKF::setPose(double nx, double ny, double thetaDeg) {
    // Read the IMU outside the lock, then align it so it reports thetaDeg now.
    double rawImu = 0.0;
    bool imuOk = false;
    if (useImu) {
        const double raw = cfg.imu->get_rotation();
        imuOk = std::isfinite(raw) && raw != PROS_ERR_F;
        rawImu = toRad(raw * cfg.imuScale);
    }

    mutex.take();
    x = nx;
    y = ny;
    theta = toRad(thetaDeg);
    if (imuOk) imuOffsetRad = theta - rawImu;
    havePrevImu = false;  // IMU offset changed; don't treat it as a turn
    for (auto& row : P) for (double& v : row) v = 0.0;
    P[0][0] = P[1][1] = 0.01;  // we know where we put it, to ~0.1 in
    P[2][2] = 1e-4;
    valid = true;
    mutex.give();
}

void EKF::setOffsets(double verticalOffsetIn, double horizontalOffsetIn) {
    mutex.take();
    cfg.verticalOffsetIn = verticalOffsetIn;
    cfg.horizontalOffsetIn = horizontalOffsetIn;
    mutex.give();
}

EKF::OffsetResult EKF::measureOffsets() {
    constexpr int TURN_POWER = 50;        // out of 127, slow enough not to slip
    constexpr double TURN_DEG = 720.0;    // two full turns per direction

    // Offset measured in each direction; averaging CW and CCW cancels out
    // wheel travel that isn't caused by turning (e.g. slight sliding).
    double sumVOffset = 0.0, sumHOffset = 0.0;
    int good = 0;

    for (int dir : {1, -1}) {  // 1 = clockwise, -1 = counter-clockwise
        mutex.take();
        const double v0 = totalVerticalIn;
        const double h0 = totalHorizontalIn;
        const double t0 = theta;
        mutex.give();

        const uint32_t startMs = pros::millis();
        while (true) {
            mutex.take();
            const double turned = toDeg(std::abs(theta - t0));
            mutex.give();
            if (turned >= TURN_DEG) break;
            if (pros::millis() - startMs > 15000) break;  // safety timeout
            cfg.left->move(TURN_POWER * dir);
            cfg.right->move(-TURN_POWER * dir);
            pros::delay(10);
        }
        cfg.left->brake();
        cfg.right->brake();
        pros::delay(500);  // let it settle so the last bit of travel is counted

        mutex.take();
        const double dV = totalVerticalIn - v0;
        const double dH = totalHorizontalIn - h0;
        const double dTheta = theta - t0;
        mutex.give();

        // Wheel right of center rolls backward on a clockwise turn: dV = -offset * dTheta.
        // Wheel behind center rolls left on a clockwise turn:       dH = -offset * dTheta.
        if (std::abs(dTheta) > 1.0) {
            sumVOffset += -dV / dTheta;
            sumHOffset += -dH / dTheta;
            good++;
        }
    }

    OffsetResult r{cfg.verticalOffsetIn, cfg.horizontalOffsetIn, false};
    if (good == 0) return r;  // robot didn't turn (IMU or motors not working)
    if (useVertical) r.verticalOffsetIn = sumVOffset / good;
    if (useHorizontal) r.horizontalOffsetIn = sumHOffset / good;
    r.ok = true;
    setOffsets(r.verticalOffsetIn, r.horizontalOffsetIn);
    return r;
}
