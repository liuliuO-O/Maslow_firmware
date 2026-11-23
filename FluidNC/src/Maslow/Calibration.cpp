#include "Calibration.h"
#include "CalibrationSampleWindow.h"
#include "SavedAnchorRecovery.h"
#include "Maslow.h"
#include "../Kinematics/MaslowKinematics.h"
#include "../Serial.h"
#include "../Settings.h"
#include "../System.h"
#include "SquareCalculation.h"
#include <esp_task_wdt.h>
#include <algorithm>

// Bootstrap17 (first-anchor) profile tolerance.  The sled creeps a few mm during
// each tighten/measure cycle on the real frame, so the precision limit cannot be
// met until the anchors exist.  Keep the value in one place so the startup log
// and the measurement check cannot drift apart.
static constexpr float BOOTSTRAP17_REPEATABILITY_MM  = 15.0f;
static constexpr float BOOTSTRAP17_RMS_LIMIT_MM      = 10.0f;
static constexpr float BOOTSTRAP17_MAX_RESIDUAL_MM   = 30.0f;
#include <cmath>
#include <new>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
    constexpr double calibrationMovePauseTrackingErrorMm = 4.0;

    inline void serviceCalibrationWatchdogs(bool yieldToScheduler = false) {
        // Keep both Maslow's update-loop watchdog and ESP task watchdog fed.
        Maslow.resetUpdateWatchdog();
        esp_task_wdt_reset();
        if (yieldToScheduler) {
            // During long compute loops, cooperatively yield so the scheduler can
            // run idle tasks on this core and avoid task-starvation resets.
            delay(0);
        }
    }

    struct CalibrationMeasurement {
        double tl;
        double tr;
        double bl;
        double br;
    };

    constexpr double LM_INITIAL_LAMBDA        = 0.001;
    constexpr double LM_LAMBDA_INCREASE       = 10.0;
    constexpr double LM_LAMBDA_DECREASE       = 0.1;
    constexpr int    LM_MAX_ITERATIONS        = 100;
    constexpr int    LM_MAX_REJECTIONS        = 20;
    constexpr double LM_CONVERGENCE_THRESHOLD = 1e-4;

    // Fitness gate thresholds — tune against real-machine logs before tightening
    constexpr double FITNESS_RMS_FAIL_MM              = 5.0;   // average belt error too large
    constexpr double FITNESS_MAX_RES_FAIL_MM          = 15.0;  // single-waypoint outlier

    struct CalibrationFitness {
        double rms;             // sqrt(SSR / 4N) — overall fitness analog, units: mm
        double maxResidual;     // max|r_i| — single worst belt-length error, mm
        double rmsPerAnchor[4]; // {tl, tr, bl, br} per-anchor RMS, mm
        bool   converged;       // true if step-norm < threshold within iteration cap
    };

    void bundleResiduals(const std::vector<CalibrationMeasurement>& measurements, const std::vector<double>& params, std::vector<double>& residuals) {
        const double tlX = params[0], tlY = params[1];
        const double trX = params[2], trY = params[3];
        const double brX = params[4];

        residuals.assign(measurements.size() * 4, 0.0);
        for (size_t i = 0; i < measurements.size(); i++) {
            const double sx = params[5 + 2 * i];
            const double sy = params[5 + 2 * i + 1];
            const auto&  m  = measurements[i];

            const double dTl = std::sqrt((sx - tlX) * (sx - tlX) + (sy - tlY) * (sy - tlY));
            const double dTr = std::sqrt((sx - trX) * (sx - trX) + (sy - trY) * (sy - trY));
            const double dBl = std::sqrt((sx) * (sx) + (sy) * (sy));
            const double dBr = std::sqrt((sx - brX) * (sx - brX) + (sy) * (sy));

            residuals[4 * i + 0] = dTl - m.tl;
            residuals[4 * i + 1] = dTr - m.tr;
            residuals[4 * i + 2] = dBl - m.bl;
            residuals[4 * i + 3] = dBr - m.br;
        }
    }

    double sumSquaredResiduals(const std::vector<double>& residuals) {
        double sum = 0.0;
        for (const double r : residuals) {
            sum += r * r;
        }
        return sum;
    }

    void estimateSledPosition(const CalibrationMeasurement& measurement, double tlX, double tlY, double trX, double trY, double brX, double& sx, double& sy) {
        sx = (tlX + trX) / 2.0;
        sy = (tlY + trY) / 4.0;

        const double anchorX[4] = { tlX, trX, 0.0, brX };
        const double anchorY[4] = { tlY, trY, 0.0, 0.0 };
        const double belt[4]    = { measurement.tl, measurement.tr, measurement.bl, measurement.br };

        for (int iter = 0; iter < 20; iter++) {
            double hxx = 0.0, hyy = 0.0, hxy = 0.0, gx = 0.0, gy = 0.0;
            for (int j = 0; j < 4; j++) {
                const double dx = sx - anchorX[j];
                const double dy = sy - anchorY[j];
                const double d  = std::sqrt(dx * dx + dy * dy) + 1e-10;
                const double r  = d - belt[j];
                const double jx = dx / d;
                const double jy = dy / d;
                hxx += jx * jx;
                hyy += jy * jy;
                hxy += jx * jy;
                gx += r * jx;
                gy += r * jy;
            }

            const double det = hxx * hyy - hxy * hxy + 1e-12;
            sx -= (hyy * gx - hxy * gy) / det;
            sy -= (hxx * gy - hxy * gx) / det;

            if (std::abs(gx) + std::abs(gy) < 1e-8) {
                break;
            }
        }
    }

    void measurementJacobiansAndResiduals(const CalibrationMeasurement& measurement,
                                          double                        tlX,
                                          double                        tlY,
                                          double                        trX,
                                          double                        trY,
                                          double                        brX,
                                          double                        sx,
                                          double                        sy,
                                          double (&jia)[4][5],
                                          double (&jis)[4][2],
                                          double (&ri)[4]) {
        for (size_t row = 0; row < 4; row++) {
            for (size_t col = 0; col < 5; col++) {
                jia[row][col] = 0.0;
            }
            jis[row][0] = 0.0;
            jis[row][1] = 0.0;
        }

        const double dxTl = sx - tlX;
        const double dyTl = sy - tlY;
        const double dTl  = std::sqrt(dxTl * dxTl + dyTl * dyTl) + 1e-12;

        const double dxTr = sx - trX;
        const double dyTr = sy - trY;
        const double dTr  = std::sqrt(dxTr * dxTr + dyTr * dyTr) + 1e-12;

        const double dBl = std::sqrt(sx * sx + sy * sy) + 1e-12;

        const double dxBr = sx - brX;
        const double dBr  = std::sqrt(dxBr * dxBr + sy * sy) + 1e-12;

        ri[0] = dTl - measurement.tl;
        ri[1] = dTr - measurement.tr;
        ri[2] = dBl - measurement.bl;
        ri[3] = dBr - measurement.br;

        jia[0][0] = -dxTl / dTl;
        jia[0][1] = -dyTl / dTl;
        jis[0][0] = dxTl / dTl;
        jis[0][1] = dyTl / dTl;

        jia[1][2] = -dxTr / dTr;
        jia[1][3] = -dyTr / dTr;
        jis[1][0] = dxTr / dTr;
        jis[1][1] = dyTr / dTr;

        jis[2][0] = sx / dBl;
        jis[2][1] = sy / dBl;

        jia[3][4] = -dxBr / dBr;
        jis[3][0] = dxBr / dBr;
        jis[3][1] = sy / dBr;
    }

    bool invertDamped2x2(double v00, double v01, double v11, double lambda, double (&inverse)[2][2]) {
        const double d00 = v00 + lambda * std::max(v00, 1e-10);
        const double d11 = v11 + lambda * std::max(v11, 1e-10);
        const double det = d00 * d11 - v01 * v01;
        if (std::abs(det) < 1e-12) {
            return false;
        }

        const double invDet = 1.0 / det;
        inverse[0][0]       = d11 * invDet;
        inverse[0][1]       = -v01 * invDet;
        inverse[1][0]       = -v01 * invDet;
        inverse[1][1]       = d00 * invDet;
        return true;
    }

    bool solve5x5(double matrix[5][5], const double rhs[5], double solution[5]) {
        double b[5];
        for (size_t i = 0; i < 5; i++) {
            b[i]        = rhs[i];
            solution[i] = 0.0;
        }

        for (size_t col = 0; col < 5; col++) {
            size_t pivot = col;
            for (size_t row = col + 1; row < 5; row++) {
                if (std::abs(matrix[row][col]) > std::abs(matrix[pivot][col])) {
                    pivot = row;
                }
            }
            if (std::abs(matrix[pivot][col]) < 1e-12) {
                return false;
            }
            if (pivot != col) {
                for (size_t k = col; k < 5; k++) {
                    std::swap(matrix[col][k], matrix[pivot][k]);
                }
                std::swap(b[col], b[pivot]);
            }

            const double pivotValue = matrix[col][col];
            for (size_t row = col + 1; row < 5; row++) {
                const double factor = matrix[row][col] / pivotValue;
                matrix[row][col]    = 0.0;
                for (size_t k = col + 1; k < 5; k++) {
                    matrix[row][k] -= factor * matrix[col][k];
                }
                b[row] -= factor * b[col];
            }
        }

        for (int row = 4; row >= 0; row--) {
            double sum = b[row];
            for (size_t col = row + 1; col < 5; col++) {
                sum -= matrix[row][col] * solution[col];
            }
            solution[row] = sum / matrix[row][row];
        }
        return true;
    }

    void accumulatePointBlocks(const CalibrationMeasurement& measurement,
                               double                        tlX,
                               double                        tlY,
                               double                        trX,
                               double                        trY,
                               double                        brX,
                               double                        sx,
                               double                        sy,
                               double (&u)[5][5],
                               double (&ga)[5],
                               double (&w)[5][2],
                               double (&gi)[2],
                               double& v00,
                               double& v01,
                               double& v11) {
        double jia[4][5];
        double jis[4][2];
        double ri[4];
        measurementJacobiansAndResiduals(measurement, tlX, tlY, trX, trY, brX, sx, sy, jia, jis, ri);

        v00 = 0.0;
        v01 = 0.0;
        v11 = 0.0;
        gi[0] = 0.0;
        gi[1] = 0.0;
        for (size_t a = 0; a < 5; a++) {
            w[a][0] = 0.0;
            w[a][1] = 0.0;
        }

        for (size_t row = 0; row < 4; row++) {
            const double js0 = jis[row][0];
            const double js1 = jis[row][1];
            v00 += js0 * js0;
            v01 += js0 * js1;
            v11 += js1 * js1;
            gi[0] += js0 * ri[row];
            gi[1] += js1 * ri[row];

            for (size_t a = 0; a < 5; a++) {
                const double ja = jia[row][a];
                ga[a] += ja * ri[row];
                w[a][0] += ja * js0;
                w[a][1] += ja * js1;
                for (size_t b = a; b < 5; b++) {
                    u[a][b] += ja * jia[row][b];
                }
            }
        }
    }
}  // namespace

// Helper function to get MaslowKinematics instance
static Kinematics::MaslowKinematics* getKinematics() {
    using namespace Kinematics;
    MaslowKinematics* kinematics = getMaslowKinematics();
    if (!kinematics) {
        log_error("MaslowKinematics not available");
    }
    return kinematics;
}

// #define UNKNOWN 0
// #define RETRACTING 1
// #define RETRACTED 2
// #define EXTENDING 3
// #define EXTENDEDOUT 4 //Extended is a reserved word
// #define TAKING_SLACK 5
// #define CALIBRATION_IN_PROGRESS 6
// #define READY_TO_CUT 7
// #define RELEASE_TENSION 8
// #define CALIBRATION_COMPUTING 9

// Constructor
Calibration::Calibration() {
    currentState = UNKNOWN;
    // Initialize calibration loop state variables
    calibrationDirection  = UP;
    measurementInProgress = true;
}

//------------------------------------------------------
//------------------------------------------------------ State Machine Functions
//------------------------------------------------------
int Calibration::getCurrentState() {
    return currentState;
}

//Prints the machine's current state
void Calibration::printCurrentState() {
    log_info("Current state: " << currentState);
}

// Set extended state variables (used when restoring from NVS)
void Calibration::setExtendedState(bool tl, bool tr, bool bl, bool br) {
    extended[_TL] = tl;
    extended[_TR] = tr;
    extended[_BL] = bl;
    extended[_BR] = br;
}

//Request a state change to a new state. Returns true on success and false on failure (although return value is never used atm)
bool Calibration::requestStateChange(int newState) {
    log_debug("Requesting state change from " << stateNames[currentState].name << " to " << stateNames[newState].name);

    bool success = false;

    switch (newState) {
        case UNKNOWN:  //We can enter unknown from any stable state (the machine is not currently performing an action)
            currentState = UNKNOWN;
            success      = true;
            break;
        case RETRACTING:  //We can enter retracting from any state
            currentState = RETRACTING;
            beltOperationLogTime = millis();
            log_info("收带 | 开始");

            retracting[_TL] = true;
            retracting[_TR] = true;
            retracting[_BL] = true;
            retracting[_BR] = true;
            for (int arm = _TL; arm < ARM_COUNT; arm++) {
                Maslow.axis[arm].reset();
            }

            success = true;
            break;
        case RETRACTED:  //We can enter retracted from retracting only
            if (currentState == RETRACTING) {
                currentState = RETRACTED;
                sys.set_state(State::Idle);
                // Explicitly save belt positions now that belts are retracted and tight
                Maslow.saveBeltPositions();
                log_info("收带 | 四条皮带已归零");
                success = true;
                break;
            } else {
                break;
            }
        case EXTENDING:  //We can enter extending from retracted or extended out
            if (currentState == RETRACTED || currentState == EXTENDEDOUT) {
                currentState = EXTENDING;
                Maslow.stop();
                sys.set_state(State::Homing);

                extended[_TL] = false;
                extended[_TR] = false;
                extended[_BL] = false;
                extended[_BR] = false;

                updateCenterXY();  //Why is this needed here?
                beltOperationLogTime = millis();
                log_info("放带 | 开始，目标 " << extendDist << " mm");
                success = true;
                break;
            } else {
                log_warn("放带未开始 | 请先收带归零");
                break;
            }
        case EXTENDEDOUT:  //We can enter extended from extending or in the event of a failure from taking slack, release tension, or calibration computing
            if (currentState == EXTENDING || currentState == TAKING_SLACK || currentState == RELEASE_TENSION ||
                currentState == CALIBRATION_COMPUTING || currentState == CALIBRATION_IN_PROGRESS) {
                currentState = EXTENDEDOUT;
                sys.set_state(State::Idle);
                // Save belt positions now that belts are extended and at a known position
                Maslow.saveBeltPositions();
                success = true;
                break;
            } else {
                break;
            }
        case TAKING_SLACK:
            if (keepSettledSavedAnchorHold()) {
                success = true;
                break;
            }
            if (currentState == READY_TO_CUT && savedAnchorHoldActive && applyTensionRecovery.motionSettling) {
                log_info("Apply Tension requires the current motion to settle");
                break;
            }
            // Idle is also required when retrying a previously aborted restore.
            if (sys.state() == State::Idle &&
                (currentState == EXTENDEDOUT || currentState == READY_TO_CUT || currentState == TAKING_SLACK) &&
                beginApplyTension()) {
                currentState = TAKING_SLACK;
                sys.set_state(State::Homing);
                takeSlack = true;
                success = true;
            } else {
                log_info("Apply Tension requires Idle, extended belts and a valid belt reference");
            }
            break;
        case CALIBRATION_IN_PROGRESS:  //We can enter calibration in progress from EXTENDEDOUT, READY_TO_CUT, or CALIBRATION_COMPUTING
            if (currentState == EXTENDEDOUT || currentState == READY_TO_CUT || currentState == CALIBRATION_COMPUTING) {
                // If we're coming from CALIBRATION_COMPUTING and calibration is already complete,
                // go directly to READY_TO_CUT instead of cycling through CALIBRATION_IN_PROGRESS
                if (currentState == CALIBRATION_COMPUTING && waypoint > pointCount && pointCount > 0) {
                    log_info("Find Anchors already complete (waypoint " << waypoint << " > pointCount " << pointCount
                             << "), transitioning directly to READY_TO_CUT");
                    resetCalibrationState();
                    return requestStateChange(READY_TO_CUT);
                }

                // When entering from EXTENDEDOUT this is always a fresh calibration start (either
                // the first run or a re-run after a failure).  Reset waypoint counters and fitness
                // tracking so stale data from any previous run cannot affect this run.
                if (currentState == EXTENDEDOUT) {
                    diagnosticPhase = nullptr;
                    diagnosticWaypoint = -1;
                    diagnosticRun = -1;
                    diagnosticTightMask = 0;
                    diagnosticCurrentThreshold = 0;
                    diagnosticPhaseStart = diagnosticLastLog = millis();
                    for (int arm = 0; arm < ARM_COUNT; ++arm)
                        diagnosticEncoderBaseline[arm] = Maslow.axis[arm].getEncoderReadFailures();
                    waypoint            = 0;
                    recomputeCountIndex = 0;
                    previousFitnessRms  = -1.0;
                    lastRecomputePassed = false;
                    if (auto* kinematics = getKinematics()) {
                        geometryBeforeCalibration = { true,
                            kinematics->getTlX(), kinematics->getTlY(),
                            kinematics->getTrX(), kinematics->getTrY(),
                            kinematics->getBrX(), extendDist };
                        keepCalibrationGeometry = false;
                    }
                }

                currentState = CALIBRATION_IN_PROGRESS;

                //Reset the axis targets at the beginning of calibration
                Maslow.axis[_TL].setTarget(Maslow.axis[_TL].getPosition());
                Maslow.axis[_TR].setTarget(Maslow.axis[_TR].getPosition());

                sys.set_state(State::Homing);

                //If we are at the first point we need to generate the grid before we can start
                if (waypoint == 0) {
                    resetMeasurementState();
                    // Initialize calibration loop state for fresh start
                    calibrationDirection     = UP;
                    measurementInProgress    = true;
                    orientationDetectionDone = false;  // Reset orientation detection flag for new calibration
                    orientationDetectTimer   = 0;      // Reset timer so detection starts fresh

                    if (!generate_calibration_grid()) {
                        log_error("Find Anchors start failed: invalid calibration grid/range");
                        resetCalibrationState();
                        requestStateChange(EXTENDEDOUT);
                        return false;
                    }
                }
                //We have just finished the first six points and have updated anchor locations so it's time to generate the grid again
                //if the user has selected for it to be generated automatically
                if (waypoint == 6 && calibration_grid_width_mm_X == 0 && calibration_grid_height_mm_Y == 0) {
                    if (!generate_calibration_grid()) {
                        log_error("Find Anchors start failed: invalid calibration grid/range");
                        resetCalibrationState();
                        requestStateChange(EXTENDEDOUT);
                        return false;
                    }
                }
                Maslow.stop();

                //Save the z-axis 'stop' position
                Maslow.targetZ = 0;
                Maslow.setZStop();

                //Recalculate the center position because the machine dimensions may have been updated
                updateCenterXY();

                //At this point it's likely that we have just sent the machine new cordinates for the anchor points so we need to figure out our new XY
                //cordinates by looking at the current lengths of the top two belts.
                //If we can't load the position, that's OK, we can still go ahead with the calibration and the first point will make a guess for it
                float x          = 0;
                float y          = 0;
                auto  kinematics = getKinematics();

                // Get current Z position to accurately convert measurements to XY plane
                float* mpos     = get_mpos();
                float  currentZ = mpos[2];

                // Compute total vertical distances for TL and TR
                float tlTotalZ = (currentZ + kinematics->getTlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float trTotalZ = (currentZ + kinematics->getTrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());

                if (kinematics && computeXYfromLengths(measurementToXYPlane(Maslow.axis[_TL].getPosition(), tlTotalZ),
                                                       measurementToXYPlane(Maslow.axis[_TR].getPosition(), trTotalZ),
                                                       x,
                                                       y)) {
                    //We reset the last waypoint to where it actually is so that we can move from the updated position to the next waypoint
                    if (waypoint > 0) {
                        calibrationGrid[waypoint - 1][0] = x;
                        calibrationGrid[waypoint - 1][1] = y;
                    }

                    log_info("Machine Position found as X: " << x << " Y: " << y);

                    //Set the internal machine position using actual belt positions to avoid synchronization issues
                    // Get current belt positions from hardware and set motor steps directly
                    float beltLength[ARM_COUNT];
                    for (int arm = _TL; arm < ARM_COUNT; arm++) {
                        beltLength[arm] = Maslow.axis[arm].getPosition();  // Actual belt position from hardware
                    }

                    log_debug("Setting motor positions from hardware readings:");
                    log_debug("TL: " << beltLength[_TL] << " TR: " << beltLength[_TR] << " BL: " << beltLength[_BL]
                                    << " BR: " << beltLength[_BR]);

                    // Set motor positions directly from hardware readings
                    // Axis mapping: A=TL(0), B=TR(1), C=BL(2), D=BR(3), Z=router(4)
                    set_motor_steps(0, mpos_to_steps(beltLength[_TL], 0));  // A axis = TL belt
                    set_motor_steps(1, mpos_to_steps(beltLength[_TR], 1));  // B axis = TR belt
                    set_motor_steps(2, mpos_to_steps(beltLength[_BL], 2));  // C axis = BL belt
                    set_motor_steps(3, mpos_to_steps(beltLength[_BR], 3));  // D axis = BR belt
                    set_motor_steps(4, mpos_to_steps(0.0, 4));              // Z axis = 0 (surface level) during calibration

                    gc_sync_position();  //This updates the Gcode engine with the new position from the stepping engine that we set with set_motor_steps
                    plan_sync_position();
                }

                sys.set_state(State::Homing);

                calibrationInProgress = true;  //Should be replaced by state machine
                success               = true;
                break;
            } else {
                log_warn("校准未开始 | 请先完成放带");
                break;
            }
        case CALIBRATION_COMPUTING:  //We can enter calibration computing from calibration in progress
            if (currentState == CALIBRATION_IN_PROGRESS) {
                currentState          = CALIBRATION_COMPUTING;
                calibrationInProgress = false;
                success               = true;
                break;
            } else {
                log_info("Cannot enter Find Anchors computing from state " << stateNames[currentState].name);
                break;
            }
        case READY_TO_CUT:  //We can enter ready to cut from calibration in progress, calibration computing or taking slack
            if (currentState == CALIBRATION_IN_PROGRESS || currentState == CALIBRATION_COMPUTING || currentState == TAKING_SLACK) {
                currentState = READY_TO_CUT;
                
                // Synchronize motor positions with actual belt positions to prevent jogging issues
                // This is especially critical when transitioning from CALIBRATION_COMPUTING
                float beltLength[ARM_COUNT];
                for (int arm = _TL; arm < ARM_COUNT; arm++) {
                    beltLength[arm] = Maslow.axis[arm].getPosition();  // Actual belt position from hardware
                }

                log_debug("Synchronizing motor positions for READY_TO_CUT:");
                log_debug("TL: " << beltLength[_TL] << " TR: " << beltLength[_TR] << " BL: " << beltLength[_BL]
                                << " BR: " << beltLength[_BR]);

                // Set motor positions directly from hardware readings to ensure motion system accuracy
                // Axis mapping: A=TL(0), B=TR(1), C=BL(2), D=BR(3), Z=router(4)
                set_motor_steps(0, mpos_to_steps(beltLength[_TL], 0));  // A axis = TL belt
                set_motor_steps(1, mpos_to_steps(beltLength[_TR], 1));  // B axis = TR belt
                set_motor_steps(2, mpos_to_steps(beltLength[_BL], 2));  // C axis = BL belt
                set_motor_steps(3, mpos_to_steps(beltLength[_BR], 3));  // D axis = BR belt
                // Z axis position is preserved during transition to READY_TO_CUT

                gc_sync_position();   // Update GCode engine with synchronized position
                plan_sync_position(); // Update motion planner with synchronized position
                
                sys.set_state(State::Idle);
                // Explicitly save belt positions now that calibration/take-slack is complete and belts are tight
                Maslow.saveBeltPositions();
                success = true;
                break;
            } else {
                break;
            }
        case RELEASE_TENSION:  //We can enter release tension from any stable state (the machine is not currently performing an action)
            if (currentState == READY_TO_CUT || currentState == UNKNOWN || currentState == EXTENDEDOUT ||
                currentState == CALIBRATION_COMPUTING || currentState == RELEASE_TENSION) {
                previousState   = (currentState != RELEASE_TENSION) ? currentState : previousState;
                currentState    = RELEASE_TENSION;
                complyCallTimer = millis();
                retracting[_TL] = false;
                retracting[_TR] = false;
                retracting[_BL] = false;
                retracting[_BR] = false;
                for (int arm = _TL; arm < ARM_COUNT; arm++) {
                    Maslow.axis[arm].reset();  //This just resets the thresholds for pull tight
                }
                success = true;
                break;
            } else {
                log_info("Cannot release tension from state " << stateNames[currentState].name);
                break;
            }
        default:
            return false;
    }

    if (success) {
        // The WebUI consumes the INFO state report to update its controls.
        printCurrentState();
    }

    return success;
}

// Report only unfinished belts. A pause while the operator pulls a belt is normal.
void Calibration::logPendingBelts(bool extending) {
    const unsigned long now = millis();
    if (now - beltOperationLogTime < 5000UL || !atMsgLevel(MsgLevelInfo)) return;
    beltOperationLogTime = now;
    const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
    LogStream line("[MSG:INFO: ");
    if (extending) {
        line << "放带 | 等待到达 " << extendDist << " mm";
    } else {
        line << "收带 | 等待拉紧";
    }
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (extending ? extended[arm] : !retracting[arm]) continue;
        auto& belt = Maslow.axis[arm];
        line << " | " << labels[arm] << " " << belt.getPosition() << " mm"
             << " / " << belt.getMotorCurrent() << " ADC / PWM " << belt.getMotorPower()
             << " / 编码器读取失败累计 " << static_cast<unsigned>(belt.getEncoderReadFailures());
    }
}

// Stage names describe the next control operation; snapshots show the last PWM command.
void Calibration::diagnosticStage(const char* stage) {
    if (!calibrationInProgress || currentState != CALIBRATION_IN_PROGRESS) return;
    if (diagnosticPhase && strcmp(diagnosticPhase, stage) == 0) return;
    diagnosticPhase = stage;
    diagnosticPhaseStart = millis();
    const char* label = stage;
    if (strcmp(stage, "horizontal_initial_tighten") == 0) label = "四带初次拉紧";
    else if (strcmp(stage, "horizontal_tension_fixed_reference") == 0) label = "下方两带依次拉紧";
    else if (strcmp(stage, "horizontal_settle_fixed_reference") == 0) label = "等待带长稳定后采样";
    else if (strcmp(stage, "horizontal_measure_bottom") == 0) label = "下方两带张紧采样";
    else if (strcmp(stage, "measure") == 0 || strcmp(stage, "measurement_start") == 0) label = "采样";
    else if (strcmp(stage, "move") == 0) label = "移向采集点";
    else if (strcmp(stage, "orientation_start") == 0) label = "检测安装方向";
    else if (strcmp(stage, "orientation_extend") == 0) label = "方向检测放带";
    else if (strcmp(stage, "orientation_return") == 0) label = "方向检测收带";
    log_info("校准 | 第 " << waypoint + 1 << " 点 | " << label);
    diagnosticSnapshot();
}

void Calibration::diagnosticSnapshot() {
    diagnosticLastLog = millis();
    log_debug("CALDIAG stage=" << (diagnosticPhase ? diagnosticPhase : "start")
             << " wp=" << waypoint << " run=" << diagnosticRun
             << " elapsed_ms=" << static_cast<uint32_t>(diagnosticLastLog - diagnosticPhaseStart)
             << " tight_mask=" << diagnosticTightMask
             << " threshold_adc=" << diagnosticCurrentThreshold);
    const char* labels[] = { "TL", "TR", "BL", "BR" };
    for (int arm = 0; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        log_debug("CALDIAG " << labels[arm] << " pos=" << axis.getPosition()
                 << " target=" << axis.getTarget() << " pwm=" << axis.getMotorPower()
                 << " current_adc=" << axis.getMotorCurrent()
                 << " enc_fail_run=" << (axis.getEncoderReadFailures() - diagnosticEncoderBaseline[arm]));
    }
    // Compact four-arm trace at the same 500 ms cadence.  INFO level so it is
    // visible without enabling debug: the 11-13 run showed a dead BR drive, but
    // per-arm debug snapshots were suppressed and the exact moment it died was
    // unrecoverable.  Format: <label>=pos,current,pwm per arm.
    log_info("CALDIAG trace"
             << " TL=" << Maslow.axis[_TL].getPosition() << "," << Maslow.axis[_TL].getMotorCurrent()
             << "," << Maslow.axis[_TL].getMotorPower() << " TR=" << Maslow.axis[_TR].getPosition() << ","
             << Maslow.axis[_TR].getMotorCurrent() << "," << Maslow.axis[_TR].getMotorPower()
             << " BL=" << Maslow.axis[_BL].getPosition() << "," << Maslow.axis[_BL].getMotorCurrent()
             << "," << Maslow.axis[_BL].getMotorPower() << " BR=" << Maslow.axis[_BR].getPosition() << ","
             << Maslow.axis[_BR].getMotorCurrent() << "," << Maslow.axis[_BR].getMotorPower());
}

// Logging has no authority over motor outputs, errors, or calibration state.
void Calibration::diagnosticUpdate() {
    if (!calibrationInProgress || currentState != CALIBRATION_IN_PROGRESS) return;
    if (diagnosticWaypoint != waypoint) {
        diagnosticWaypoint = waypoint;
        diagnosticPhase = nullptr;
        diagnosticPhaseStart = millis();
    }
    if (millis() - diagnosticLastLog >= 500UL) diagnosticSnapshot();
}

// -Maslow homing loop. This is used whenver any of the homing funcitons are active (belts extending or retracting)
void Calibration::home() {
    switch (currentState) {
        case RETRACTING: {
            //run all the retract functions untill we hit the current limit
            const int arms[ARM_COUNT] = { _TL, _TR, _BL, _BR };
            for (int i = 0; i < ARM_COUNT; ++i) {
                const int arm = arms[i];
                if (!retracting[arm]) continue;
                if (Maslow.axis[arm].retract()) {
                    retracting[arm] = false;
                    axis_homed[arm] = true;
                    extended[arm]   = false;
                } else if (Maslow.axis[arm].tightFault()) {
                    // Retraction never reached the current limit: the belt is
                    // jammed or the driver has no output.  Latch an emergency stop
                    // so no further force is commanded into the jam.
                    const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
                    const bool  noDrive = Maslow.axis[arm].tightOutcome() == MotorUnit::TIGHT_NO_DRIVE;
                    Maslow.eStop(String(noDrive ? "收带异常 | 驱动无电流输出 | " : "收带异常 | 带长不变化（堵转）| ")
                                 + labels[arm]);
                    return;
                }
            }

            //Once the limits are hit switch to the next state
            if (!retracting[_TL] && !retracting[_BL] && !retracting[_BR] && !retracting[_TR]) {
                requestStateChange(RETRACTED);
            } else {
                logPendingBelts(false);
            }

            break;
        }
        case EXTENDING:
            //decompress belts for the first half second
            if (millis() - extendCallTimer < 700) {
                if (millis() - extendCallTimer > 0)
                    Maslow.axis[_BR].decompressBelt();
                if (millis() - extendCallTimer > 150)
                    Maslow.axis[_BL].decompressBelt();
                if (millis() - extendCallTimer > 250)
                    Maslow.axis[_TR].decompressBelt();
                if (millis() - extendCallTimer > 350)
                    Maslow.axis[_TL].decompressBelt();
            }
            //then make all the belts comply until they are extended fully, or user terminates it
            else {
                if (!extended[_TL])
                    extended[_TL] = Maslow.axis[_TL].extend(extendDist);
                if (!extended[_TR])
                    extended[_TR] = Maslow.axis[_TR].extend(extendDist);
                if (!extended[_BL])
                    extended[_BL] = Maslow.axis[_BL].extend(extendDist);
                if (!extended[_BR])
                    extended[_BR] = Maslow.axis[_BR].extend(extendDist);
                if (extended[_TL] && extended[_TR] && extended[_BL] && extended[_BR]) {
                    log_info("放带 | 四条皮带均已达到目标 " << extendDist << " mm");
                    requestStateChange(EXTENDEDOUT);
                } else {
                    logPendingBelts(true);
                }
            }
            break;
        case TAKING_SLACK:
            if (takeSlackFunc()) {  //Returns true. Requests correct state transition within function
                takeSlack = false;
                deallocateCalibrationMemory();
            }
            break;
        case RELEASE_TENSION:
            {
                unsigned long elapsed = millis() - complyCallTimer;
                //decompress belts for the first 40ms
                if (elapsed < 40) {
                    Maslow.axis[_BR].decompressBelt();
                    Maslow.axis[_BL].decompressBelt();
                    Maslow.axis[_TR].decompressBelt();
                    Maslow.axis[_TL].decompressBelt();
                }
                //comply for 760ms (40-800ms)
                else if (elapsed < 800) {
                    for (int arm = _TL; arm < ARM_COUNT; arm++) {
                        Maslow.axis[arm].comply();
                    }
                }
                //stop motors and wait for settling (800-1300ms)
                else if (elapsed < 1300) {
                    for (int arm = _TL; arm < ARM_COUNT; arm++) {
                        Maslow.axis[arm].stop();
                    }
                }
                //transition to next state after settling period
                else {
                    for (int arm = _TL; arm < ARM_COUNT; arm++) {
                        Maslow.axis[arm].stop();
                    }
                    // Don't call sys.set_state here - it will be called by requestStateChange

                    // If the machine was in READY_TO_CUT, EXTENDEDOUT, or CALIBRATION_COMPUTING state before releasing tension,
                    // return to EXTENDEDOUT state, otherwise go to UNKNOWN
                    if (previousState == READY_TO_CUT || previousState == EXTENDEDOUT || previousState == CALIBRATION_COMPUTING) {
                        requestStateChange(EXTENDEDOUT);
                    } else {
                        requestStateChange(UNKNOWN);
                    }
                }
            }
            break;
        case CALIBRATION_IN_PROGRESS:
            calibration_loop();
            break;
        case CALIBRATION_COMPUTING:
            // In CALIBRATION_COMPUTING state, we're waiting for the computer to acknowledge
            for (int arm = _TL; arm < ARM_COUNT; arm++) {
                Maslow.axis[arm].stop();
            }
            break;
        case READY_TO_CUT:
            // When calibration is complete and we're ready to cut, ensure we're in Idle state
            // and stop any residual motor activity
            sys.set_state(State::Idle);
            for (int arm = _TL; arm < ARM_COUNT; arm++) {
                Maslow.axis[arm].stop();
            }
            break;
    }

    handleMotorOverides();

    //if we are done with all the homing moves, switch system state back to Idle?
    if (currentState != RETRACTING && currentState != EXTENDING && currentState != RELEASE_TENSION &&
        currentState != CALIBRATION_COMPUTING && !calibrationInProgress &&
        !takeSlack && !checkOverides()) {
        sys.set_state(State::Idle);
    }
}

//------------------------------------------------------
//------------------------------------------------------ Homing and calibration functions
//------------------------------------------------------

bool Calibration::recomputeAnchorsWithLevenbergMarquardt(int measurementCount) {
    lastRecomputePassed = false;
    const double rmsLimit = calibrationBootstrap17 ? 10.0 : FITNESS_RMS_FAIL_MM;
    const double maxResidualLimit = calibrationBootstrap17 ? 30.0 : FITNESS_MAX_RES_FAIL_MM;
    try {
        serviceCalibrationWatchdogs(true);

        if (measurementCount < 3 || measurementCount > CALIBRATION_GRID_SIZE_MAX || calibration_data == nullptr) {
            log_error("Find Anchors recompute failed: invalid measurement count/storage");
            return false;
        }

        auto kinematics = getKinematics();
        if (!kinematics) {
            log_error("Find Anchors recompute failed: MaslowKinematics unavailable");
            return false;
        }

        std::vector<CalibrationMeasurement> measurements;
        measurements.reserve(measurementCount);
        for (int i = 0; i < measurementCount; i++) {
            for (int arm = 0; arm < ARM_COUNT; ++arm) {
                if (!std::isfinite(calibration_data[i][arm]) || calibration_data[i][arm] <= 0) {
                    log_error("Find Anchors recompute failed: invalid measurement " << i << " arm=" << arm);
                    return false;
                }
            }
            measurements.push_back({ calibration_data[i][0], calibration_data[i][1], calibration_data[i][2], calibration_data[i][3] });
        }

        // Capture initial anchor estimates for retry perturbations
        const double tlX0 = kinematics->getTlX();
        const double tlY0 = kinematics->getTlY();
        const double trX0 = kinematics->getTrX();
        const double trY0 = kinematics->getTrY();
        const double brX0 = kinematics->getBrX();

        // Perturbation offsets applied to anchor starting positions on each retry.
        // tl and tr are perturbed symmetrically (opposite X) to preserve rough frame symmetry.
        // There are LM_MAX_RETRIES entries — one per retry after the initial attempt (attempt 0).
        // Each retry is cheap (LM converges in tens of iterations) and the watchdog is serviced
        // inside the loop, so a larger retry count does not cause problems on the ESP32.
        constexpr int    LM_MAX_RETRIES     = 10;
        constexpr double LM_PERTURB_SMALL   = 25.0;  // mm — first pass of perturbations
        constexpr double LM_PERTURB_LARGE   = 50.0;  // mm — second pass with larger offsets
        constexpr double LM_LAMBDA_OVERFLOW = 1e12;  // lambda threshold above which LM is considered stalled
        // clang-format off
        const double perturbX[LM_MAX_RETRIES] = {
             LM_PERTURB_SMALL, -LM_PERTURB_SMALL,  0.0,               0.0,
             LM_PERTURB_SMALL, -LM_PERTURB_SMALL,
             LM_PERTURB_LARGE, -LM_PERTURB_LARGE,  0.0,               0.0 };
        const double perturbY[LM_MAX_RETRIES] = {
             0.0,               0.0,               LM_PERTURB_SMALL, -LM_PERTURB_SMALL,
             LM_PERTURB_SMALL, -LM_PERTURB_SMALL,
             0.0,               0.0,               LM_PERTURB_LARGE, -LM_PERTURB_LARGE };
        // clang-format on

        std::vector<double> globalBestParams;
        double              globalBestSSR = std::numeric_limits<double>::infinity();
        bool                anyConverged  = false;

        for (int attempt = 0; attempt <= LM_MAX_RETRIES; attempt++) {
            if (attempt > 0) {
                log_info("Find Anchors LM retry " << attempt << "/" << LM_MAX_RETRIES << " with perturbed anchors");
            }

            const double px = (attempt > 0) ? perturbX[attempt - 1] : 0.0;
            const double py = (attempt > 0) ? perturbY[attempt - 1] : 0.0;

            std::vector<double> params;
            params.reserve(5 + 2 * measurementCount);
            params.push_back(tlX0 + px);
            params.push_back(tlY0 + py);
            params.push_back(trX0 - px);  // symmetric: tr perturbed opposite to tl in X
            params.push_back(trY0 + py);
            params.push_back(brX0);

            for (const auto& measurement : measurements) {
                serviceCalibrationWatchdogs(true);
                double sx = 0.0;
                double sy = 0.0;
                estimateSledPosition(measurement, params[0], params[1], params[2], params[3], params[4], sx, sy);
                params.push_back(sx);
                params.push_back(sy);
            }

            std::vector<double> residuals;
            bundleResiduals(measurements, params, residuals);
            double currentSSR = sumSquaredResiduals(residuals);
            if (!std::isfinite(currentSSR)) {
                log_error("Find Anchors recompute failed: non-finite initial geometry");
                return false;
            }

            std::vector<double> bestParams = params;
            double              bestSSR    = currentSSR;
            double              lambda     = LM_INITIAL_LAMBDA;
            int                 rejections = 0;
            std::vector<double> nextParams;
            std::vector<double> nextResiduals;
            int                 iterationCount = 0;
            bool attemptConverged = false;

        for (int iteration = 0; iteration < LM_MAX_ITERATIONS; iteration++) {
            iterationCount = iteration + 1;
            serviceCalibrationWatchdogs(true);

            const double tlX = params[0], tlY = params[1];
            const double trX = params[2], trY = params[3];
            const double brX = params[4];

            double u[5][5]      = {};
            double ga[5]        = {};
            double schurSub[5][5] = {};
            double schurGain[5] = {};
            double pointGradientMax = 0.0;

            for (size_t i = 0; i < measurements.size(); i++) {
                const size_t sxIndex = 5 + 2 * i;
                const size_t syIndex = sxIndex + 1;

                double w[5][2];
                double gi[2];
                double v00 = 0.0, v01 = 0.0, v11 = 0.0;
                accumulatePointBlocks(
                    measurements[i], tlX, tlY, trX, trY, brX, params[sxIndex], params[syIndex], u, ga, w, gi, v00, v01, v11);
                pointGradientMax = std::max(pointGradientMax, std::max(std::abs(gi[0]), std::abs(gi[1])));

                double invV[2][2];
                if (!invertDamped2x2(v00, v01, v11, lambda, invV)) {
                    log_error("Find Anchors recompute failed: singular 2x2 block at iteration " << iteration);
                    return false;
                }

                for (size_t a = 0; a < 5; a++) {
                    const double winv0 = w[a][0] * invV[0][0] + w[a][1] * invV[1][0];
                    const double winv1 = w[a][0] * invV[0][1] + w[a][1] * invV[1][1];
                    schurGain[a] += winv0 * gi[0] + winv1 * gi[1];
                    for (size_t b = a; b < 5; b++) {
                        schurSub[a][b] += winv0 * w[b][0] + winv1 * w[b][1];
                    }
                }
            }

            double gradientMax = pointGradientMax;
            for (const double g : ga) gradientMax = std::max(gradientMax, std::abs(g) / measurementCount);
            // Exact solutions/numerical optima need not produce a strictly lower SSR.
            // Test the undamped gradient, so a huge lambda cannot fake convergence.
            if (gradientMax < LM_CONVERGENCE_THRESHOLD) {
                attemptConverged = true;
                break;
            }

            for (size_t a = 0; a < 5; a++) {
                for (size_t b = 0; b < a; b++) {
                    u[a][b]        = u[b][a];
                    schurSub[a][b] = schurSub[b][a];
                }
            }

            double schurMatrix[5][5];
            double schurRhs[5];
            for (size_t a = 0; a < 5; a++) {
                for (size_t b = 0; b < 5; b++) {
                    schurMatrix[a][b] = u[a][b] - schurSub[a][b];
                }
                schurMatrix[a][a] += lambda * std::max(u[a][a], 1e-10);
                schurRhs[a] = -ga[a] + schurGain[a];
            }

            double anchorStep[5];
            if (!solve5x5(schurMatrix, schurRhs, anchorStep)) {
                log_error("Find Anchors recompute failed: reduced linear solver did not converge at iteration " << iteration);
                return false;
            }

            nextParams = params;
            for (size_t i = 0; i < 5; i++) {
                nextParams[i] += anchorStep[i];
            }

            for (size_t i = 0; i < measurements.size(); i++) {
                const size_t sxIndex = 5 + 2 * i;
                const size_t syIndex = sxIndex + 1;
                const double sx      = params[sxIndex];
                const double sy      = params[syIndex];

                double jia[4][5];
                double jis[4][2];
                double ri[4];
                measurementJacobiansAndResiduals(measurements[i], tlX, tlY, trX, trY, brX, sx, sy, jia, jis, ri);

                double v00 = 0.0, v01 = 0.0, v11 = 0.0;
                double gi[2] = {};
                double w[5][2] = {};
                for (size_t row = 0; row < 4; row++) {
                    const double js0 = jis[row][0];
                    const double js1 = jis[row][1];
                    v00 += js0 * js0;
                    v01 += js0 * js1;
                    v11 += js1 * js1;
                    gi[0] += js0 * ri[row];
                    gi[1] += js1 * ri[row];
                    for (size_t a = 0; a < 5; a++) {
                        w[a][0] += jia[row][a] * js0;
                        w[a][1] += jia[row][a] * js1;
                    }
                }

                double invV[2][2];
                if (!invertDamped2x2(v00, v01, v11, lambda, invV)) {
                    log_error("Find Anchors recompute failed: singular 2x2 block at iteration " << iteration);
                    return false;
                }

                double pointRhs0 = -gi[0];
                double pointRhs1 = -gi[1];
                for (size_t a = 0; a < 5; a++) {
                    pointRhs0 -= w[a][0] * anchorStep[a];
                    pointRhs1 -= w[a][1] * anchorStep[a];
                }

                const double sxStep = invV[0][0] * pointRhs0 + invV[0][1] * pointRhs1;
                const double syStep = invV[1][0] * pointRhs0 + invV[1][1] * pointRhs1;
                nextParams[sxIndex] += sxStep;
                nextParams[syIndex] += syStep;
            }

            bundleResiduals(measurements, nextParams, nextResiduals);
            const double nextSSR = sumSquaredResiduals(nextResiduals);

            double stepNormSquared = 0.0;
            for (size_t i = 0; i < params.size(); ++i) {
                const double step = nextParams[i] - params[i];
                stepNormSquared += step * step;
            }
            if (std::isfinite(nextSSR) && nextSSR < currentSSR) {
                params = std::move(nextParams);
                residuals = std::move(nextResiduals);
                currentSSR = nextSSR;
                lambda = std::max(lambda * LM_LAMBDA_DECREASE, 1e-12);
                rejections = 0;

                if (currentSSR < bestSSR) {
                    bestSSR = currentSSR;
                    bestParams = params;
                }

                if (std::sqrt(stepNormSquared) < LM_CONVERGENCE_THRESHOLD && lambda <= LM_INITIAL_LAMBDA) {
                    attemptConverged = true;
                    break;
                }
            } else {
                lambda *= LM_LAMBDA_INCREASE;
                rejections++;
                if (rejections > LM_MAX_REJECTIONS || lambda > LM_LAMBDA_OVERFLOW) {
                    break;
                }
            }
            // end of LM loop
            }
            const bool thisConverged = attemptConverged;
            log_debug("Find Anchors LM attempt=" << attempt << " iterations=" << iterationCount
                                                 << " bestSSR=" << bestSSR << " converged=" << thisConverged);

            if (thisConverged || bestSSR < globalBestSSR) {
                globalBestSSR    = bestSSR;
                globalBestParams = bestParams;
            }

            if (thisConverged) {
                anyConverged = true;
                break;
            }
        }  // end retry loop

        serviceCalibrationWatchdogs(true);

        // ── Fitness computation ────────────────────────────────────────────────
        if (globalBestParams.size() != static_cast<size_t>(5 + 2 * measurementCount) || !std::isfinite(globalBestSSR)) {
            log_error("Find Anchors recompute failed: no finite solution");
            return false;
        }
        for (const double p : globalBestParams) {
            if (!std::isfinite(p)) return false;
        }
        if (globalBestParams[1] <= 0 || globalBestParams[3] <= 0 || globalBestParams[4] <= 0 ||
            globalBestParams[2] <= globalBestParams[0]) {
            log_error("Find Anchors recompute failed: invalid anchor ordering");
            return false;
        }
        std::vector<double> finalRes;
        bundleResiduals(measurements, globalBestParams, finalRes);

        CalibrationFitness fit;
        fit.rms       = std::sqrt(globalBestSSR / (4.0 * measurementCount));
        fit.converged = anyConverged;

        fit.maxResidual = 0.0;
        for (const double r : finalRes) {
            const double ar = std::abs(r);
            if (ar > fit.maxResidual) {
                fit.maxResidual = ar;
            }
        }

        for (int j = 0; j < 4; j++) {
            double sumSq = 0.0;
            for (int i = 0; i < measurementCount; i++) {
                const double r = finalRes[4 * i + j];
                sumSq += r * r;
            }
            fit.rmsPerAnchor[j] = std::sqrt(sumSq / measurementCount);
        }

        // ── Fitness gates ──────────────────────────────────────────────────────

        // Gate 1: convergence
        if (!fit.converged) {
            log_error("Find Anchors fit failed: LM did not converge after retries - the math solver stalled; try calibrating again");
            return false;
        }

        // Gate 2: overall RMS
        if (!std::isfinite(fit.rms) || fit.rms > rmsLimit) {
            log_error("Find Anchors fit failed: rms=" << fit.rms << "mm exceeds limit " << rmsLimit << "mm");
            return false;
        }

        // Gate 3: max residual — find worst anchor/measurement index for the log
        if (fit.maxResidual > maxResidualLimit) {
            int    worstI = 0, worstJ = 0;
            double worstVal = 0.0;
            for (int i = 0; i < measurementCount; i++) {
                for (int j = 0; j < 4; j++) {
                    const double ar = std::abs(finalRes[4 * i + j]);
                    if (ar > worstVal) {
                        worstVal = ar;
                        worstI   = i;
                        worstJ   = j;
                    }
                }
            }
            log_error("Find Anchors fit failed: maxResidual=" << fit.maxResidual << "mm at anchor=" << worstJ
                                                              << " measurement=" << worstI << " (limit " << maxResidualLimit << "mm)");
            return false;
        }

        // ── All residual gates passed ─────────────────────────────────────────
        log_info("Find Anchors fit: rms=" << fit.rms << "mm max=" << fit.maxResidual << "mm"
                                          << " perAnchor=[" << fit.rmsPerAnchor[0] << "," << fit.rmsPerAnchor[1] << ","
                                          << fit.rmsPerAnchor[2] << "," << fit.rmsPerAnchor[3] << "]mm"
                                          << " converged=" << fit.converged);

        kinematics->setCalibrationAnchors(globalBestParams[0], globalBestParams[1], globalBestParams[2], globalBestParams[3], globalBestParams[4]);
        if (!std::isfinite(kinematics->getCenterX()) || !std::isfinite(kinematics->getCenterY())) {
            kinematics->setCalibrationAnchors(tlX0, tlY0, trX0, trY0, brX0);
            log_error("Find Anchors fit rejected: non-finite frame center; previous anchors restored");
            return false;
        }
        previousFitnessRms = fit.rms;
        lastRecomputePassed = true;
        // The fitted last sled point is expressed in anchor coordinates. Rebase it
        // to the NEW center before the next move; the previous grid point used the old geometry.
        const int last = measurementCount - 1;
        Maslow.x = globalBestParams[5 + 2 * last] - kinematics->getCenterX();
        Maslow.y = globalBestParams[6 + 2 * last] - kinematics->getCenterY();
        if (calibrationGrid != nullptr) {
            calibrationGrid[last][0] = Maslow.x;
            calibrationGrid[last][1] = Maslow.y;
        }
        log_info("Find Anchors recompute complete: tl=(" << globalBestParams[0] << "," << globalBestParams[1] << ") tr=(" << globalBestParams[2] << ","
                                                        << globalBestParams[3] << ") brX=" << globalBestParams[4]
                                                        << " SSR=" << globalBestSSR << " points=" << measurementCount);
        return true;
    } catch (const std::bad_alloc&) {
        log_error("Find Anchors recompute failed: out of memory at points=" << measurementCount);
        return false;
    } catch (...) {
        log_error("Find Anchors recompute failed: unexpected exception at points=" << measurementCount);
        return false;
    }
}

void Calibration::logClbmMeasurements(int measurementCount) const {
    if (measurementCount <= 0 || calibration_data == nullptr) {
        return;
    }

    std::string clbm = "CLBM:[";
    clbm.reserve(16 + static_cast<size_t>(measurementCount) * 48);

    char item[64];
    for (int i = 0; i < measurementCount; i++) {
        snprintf(item,
                 sizeof(item),
                 "{bl:%g, br:%g, tr:%g, tl:%g}",
                 calibration_data[i][_BL],
                 calibration_data[i][_BR],
                 calibration_data[i][_TR],
                 calibration_data[i][_TL]);
        clbm += item;
        if (i + 1 < measurementCount) {
            clbm += ",";
        }
    }
    clbm += "]";

    log_info(clbm.c_str());
}

bool Calibration::updateExtendDistanceFromAnchors() {
    auto kinematics = getKinematics();
    if (!kinematics) {
        log_error("Find Anchors completed, but MaslowKinematics is unavailable for updating " << M << "_Extend_Dist");
        return false;
    }

    constexpr float safetyMargin = 100.0f;
    const float     extension    = kinematics->getBeltEndExtension() + kinematics->getArmLength();
    const float     xPos         = Maslow.x;
    const float     yPos         = Maslow.y;
    const float     zPos         = get_mpos()[2];

    const float zTotal[ARM_COUNT] = { zPos + kinematics->getTlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness(),
                                      zPos + kinematics->getTrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness(),
                                      zPos + kinematics->getBlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness(),
                                      zPos + kinematics->getBrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness() };

    const float beltLength[ARM_COUNT] = { kinematics->computeTL(xPos, yPos, zPos),
                                          kinematics->computeTR(xPos, yPos, zPos),
                                          kinematics->computeBL(xPos, yPos, zPos),
                                          kinematics->computeBR(xPos, yPos, zPos) };

    float distanceToAnchor[ARM_COUNT] = {};
    for (int arm = 0; arm < ARM_COUNT; arm++) {
        distanceToAnchor[arm] = measurementToXYPlane(beltLength[arm], fabsf(zTotal[arm]));
        if (!std::isfinite(distanceToAnchor[arm])) {
            log_error("Find Anchors completed, but invalid anchor distance prevented updating " << M << "_Extend_Dist");
            return false;
        }
    }

    const float trBlDiagonalAverage   = 0.5f * (distanceToAnchor[_TR] + distanceToAnchor[_BL]);
    const float tlBrDiagonalAverage   = 0.5f * (distanceToAnchor[_TL] + distanceToAnchor[_BR]);
    const float longestDiagonalAverage = std::max(trBlDiagonalAverage, tlBrDiagonalAverage);

    const float computedExtendDistance = longestDiagonalAverage + safetyMargin - extension;
    if (!std::isfinite(computedExtendDistance)) {
        log_error("Find Anchors completed, but computed " << M << "_Extend_Dist is invalid");
        return false;
    }

    extendDist = std::max(0.0f, computedExtendDistance);
    log_info("Find Anchors set " << M << "_Extend_Dist=" << extendDist << " (TR-BL avg=" << trBlDiagonalAverage
                                 << ", TL-BR avg=" << tlBrDiagonalAverage << ", extension=" << extension << ")");
    return true;
}

// --Maslow calibration loop
void Calibration::calibration_loop() {
    diagnosticUpdate();
    serviceCalibrationWatchdogs(false);

    if (waypoint >
        pointCount) {  //Point count is the total number of points to measure so if waypoint > pointcount then the overall measurement process is complete
        // lastRecomputePassed is set to true only inside recomputeAnchorsWithLevenbergMarquardt()
        // after all fitness gates pass; it is reset to false by resetCalibrationState().
        // Calibration always performs at least one recompute before reaching waypoint > pointCount.
        if (lastRecomputePassed) {
            if (!updateExtendDistanceFromAnchors()) {
                log_error("Find Anchors completed, but failed to update " << M << "_Extend_Dist");
                resetCalibrationState();
                requestStateChange(EXTENDEDOUT);
                return;
            }

            char saveCommand[] = "$CO";
            Error saveResult   = execute_line(saveCommand, allChannels, WebUI::AuthenticationLevel::LEVEL_ADMIN);
            if (saveResult != Error::Ok) {
                log_error("Find Anchors completed, but saving configuration failed: " << static_cast<int>(saveResult));
                resetCalibrationState();
                requestStateChange(EXTENDEDOUT);
                return;
            }

            //Reset all of the calibration variables to the defaults so that calibration can be run again
            keepCalibrationGeometry = true;
            resetCalibrationState();
            requestStateChange(READY_TO_CUT);
            log_info("校准完成 | 锚点已保存 | Find Anchors complete");
        } else {
            log_error("Find Anchors completed but final fit failed quality gates; anchors NOT saved");
            resetCalibrationState();
            requestStateChange(EXTENDEDOUT);
        }
        return;
    }

    // Run orientation detection at the start of calibration (waypoint == 0)
    // Continue calling detectOrientation() until it returns true (all phases complete)
    if (waypoint == 0 && !detectOrientation()) {
        return;  // Exit early while detection is in progress
    }

    //Taking measurment once we've reached the point
    if (measurementInProgress) {
        if (take_measurement_avg_with_check(waypoint, calibrationDirection)) {  //Takes a measurement and returns true if it's done
            // Never carry the last preload/hold PWM into the synchronous fit
            // or the non-blocking pause between waypoints.
            Maslow.stopMotors();
            measurementInProgress = false;

            waypoint++;  //Increment the waypoint counter

            if (waypoint > recomputePoints[recomputeCountIndex]) {  //If we have reached the end of this stage of the calibration process
                logClbmMeasurements(waypoint);
                if (!recomputeAnchorsWithLevenbergMarquardt(waypoint)) {
                    log_error("Find Anchors recompute failed");
                    resetCalibrationState();
                    requestStateChange(EXTENDEDOUT);
                    return;
                }
                recomputeCountIndex++;
            } else {
                hold(150);  // Reduced from 250ms to 150ms for faster calibration
            }
        }
    }

    //Move to the next point in the grid
    else {
        if (move_with_slack(calibrationGrid[waypoint - 1][0],
                            calibrationGrid[waypoint - 1][1],
                            calibrationGrid[waypoint][0],
                            calibrationGrid[waypoint][1])) {
            measurementInProgress = true;
            calibrationDirection  = get_direction(
                calibrationGrid[waypoint - 1][0],
                calibrationGrid[waypoint - 1][1],
                calibrationGrid[waypoint][0],
                calibrationGrid[waypoint][1]);  //This is used to set the order that the belts are pulled tight in the following measurement
            Maslow.x = calibrationGrid[waypoint][0];  //Are these ever used anywhere?
            Maslow.y = calibrationGrid[waypoint][1];
            hold(150);  // Reduced from 250ms to 150ms for faster calibration
        }
    }
}

// Restore a pose using saved anchors. No anchor fitting or configuration write occurs here.
bool Calibration::beginApplyTension() {
    const auto kinematics = getKinematics();
    // Keep this range identical to the MachineConfig handler for the same key.
    // They used to be 0.5..5.0 here and 0.5..8.0 there, so raising the limit at
    // runtime made Apply Tension silently refuse to start.
    if (!all_axis_homed() || !allAxisExtended() || !kinematics || retractCurrentThreshold <= 0
        || !std::isfinite(applyTensionMaxResidualMm)
        || applyTensionMaxResidualMm < 0.5f || applyTensionMaxResidualMm > 8.0f) return false;

    const uint32_t now = static_cast<uint32_t>(millis());
    ApplyTensionRecoveryState next;
    next.active = true;
    next.started = next.lastDiagnostic = next.lastPreloadUpdate = now;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        const double length = axis.getPosition();
        if (!axis.hasFreshEncoderFeedback(now) || !std::isfinite(length) || length <= 0) return false;
        next.startLength[arm] = length;
        next.readFailures[arm] = axis.getEncoderReadFailures();
        next.largeSteps[arm] = axis.getEncoderLargeSteps();
    }
    Maslow.stopMotors();
    savedAnchorHoldActive = false;
    applyTensionRecovery = next;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        Maslow.axis[arm].reset();
        Maslow.axis[arm].resetPID();
    }
    log_info("张紧 | 开始使用已保存的锚点定位");
    log_debug("RESTORE profile=saved_anchors_jog_fit_r1 phase=preload center_frame_x=" << kinematics->getCenterX()
             << " center_frame_y=" << kinematics->getCenterY()
             << " sample_span_limit=" << MaslowSavedAnchorRecovery::repeatabilityLimitMm
             << "mm geometry_limit=" << applyTensionMaxResidualMm << "mm");
    return true;
}

bool Calibration::failApplyTension(const char* reason, bool referenceInvalid, bool mechanicalStall) {
    const bool     readyHold     = currentState == READY_TO_CUT;
    const uint32_t now           = static_cast<uint32_t>(millis());
    const unsigned outsideMask   = applyTensionRecovery.motionOutsideToleranceMask;

    // A missed settle is a precision failure, not a lost reference: the belts
    // are still on the anchors and the encoders are absolute.  It may keep the
    // reference for a bounded number of consecutive misses.  Voiding NVS on the
    // first miss turned a 0.24 mm overshoot (BR 2.742 mm on 2026-11-13 18:2x)
    // into a full retract/extend cycle even though the log itself reported
    // belt_reference_valid=1.  The third consecutive miss still voids it, so an
    // axis that cannot settle stays visible instead of creeping.  A jam is not
    // a precision miss: the reference is trustworthy, the mechanics are not.
    const bool precisionMiss = readyHold && !referenceInvalid && !mechanicalStall;
    bool       voidReference = referenceInvalid;
    if (precisionMiss && ++settleFailureStreak >= MaslowCalibrationStability::maxConsecutiveSettleFailures) {
        voidReference       = true;
        settleFailureStreak = 0;
    }

    Maslow.stopMotors();
    if (applyTensionRecovery.motionSettling) logSavedAnchorSettling("stopped", now);
    if (applyTensionRecovery.sampling && !readyHold) logSavedAnchorSampling("stopped");

    // Keeping READY_TO_CUT for a near-miss is what keeps the machine usable.
    // Maslow.cpp only drives the belts while currentState == READY_TO_CUT, so
    // dropping to EXTENDEDOUT here made the planner accept a jog and then drive
    // nothing: on 2026-11-17 11:15 the sled sat still with no alarm and the
    // operator had to re-run Apply Tension (19 s) before the machine moved
    // again.  Idle hold stays armed, so the residual keeps being pulled in
    // while the operator decides; the three-miss rule above still ends it.
    const bool keepReady = precisionMiss && !voidReference;
    savedAnchorHoldActive = keepReady;
    // The recovery record is cleared either way, but a kept Ready hold keeps
    // running applyTensionFeedbackHealthy(), which compares the live encoder
    // counters against these baselines.  Left at zero they would make every
    // lifetime I2C miss since boot look new and alarm "encoder feedback lost"
    // on the first hold cycle, so rebase them on the current values.
    ApplyTensionRecoveryState next;
    if (keepReady) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            next.readFailures[arm] = Maslow.axis[arm].getEncoderReadFailures();
            next.largeSteps[arm]   = Maslow.axis[arm].getEncoderLargeSteps();
            next.startLength[arm]  = Maslow.axis[arm].getPosition();
        }
    }
    applyTensionRecovery = next;
    takeSlack             = false;
    if (keepReady) {
        // Same 4 Hz trace as a successful settle: it answers "is the hold loop
        // closing the residual or just standing there" without another jog.
        holdTraceStart   = now;
        holdTraceNext    = now + 250;
        holdTraceSamples = 12;
    }
    if (referenceInvalid) {
        // The reference is gone, so the consecutive-miss budget restarts with the
        // next accepted tension instead of carrying a stale count across it.
        settleFailureStreak = 0;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) axis_homed[arm] = false;
    }
    // Do not persist failed measurements as a valid position reference.
    // A quality failure alone does not invalidate a continuous encoder zero.
    currentState = keepReady ? READY_TO_CUT : (referenceInvalid ? UNKNOWN : EXTENDEDOUT);
    // A quality failure still has a valid belt reference and the belts are still
    // on the anchors, so hand control back as Idle: the operator can press Apply
    // Tension again immediately.  Only a lost or discontinuous reference
    // (position_error / encoder failure) alarms and requires a restart.
    sys.set_state(referenceInvalid ? State::Alarm : State::Idle);
    if (readyHold) {
        if (voidReference) {
            Maslow.markBeltPositionsStale();
            log_error("Ready hold stopped: " << reason << "; belt_reference_valid=" << !referenceInvalid
                      << " error_mm TL=" << Maslow.axis[_TL].getPositionError() << " TR=" << Maslow.axis[_TR].getPositionError()
                      << " BL=" << Maslow.axis[_BL].getPositionError() << " BR=" << Maslow.axis[_BR].getPositionError()
                      << " outside_mask=" << outsideMask
                      << "; belt reference voided, run Retract/Extend before moving");
        } else if (mechanicalStall) {
            // Distinct conclusion: a jam is a mechanical fault, so refusing to
            // drive again is the point.  The reference survives, so the operator
            // frees the axis and presses Apply Tension; no retract/extend, and
            // no 4 s of full duty pushed into a stuck driver first.
            log_error("Ready hold stopped: " << reason << "; belt_reference_valid=1"
                      << " error_mm TL=" << Maslow.axis[_TL].getPositionError() << " TR=" << Maslow.axis[_TR].getPositionError()
                      << " BL=" << Maslow.axis[_BL].getPositionError() << " BR=" << Maslow.axis[_BR].getPositionError()
                      << " outside_mask=" << outsideMask
                      << "; 卷轴/带路径卡死，基准仍有效：排除机械阻挡后重新张紧即可，不要继续点动");
        } else {
            log_warn("Ready hold stopped: " << reason << "; belt_reference_valid=1"
                     << " error_mm TL=" << Maslow.axis[_TL].getPositionError() << " TR=" << Maslow.axis[_TR].getPositionError()
                     << " BL=" << Maslow.axis[_BL].getPositionError() << " BR=" << Maslow.axis[_BR].getPositionError()
                     << " outside_mask=" << outsideMask
                     << "; reference kept, miss " << static_cast<int>(settleFailureStreak) << "/"
                     << static_cast<int>(MaslowCalibrationStability::maxConsecutiveSettleFailures)
                     << ", still in Ready: the hold loop keeps pulling the residual, jogging is allowed;"
                        " apply tension again if it does not close");
        }
    } else {
        log_error("Apply Tension stopped: " << reason << "; belt_reference_valid=" << !referenceInvalid);
    }
    printCurrentState();
    return true;
}

bool Calibration::applyTensionFeedbackHealthy(uint32_t now) {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        // Tolerate a few isolated I2C misses: an absolute-encoder sample that
        // fails leaves the cumulative count untouched, so the next good read
        // restores the exact position.  A real outage still shows up as stale
        // feedback (>100 ms without a sample), and a discontinuous count jump
        // is still treated as a lost reference.
        if (!axis.hasFreshEncoderFeedback(now) || !std::isfinite(axis.getPosition())
            || axis.getEncoderLargeSteps() != applyTensionRecovery.largeSteps[arm]
            || axis.getEncoderReadFailures() - applyTensionRecovery.readFailures[arm]
                   > MaslowCalibrationStability::maxTransientEncoderReadFailures)
            return false;
    }
    return true;
}

bool Calibration::updateApplyTensionHold(uint32_t now) {
    auto& recovery = applyTensionRecovery;
    bool conflict = false;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        if (!axis.recomputeCalibrationHold()) {
            failApplyTension("hold feedback unavailable", true);
            return false;
        }
        conflict = conflict ||
            (std::fabs(axis.getPosition() - axis.getTarget()) > 5.0
             && std::fabs(axis.getMotorPower()) >= MaslowCalibrationHold::maxDrivePWM - 1.0);
    }
    // 2026-11-17: only the Ready hold may tolerate the known bounded residual.
    // Clear the per-arm tolerance windows outside that phase so a fresh tension
    // (or a settle that disarmed the hold) cannot inherit a stale baseline.
    if (!savedAnchorHoldActive) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            recovery.holdResidualSince[arm] = 0;
            recovery.holdResidualError[arm] = 0.0;
            recovery.holdResidualLogAt[arm] = 0;
        }
    }
    // Jam guard for the Ready hold.  Since a missed settle now keeps Ready and
    // lets the hold pull the residual in (see failApplyTension), a mechanically
    // stuck belt would otherwise sit at maxDrivePWM forever: the 5 mm / 1.5 s
    // conflict above cannot see a 3 mm jam (BL 3.398 mm on 2026-11-17 11:15).
    // Only armed in the Ready hold - during tensioning the same duty is a legal
    // preload state, so this must not preempt takeSlackFunc().
    // 2026-11-17 16:32 field verification: an earlier revision tried a bounded
    // axis.stop() unload here.  On a multi-belt jam that unload released the
    // fragile force balance and the sled physically slid +/-5..8 mm, which is
    // far worse than holding firm until an alarm.  The Ready hold therefore
    // NEVER unloads: a detected jam/stall only logs and stops driving.
    if (savedAnchorHoldActive) {
        // 有界固有残差容忍：张紧按 limit_mm=5mm 放行的 1~2mm 几何残差在保持环
        // 里表现为 assist 380 封顶 + PWM -800 + 恒定误差。只有误差 <=2mm、
        // 电流 700~1250 ADC（现场高张力 840~1129，堵转 1300+，无出力 0~34）
        // 且误差在观察窗内没有持续发散时才放行；其余情况一律保留原停机保护。
        // 这是调用侧的过滤，detectMotionStall() 本身（settle 也在用）不动。
        const auto tolerableResidual = [&](int arm) -> bool {
            auto& axis = Maslow.axis[arm];
            const double error = std::fabs(axis.getPositionError());
            const double adc = std::fabs(axis.getMotorCurrent());
            if (!std::isfinite(error) || !std::isfinite(adc)
                || error > MaslowCalibrationHold::holdTolerableResidualMm
                || adc < MaslowCalibrationHold::holdTolerableCurrentMinAdc
                || adc > MaslowCalibrationHold::holdTolerableCurrentMaxAdc) {
                recovery.holdResidualSince[arm] = 0;
                recovery.holdResidualError[arm] = 0.0;
                return false;
            }
            if (recovery.holdResidualSince[arm] == 0) {
                // 0 是"未起窗"标记，绝不存字面 0。
                recovery.holdResidualSince[arm] = now == 0 ? 1 : now;
                recovery.holdResidualError[arm] = error;
            } else {
                // 误差相对本窗基准增长超过 0.30mm = 持续发散，立即撤销容忍；
                // 基准不刷新，让后续帧继续保持"发散"状态直到原保护停机。
                if (error > recovery.holdResidualError[arm]
                               + MaslowCalibrationHold::holdResidualDriftMm) {
                    return false;
                }
                const bool windowElapsed =
                    now - recovery.holdResidualSince[arm]
                    >= MaslowCalibrationHold::holdSaturationWindowMs;
                const bool improved =
                    error < recovery.holdResidualError[arm]
                                - MaslowCalibrationHold::holdResidualDriftMm;
                if (windowElapsed || improved) {
                    recovery.holdResidualSince[arm] = now == 0 ? 1 : now;
                    recovery.holdResidualError[arm] = error;
                }
            }
            if (recovery.holdResidualLogAt[arm] == 0
                || now - recovery.holdResidualLogAt[arm]
                       >= MaslowCalibrationHold::holdResidualLogIntervalMs) {
                recovery.holdResidualLogAt[arm] = now == 0 ? 1 : now;
                const char* labels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
                log_info("HOLD_RESIDUAL_TOLERATED axis=" << labels[arm]
                         << " err_mm=" << axis.getPositionError()
                         << " adc=" << axis.getMotorCurrent()
                         << " pwm=" << axis.getMotorPower()
                         << " | 有界几何残差，保持环不停机；重标定后应 <0.2mm");
            }
            return true;
        };
        unsigned tolerated = 0;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            if (tolerableResidual(arm)) tolerated |= 1u << arm;
        }
        const unsigned stalled = detectMotionStall(now, MaslowCalibrationHold::maxDrivePWM) & ~tolerated;
        if (stalled) {
            logStalledAxes(stalled);
            failApplyTension("position hold stalled at output limit", false, true);
            return false;
        }
        // 2026-11-17 HOLD_TRACE: assist 380/380/380/380 (all at cap), duty
        // -676/-775 with TL/TR errors frozen at 0.894/1.251 mm.  The duty never
        // reached 800, so the guard above could not see it and the belts were
        // still pushing when the next jog hit 1023 and threw ALARM:3.  Catch
        // "near limit + assist capped + error not shrinking" well before that.
        unsigned saturated = 0;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            const double duty = std::fabs(axis.getMotorPower());
            const double error = std::fabs(axis.getPositionError());
            const bool nearLimit = duty >= MaslowCalibrationHold::holdProfile.driveLimitPwm
                                            * MaslowCalibrationHold::holdNearLimitFraction - 1.0;
            const bool assistCapped = axis.getCalibrationHoldAssist()
                                    >= MaslowCalibrationHold::breakawayLimitPwm - 1.0;
            if (nearLimit && assistCapped && error > MaslowCalibrationHold::holdMinErrorMm) {
                if (recovery.holdSaturatedSince[arm] == 0) {
                    // 0 is the "not armed" marker, so never store a literal 0.
                    recovery.holdSaturatedSince[arm] = now == 0 ? 1 : now;
                    recovery.holdSaturatedError[arm] = error;
                } else if (now - recovery.holdSaturatedSince[arm]
                               >= MaslowCalibrationHold::holdSaturationWindowMs
                           && error >= recovery.holdSaturatedError[arm]
                                           - MaslowCalibrationHold::holdProgressMm) {
                    saturated |= 1u << arm;
                }
            } else {
                recovery.holdSaturatedSince[arm] = 0;
                recovery.holdSaturatedError[arm] = 0.0;
            }
        }
        // 同一份容忍判据用于 assist 封顶的饱和停机分支；被容忍的轴不判停机，
        // 但上面的 saturate 计时仍在走，一旦电流/误差越界立刻恢复原保护。
        saturated &= ~tolerated;
        if (saturated) {
            // Keep the same named, field-rich report as MOTION_STALL; this arm
            // never reached 800 PWM, so detectMotionStall() has no anchor for it.
            const char* labels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
            for (int arm = _TL; arm < ARM_COUNT; ++arm) {
                if (!(saturated & (1u << arm))) continue;
                auto& axis = Maslow.axis[arm];
                log_error("HOLD_STALL axis=" << labels[arm] << " pwm=" << axis.getMotorPower()
                          << " adc=" << axis.getMotorCurrent() << " err_mm=" << axis.getPositionError()
                          << " assist=" << axis.getCalibrationHoldAssist() << " pos=" << axis.getPosition()
                          << " target=" << axis.getTarget()
                          << " | assist 380 饱和且误差不衰减，直接停机；卷轴/带路径需检查");
            }
            failApplyTension("position hold saturated without progress", false, true);
            return false;
        }
    }
    if (!conflict) recovery.holdConflict = false;
    else if (!recovery.holdConflict) {
        recovery.holdConflict = true;
        recovery.holdConflictStarted = now;
    } else if (now - recovery.holdConflictStarted >= 1500) {
        failApplyTension("position hold conflict at output limit", false);
        return false;
    }
    return true;
}

bool Calibration::savedAnchorHoldSettled() {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        if (!(std::fabs(axis.getPositionError()) <= MaslowCalibrationStability::maxSettleErrorMm)) return false;
    }
    return true;
}

bool Calibration::keepSettledSavedAnchorHold() {
    if (sys.state() != State::Idle || currentState != READY_TO_CUT || !savedAnchorHoldActive ||
        applyTensionRecovery.motionSettling || applyTensionRecovery.holdConflict ||
        !all_axis_homed() || !allAxisExtended() ||
        !applyTensionFeedbackHealthy(static_cast<uint32_t>(millis())) || !savedAnchorHoldSettled()) return false;

    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(std::fabs(Maslow.axis[arm].getCalibrationHoldVelocity()) <= 1.0)) return false;
    }
    log_info("Apply Tension complete using existing stable Ready hold");
    return true;
}

void Calibration::logSavedAnchorSettling(const char* result, uint32_t now) const {
    const auto& recovery = applyTensionRecovery;
    log_info("MOTION_SETTLE result=" << result
             << " elapsed_ms=" << static_cast<unsigned>(now - recovery.motionSettlingStarted)
             << " longest_in_tolerance_ms=" << static_cast<unsigned>(recovery.longestMotionWithinToleranceMs)
             << " required_ms=100 limit_mm=" << MaslowCalibrationStability::maxSettleErrorMm
             << " outside_mask=" << recovery.motionOutsideToleranceMask
             << " peak_error_mm TL=" << recovery.motionPeakError[_TL] << " TR=" << recovery.motionPeakError[_TR]
             << " BL=" << recovery.motionPeakError[_BL] << " BR=" << recovery.motionPeakError[_BR]
             // 2026-11-17 11:15: "BL=3.398 mm" alone could not tell a jammed belt
             // (full duty, current, no travel) from one that was never driven.
             // Duty, current and net travel per arm (TL/TR/BL/BR) answer that on
             // the same line, so the next failure is diagnosable without waiting
             // for a following emergency stop to reveal the PWM.
             << " pwm=" << Maslow.axis[_TL].getMotorPower() << '/' << Maslow.axis[_TR].getMotorPower() << '/'
             << Maslow.axis[_BL].getMotorPower() << '/' << Maslow.axis[_BR].getMotorPower() << " adc="
             << Maslow.axis[_TL].getMotorCurrent() << '/' << Maslow.axis[_TR].getMotorCurrent() << '/'
             << Maslow.axis[_BL].getMotorCurrent() << '/' << Maslow.axis[_BR].getMotorCurrent() << " travel_mm="
             << (Maslow.axis[_TL].getPosition() - recovery.motionStartLength[_TL]) << '/'
             << (Maslow.axis[_TR].getPosition() - recovery.motionStartLength[_TR]) << '/'
             << (Maslow.axis[_BL].getPosition() - recovery.motionStartLength[_BL]) << '/'
             << (Maslow.axis[_BR].getPosition() - recovery.motionStartLength[_BR]));
}

void Calibration::resetMotionStallTracking() {
    auto& recovery = applyTensionRecovery;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        recovery.motionStallSince[arm]  = 0;
        recovery.motionStallAnchor[arm] = 0.0;
        // The saturation-without-progress detector shares this reset point so a
        // fresh settle/jog never inherits a stale "saturated with no progress" timer.
        recovery.holdSaturatedSince[arm] = 0;
        recovery.holdSaturatedError[arm] = 0.0;
        // 容忍窗口同样按一次新的 jog/settle 重新起算，防止上一次的残差基准
        // 把一个新终点上的真发散误判为正常。
        recovery.holdResidualSince[arm] = 0;
        recovery.holdResidualError[arm] = 0.0;
        recovery.holdResidualLogAt[arm] = 0;
    }
}

// A belt pinned at full duty that has not travelled stallMinMotionMm is jammed,
// not settling slowly.  This is the same test the motion stage has used since
// 2026-11-16 (Maslow::safety_control()), applied to the phases that have no
// safety_control() coverage: the post-jog settle and the Idle Ready hold.  The
// window restarts whenever the belt actually moves, so acceleration and slow
// travel never trip it.
unsigned Calibration::detectMotionStall(uint32_t now, double fullDuty) {
    auto&    recovery = applyTensionRecovery;
    unsigned mask     = 0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        if (std::fabs(axis.getMotorPower()) >= fullDuty - 1.0) {
            if (recovery.motionStallSince[arm] == 0) {
                // 0 is the "not armed" marker, so never store a literal 0.
                recovery.motionStallSince[arm]  = now == 0 ? 1 : now;
                recovery.motionStallAnchor[arm] = axis.getPosition();
            } else if (now - recovery.motionStallSince[arm] >= MaslowCalibrationStability::stallWindowMs
                       && std::fabs(axis.getPosition() - recovery.motionStallAnchor[arm])
                              < MaslowCalibrationStability::stallMinMotionMm) {
                mask |= 1u << arm;
            }
        } else {
            recovery.motionStallSince[arm] = 0;
        }
    }
    return mask;
}

void Calibration::logStalledAxes(unsigned mask) const {
    const char* labels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(mask & (1u << arm))) continue;
        auto& axis = Maslow.axis[arm];
        log_error("MOTION_STALL axis=" << labels[arm] << " pwm=" << axis.getMotorPower() << " adc=" << axis.getMotorCurrent()
                  << " moved_mm=" << (axis.getPosition() - applyTensionRecovery.motionStallAnchor[arm])
                  << " in " << MaslowCalibrationStability::stallWindowMs << "ms pos=" << axis.getPosition()
                  << " target=" << axis.getTarget()
                  << " | 满输出不转 = 卷轴叠层/脱槽/带路径卡死，不是落定精度问题；已停止输出");
    }
}

// The timeout counterpart: these arms missed the gate but were not necessarily
// pinned at full duty, so report the duty, current and net travel of the whole
// settle attempt instead of a stall window.
void Calibration::logUnsettledAxes(unsigned mask) const {
    const char* labels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(mask & (1u << arm))) continue;
        auto& axis = Maslow.axis[arm];
        log_warn("MOTION_UNSETTLED axis=" << labels[arm] << " error_mm=" << axis.getPositionError()
                  << " pwm=" << axis.getMotorPower() << " adc=" << axis.getMotorCurrent()
                  << " moved_mm=" << (axis.getPosition() - applyTensionRecovery.motionStartLength[arm])
                  << " pos=" << axis.getPosition() << " target=" << axis.getTarget()
                  << " | 满输出+有电流+几乎不动=卡死；无输出/无电流=控制器没出力");
    }
}

void Calibration::logSavedAnchorSampling(const char* result) const {
    const auto& recovery = applyTensionRecovery;
    log_info("RESTORE_SAMPLE result=" << result << " snapshots=" << recovery.snapshots
             << " position_error_mask=" << recovery.samplePositionMask << " pwm_limit_mask=" << recovery.samplePwmMask
             << " span_reset_mask=" << recovery.sampleDiagnostics.spanResetMask
             << " gap_resets=" << recovery.sampleDiagnostics.observationGapResets
             << " masks=TL1,TR2,BL4,BR8");
}

bool Calibration::beginSavedAnchorMotionSettling() {
    if (!savedAnchorHoldActive || currentState != READY_TO_CUT) return false;

    auto& recovery = applyTensionRecovery;
    recovery.holdConflict = false;
    recovery.motionSettling = true;
    recovery.motionWithinTolerance = false;
    recovery.longestMotionWithinToleranceMs = 0;
    recovery.motionOutsideToleranceMask = 0;
    std::fill_n(recovery.motionPeakError, ARM_COUNT, 0.0);
    recovery.motionSettlingStarted = static_cast<uint32_t>(millis());
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        recovery.motionStartLength[arm] = Maslow.axis[arm].getPosition();
        // A fresh controller per attempt: a jog that lands on the same targets as
        // the previous attempt would otherwise resume a stale velocity estimate.
        Maslow.axis[arm].resetSettleHold();
    }
    resetMotionStallTracking();
    return true;
}

bool Calibration::maintainSavedAnchorHold() {
    if (!savedAnchorHoldActive || currentState != READY_TO_CUT) return false;
    const uint32_t now = static_cast<uint32_t>(millis());
    if (!applyTensionFeedbackHealthy(now)) return failApplyTension("encoder feedback lost while holding Ready position", true);

    auto& recovery = applyTensionRecovery;
    if (recovery.motionSettling) {
        const bool withinTolerance = savedAnchorHoldSettled();
        if (withinTolerance && !recovery.motionWithinTolerance) recovery.motionWithinToleranceSince = now;
        recovery.motionWithinTolerance = withinTolerance;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            const double error = Maslow.axis[arm].getPositionError();
            if (std::fabs(error) > std::fabs(recovery.motionPeakError[arm])) recovery.motionPeakError[arm] = error;
            if (!(std::fabs(error) <= MaslowCalibrationStability::maxSettleErrorMm))
                recovery.motionOutsideToleranceMask |= 1u << arm;
        }
        if (withinTolerance) {
            recovery.longestMotionWithinToleranceMs = std::max(recovery.longestMotionWithinToleranceMs,
                                                               now - recovery.motionWithinToleranceSince);
        }

        if (withinTolerance && now - recovery.motionWithinToleranceSince >= 100) {
            recovery.motionSettling = false;
            settleFailureStreak    = 0;
            holdTraceStart         = now;
            holdTraceNext          = now + 250;
            holdTraceSamples       = 12;
            resetMotionStallTracking();
            Maslow.saveZPos();
            Maslow.saveBeltPositions();
            logSavedAnchorSettling("settled", now);
        } else if (now - recovery.motionSettlingStarted >= MaslowCalibrationStability::motionSettleTimeoutMs) {
            logUnsettledAxes(recovery.motionOutsideToleranceMask);
            return failApplyTension("motion endpoint did not settle", false);
        } else {
            // Drive the final planned belt targets with the breakaway-assist
            // settle profile, then check for a jam with the duty that was just
            // commanded.  2026-11-17 11:16: TL sat at -1023 PWM / 1062 ADC and
            // moved 0.032 mm in 600 ms; under the old pure-P loop that burned
            // current for the full 4 s timeout and was reported as a generic
            // "did not settle".  Stop the output as soon as the jam is provable.
            if (!Maslow.recomputeSavedAnchorSettle())
                return failApplyTension("settle drive unavailable (stale encoder feedback)", false);
            const unsigned stalled = detectMotionStall(now, MaslowCalibrationHold::settleProfile.driveLimitPwm);
            if (stalled) {
                logStalledAxes(stalled);
                return failApplyTension("motion stalled at full output", false, true);
            }
            return true;
        }
    }

    if (!updateApplyTensionHold(now)) return false;

    // Stick-slip jitter cannot be tuned from a single peak number: a periodic
    // limit cycle and a one-off residual sag look identical in MOTION_SETTLE.
    // Print 12 samples at 4 Hz right after the handoff (TL/TR/BL/BR order) so
    // the waveform can be read straight off the console.
    if (holdTraceSamples > 0 && now >= holdTraceNext) {
        --holdTraceSamples;
        holdTraceNext = now + 250;
        log_info("HOLD_TRACE ms=" << static_cast<unsigned>(now - holdTraceStart) << " err="
                 << Maslow.axis[_TL].getPositionError() << '/' << Maslow.axis[_TR].getPositionError() << '/'
                 << Maslow.axis[_BL].getPositionError() << '/' << Maslow.axis[_BR].getPositionError() << " pwm="
                 << Maslow.axis[_TL].getMotorPower() << '/' << Maslow.axis[_TR].getMotorPower() << '/'
                 << Maslow.axis[_BL].getMotorPower() << '/' << Maslow.axis[_BR].getMotorPower() << " assist="
                 << Maslow.axis[_TL].getCalibrationHoldAssist() << '/' << Maslow.axis[_TR].getCalibrationHoldAssist() << '/'
                 << Maslow.axis[_BL].getCalibrationHoldAssist() << '/' << Maslow.axis[_BR].getCalibrationHoldAssist());
    }
    return true;
}

bool Calibration::takeSlackFunc() {
    auto& recovery = applyTensionRecovery;
    const uint32_t now = static_cast<uint32_t>(millis());
    if (!recovery.active) return failApplyTension("no active recovery", false);
    if (!applyTensionFeedbackHealthy(now)) return failApplyTension("stale, failed or discontinuous encoder feedback", true);
    if (now - recovery.started >= 60000) return failApplyTension("60-second recovery limit", false);

    float raw[ARM_COUNT];
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        raw[arm] = Maslow.axis[arm].getPosition();
        if (applyTensionAllowLimiting && recovery.startLength[arm] - raw[arm] > applyTensionBeltRetractionLimitMm) {
            const double amount = recovery.startLength[arm] - raw[arm];
            const bool stopped = failApplyTension("belt retraction limit exceeded", false);
            log_warn("RESTORE retraction arm=" << arm << " retracted_mm=" << amount
                     << " limit_mm=" << applyTensionBeltRetractionLimitMm);
            return stopped;
        }
    }

    if (!recovery.sampling && now - recovery.started >= 30000)
        return failApplyTension("preload exceeded 30 seconds", false);
    if (recovery.sampling && now - recovery.samplingStarted >= 12000)
        return failApplyTension("no repeatable held samples within 12 seconds", false);
    if (now - recovery.lastDiagnostic >= 1000) {
        recovery.lastDiagnostic = now;
        log_debug("RESTORE phase=" << (recovery.sampling ? "sample" : "preload")
                 << " elapsed_ms=" << now - recovery.started << " snapshots=" << recovery.snapshots
                 << " TL=" << raw[_TL] << " TR=" << raw[_TR] << " BL=" << raw[_BL] << " BR=" << raw[_BR]);
        if (!recovery.sampling) {
            log_debug("RESTORE preload_adc TL=" << Maslow.axis[_TL].getMotorCurrent() << " TR=" << Maslow.axis[_TR].getMotorCurrent()
                     << " BL=" << Maslow.axis[_BL].getMotorCurrent() << " BR=" << Maslow.axis[_BR].getMotorCurrent()
                     << " inward_pwm TL=" << -Maslow.axis[_TL].getMotorPower() << " TR=" << -Maslow.axis[_TR].getMotorPower()
                     << " BL=" << -Maslow.axis[_BL].getMotorPower() << " BR=" << -Maslow.axis[_BR].getMotorPower());
        }
    }
    if (!recovery.sampling) {
        const uint32_t elapsed = now - recovery.lastPreloadUpdate;
        if (elapsed < 10) return false;
        recovery.lastPreloadUpdate = now;
        const double seconds = std::min(elapsed, uint32_t(50)) / 1000.0;
        const double threshold = retractCurrentThreshold;

        double current[ARM_COUNT], speed[ARM_COUNT];
        bool allLoaded = true, anyLoaded = false, allResponding = true;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            current[arm] = axis.getMotorCurrent();
            speed[arm] = axis.getBeltSpeed();
            if (!std::isfinite(current[arm]) || current[arm] < 0 || !std::isfinite(speed[arm]))
                return failApplyTension("invalid preload current or speed", false);

            const double inwardPwm = -axis.getMotorPower();
            if (recovery.preload[arm].unresponsive(now, inwardPwm, current[arm], raw[arm])) {
                const char* labels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
                const bool stopped = failApplyTension("no belt response at high inward output", false);
                log_warn("RESTORE_NO_RESPONSE belt=" << labels[arm] << " inward_pwm=" << inwardPwm
                         << " adc=" << current[arm] << " length_mm=" << raw[arm] << " speed_mm_s=" << speed[arm]
                         << " window_ms=" << static_cast<unsigned>(MaslowSavedAnchorRecovery::preloadNoResponseMs));
                return stopped;
            }

            const bool loaded = recovery.preload[arm].duty > 0
                && MaslowSavedAnchorRecovery::PreloadDrive::loaded(current[arm], speed[arm], threshold);
            recovery.preloadResponding[arm] = recovery.preloadResponding[arm] || loaded || speed[arm] <= -2.0;
            allResponding = allResponding && recovery.preloadResponding[arm];
            allLoaded = allLoaded && loaded;
            anyLoaded = anyLoaded || loaded;
        }

        const double speedLimit = allResponding && !anyLoaded ? MaslowSavedAnchorRecovery::preloadSpeedMmPerSecond
                                                             : MaslowSavedAnchorRecovery::preloadCreepMmPerSecond;
        if (!recovery.stability.update(now, raw, allLoaded)) {
            for (int arm = _TL; arm < ARM_COUNT; ++arm) {
                Maslow.axis[arm].driveIn(recovery.preload[arm].update(seconds, current[arm], speed[arm], threshold, speedLimit));
            }
            return false;
        }

        // All four belts have carried load at the same stable sled pose.
        // Capture one encoder batch, then validate a second stable window under position hold.
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            axis.setTarget(raw[arm]);
            axis.resetPID();
        }
        recovery.stability.reset();
        recovery.sampling = true;
        recovery.samplingStarted = now;
        log_info("RESTORE phase=sample all four loaded references captured together"
                 << " current_adc TL=" << current[_TL] << " TR=" << current[_TR]
                 << " BL=" << current[_BL] << " BR=" << current[_BR]);
        return false;
    }

    if (!updateApplyTensionHold(now)) return true;
    bool held = true;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        const bool positionOk = std::fabs(raw[arm] - axis.getTarget()) <= MaslowCalibrationStability::maxPositionErrorMm;
        const bool pwmOk = std::fabs(axis.getMotorPower()) < MaslowCalibrationHold::maxDrivePWM - 1.0;
        if (!positionOk) recovery.samplePositionMask |= 1u << arm;
        if (!pwmOk) recovery.samplePwmMask |= 1u << arm;
        held = held && positionOk && pwmOk;
    }
    if (!recovery.stability.update(now, raw, held, &recovery.sampleDiagnostics)) return false;
    recovery.stability.reset();
    if (recovery.snapshots >= 2) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm) recovery.retained[recovery.snapshots - 2][arm] = raw[arm];
    }
    if (++recovery.snapshots < 6) return false;
    const auto repeatability = MaslowCalibrationSamples::evaluate(recovery.retained);
    if (repeatability.span > MaslowSavedAnchorRecovery::repeatabilityLimitMm) {
        if (++recovery.replacements > 4) return failApplyTension("held samples exceeded 1 mm repeatability limit", false);
        MaslowCalibrationSamples::slide(recovery.retained);
        recovery.snapshots = 5;
        log_debug("RESTORE held sample rejected span_mm=" << repeatability.span);
        return false;
    }

    auto kinematics = getKinematics();
    if (!kinematics) return failApplyTension("saved geometry unavailable", false);
    const float z = get_mpos()[Z_AXIS];
    // The production forward model handles material thickness and fixedZ once.
    const auto predict = [kinematics, z](int arm, double x, double y) {
        return kinematics->compute(arm, x * Maslow.scaleX, y * Maslow.scaleY, z);
    };
    double mean[ARM_COUNT] = {};
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        for (int sample = 0; sample < 4; ++sample) mean[arm] += recovery.retained[sample][arm] * 0.25;
    }
    const auto fit = MaslowSavedAnchorRecovery::fitPosition(mean, predict, []() { serviceCalibrationWatchdogs(false); });
    double latestMax = 0;
    if (fit.converged) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm)
            latestMax = std::max(latestMax, std::fabs(raw[arm] - predict(arm, fit.x, fit.y)));
    }
    log_info("RESTORE fit converged=" << fit.converged << " x=" << fit.x << " y=" << fit.y
             << " rms_mm=" << fit.rms << " max_mm=" << fit.maxResidual << " latest_max_mm=" << latestMax
             << " repeatability_mm=" << repeatability.span << " limit_mm=" << applyTensionMaxResidualMm);
    if (!fit.converged) return failApplyTension("four-belt position fit did not converge", false);
    if (!fit.acceptable(applyTensionMaxResidualMm) || latestMax >= applyTensionMaxResidualMm)
        return failApplyTension("four-belt geometry residual exceeded recovery limit", false);
    if (std::fabs(fit.x - Maslow.workAreaCenterOffsetX) > Maslow.workAreaX * 0.5
        || std::fabs(fit.y - Maslow.workAreaCenterOffsetY) > Maslow.workAreaY * 0.5)
        return failApplyTension("recovered position is outside the configured work area", false);

    // Synchronize the planner with the settled encoder readings on entry to Ready.
    for (int arm = _TL; arm < ARM_COUNT; ++arm) Maslow.axis[arm].setTarget(raw[arm]);
    recovery.active = false;
    if (!requestStateChange(READY_TO_CUT)) return failApplyTension("Ready transition rejected", false);
    savedAnchorHoldActive = true;
    serviceCalibrationWatchdogs(false);
    logSavedAnchorSampling("accepted");
    log_info("张紧完成 | 已定位，耗时 " << static_cast<uint32_t>(millis() - recovery.started) << " ms");
    return true;
}

/*
*Computes the current xy cordinates of the sled based on the lengths of the upper two belts
*/
bool Calibration::computeXYfromLengths(double TL, double TR, float& x, float& y) {
    auto kinematics = getKinematics();
    if (!kinematics)
        return false;

    if (!std::isfinite(TL) || !std::isfinite(TR) || TL <= 0 || TR <= 0) return false;
    double tlLength = TL;
    double trLength = TR;

    //Find the intersection of the two circles centered at tlX, tlY and trX, trY with radii tlLength and trLength
    double tlX = kinematics->getTlX();
    double tlY = kinematics->getTlY();
    double trX = kinematics->getTrX();
    double trY = kinematics->getTrY();

    double d = sqrt((tlX - trX) * (tlX - trX) + (tlY - trY) * (tlY - trY));
    if (!std::isfinite(d) || d < 1e-6 || d > tlLength + trLength || d < abs(tlLength - trLength)) {
        log_info("Unable to determine machine position");
        return false;
    }

    double a    = (tlLength * tlLength - trLength * trLength + d * d) / (2 * d);
    const double hSquared = tlLength * tlLength - a * a;
    if (hSquared < -1e-6) return false;
    double h    = sqrt(std::max(0.0, hSquared));
    double x0   = tlX + a * (trX - tlX) / d;
    double y0   = tlY + a * (trY - tlY) / d;
    double rawX = x0 + h * (trY - tlY) / d;
    double rawY = y0 - h * (trX - tlX) / d;

    // Adjust to the centered coordinates
    x = rawX - kinematics->getCenterX();
    y = rawY - kinematics->getCenterY();

    return std::isfinite(x) && std::isfinite(y);
}

/**
 * Takes one measurement and returns true when it's done. The result is stored in the passed array.
 * Each measurement is the raw belt length processed into XY plane coordinates.
 * 
 * The function handles two orientations: VERTICAL and HORIZONTAL.
 * 
 * In VERTICAL orientation:
 * - Pulls two bottom belts tight one after another based on the x-coordinate.
 * - Takes a measurement once both belts are tight and stores it in the calibration data array.
 * 
 * In HORIZONTAL orientation:
 * - For the first waypoint (waypoint == 0), pulls all 4 belts tight to ensure proper initial tension
 * - For subsequent waypoints, pulls belts tight based on the direction of the last move.
 * - Takes a measurement once both belts are tight and stores it in the calibration data array.
 * 
 * @param result The array to store the measurement result.
 * @param dir The direction of the last move (UP, DOWN, LEFT, RIGHT). This is used to decide which belts to tighten first
 * @param run The measurement run number at current waypoint (0-3, with first 2 discarded).
 * @param current The current threshold for pulling belts tight.
 * @param waypoint The waypoint number being measured (0 = first waypoint).
 * @return True when the measurement is done, false otherwise.
 */
// One preload per bootstrap waypoint. Repeated snapshots keep the same references;
// they do not repeatedly pull all four belts and move the reference position.
void Calibration::resetHorizontalSampling() {
    horizontalSampling = HorizontalSamplingState{};
    for (int arm = _TL; arm < ARM_COUNT; ++arm) horizontalTight[arm] = false;
    horizontalInitialTensionComplete = false;
    horizontalHoldConflictStart = 0;
}

bool Calibration::failHorizontalSampling(const char* reason, unsigned affectedBelts, bool holding) {
    struct BeltReading {
        double length, target, pwm, current;
        unsigned readFailures, largeSteps;
        uint32_t driveLossEvents;
    } readings[ARM_COUNT] = {};
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(affectedBelts & (1U << arm))) continue;
        auto& belt = Maslow.axis[arm];
        readings[arm] = { belt.getPosition(), belt.getTarget(), belt.getMotorPower(), belt.getMotorCurrent(),
                          static_cast<unsigned>(belt.getEncoderReadFailures() - diagnosticEncoderBaseline[arm]),
                          static_cast<unsigned>(belt.getEncoderLargeSteps()), belt.getDriveLossEvents() };
    }
    Maslow.stopMotors();
    const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
    if (!affectedBelts) {
        log_error("校准停止 | 第 " << horizontalSampling.point + 1 << " 点 | " << reason << " | Horizontal bootstrap measurement stopped");
    }
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(affectedBelts & (1U << arm))) continue;
        const auto& reading = readings[arm];
        if (holding) {
            log_error("校准停止 | 第 " << horizontalSampling.point + 1 << " 点 | " << reason
                      << " | " << labels[arm] << " 实测 " << reading.length << " / 目标 " << reading.target
                      << " mm，偏差 " << reading.length - reading.target << " mm，PWM " << reading.pwm
                      << "，电流 " << reading.current << " ADC，读取失败 " << reading.readFailures
                      << "，编码器跳变累计 " << reading.largeSteps << "，驱动失灵累计 " << reading.driveLossEvents
                      << " | Horizontal bootstrap measurement stopped");
        } else {
            log_error("校准停止 | 第 " << horizontalSampling.point + 1 << " 点 | " << reason
                      << " | " << labels[arm] << " 带长 " << reading.length << " mm，PWM " << reading.pwm
                      << "，电流 " << reading.current << " ADC，读取失败 " << reading.readFailures
                      << "，编码器跳变累计 " << reading.largeSteps << "，驱动失灵累计 " << reading.driveLossEvents
                      << " | Horizontal bootstrap measurement stopped");
        }
    }
    resetHorizontalSampling();
    // Do not let the normal EXTENDEDOUT failure transition persist a questionable
    // reference. The acquisition wrapper exits to UNKNOWN for this new policy.
    horizontalSamplingReferenceInvalid = true;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) axis_homed[arm] = false;
    horizontalMeasurementFault = true;
    return false;
}

bool Calibration::takeStableHorizontalMeasurement(float result[4], int current, int point) {
    const auto& profile = calibrationBootstrap17 ? MaslowCalibrationHold::bootstrapSampleProfile : MaslowCalibrationHold::holdProfile;
    // A belt that has just judged itself tight must keep holding that duty.  The
    // former `!calibrationBootstrap17` gate released it to 0 PWM instead, and
    // because pull_tight() then restarted its 20 s take-up ramp from PWM 1, every
    // belt that finished early went limp while the last belt kept taking up.  On
    // 2026-11-20 that dragged the sled ~136 mm during the point-8 initial
    // tensioning: the next segment opened with belt offsets of
    // +110/+61/-24/-102 mm against the geometry, and TR could never track.
    // Holding also removes the re-ramp by itself, so a "skip already tight arms"
    // guard is unnecessary here.
    constexpr bool holdAfterTight = true;
    const unsigned long now = millis();
    const uint16_t rampMs = calibrationBootstrap17 ? takeUpRampMs : 0;
    constexpr unsigned long tensionTimeoutMs = 30000;
    constexpr unsigned long settlingTimeoutMs = 8000;
    if (horizontalSampling.point != point) {
        resetHorizontalSampling();
        horizontalSampling.point = point;
        horizontalSampling.firstBottom = Maslow.x < 0 ? _BL : _BR;
        horizontalSampling.phaseStarted = now;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            Maslow.axis[arm].stop();
            Maslow.axis[arm].reset();
            Maslow.axis[arm].resetPID();
        }
    }
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!std::isfinite(Maslow.axis[arm].getPosition()))
            return failHorizontalSampling("编码器带长读数无效", 1U << arm);
    }

    if (!horizontalInitialTensionComplete) {
        diagnosticStage("horizontal_initial_tighten");
        if (now - horizontalSampling.phaseStarted >= tensionTimeoutMs) {
            unsigned pending = 0;
            for (int arm = _TL; arm < ARM_COUNT; ++arm)
                if (!horizontalTight[arm]) pending |= 1U << arm;
            return failHorizontalSampling("初次拉紧超过 30 秒", pending);
        }
        // Preserve the existing preload behavior while other axes finish. This
        // phase runs only once per waypoint, including across acquisition retries.
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& belt = Maslow.axis[arm];
            // Checked before the next pull so a jam never gets one more frame of
            // force.  pull_tight() has already suppressed its own output.
            if (belt.tightFault()) {
                const bool noDrive = belt.tightOutcome() == MotorUnit::TIGHT_NO_DRIVE;
                return failHorizontalSampling(noDrive ? "初次拉紧时驱动无电流输出（已停止加力）"
                                                      : "初次拉紧时带长不变化（堵转，已停止加力）",
                                              1U << arm);
            }
            if (belt.pull_tight(current, holdAfterTight, rampMs)) horizontalTight[arm] = true;
        }
        diagnosticTightMask = (horizontalTight[_TL] ? 1U : 0U) | (horizontalTight[_TR] ? 2U : 0U)
                           | (horizontalTight[_BL] ? 4U : 0U) | (horizontalTight[_BR] ? 8U : 0U);
        if (diagnosticTightMask != 15U) return false;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            Maslow.axis[arm].stop();
            Maslow.axis[arm].reset();
            Maslow.axis[arm].resetPID();
            horizontalSampling.readFailures[arm] = Maslow.axis[arm].getEncoderReadFailures();
            horizontalSampling.largeSteps[arm] = Maslow.axis[arm].getEncoderLargeSteps();
        }
        Maslow.axis[_TL].setTarget(Maslow.axis[_TL].getPosition());
        Maslow.axis[_TR].setTarget(Maslow.axis[_TR].getPosition());
        horizontalTight[_BL] = horizontalTight[_BR] = false;
        horizontalInitialTensionComplete = true;
        horizontalSampling.phaseStarted = now;
        log_debug("CALDIAG hold_policy kp=" << MaslowCalibrationHold::proportionalGain
                 << " kd=" << MaslowCalibrationHold::velocityDamping
                 << " effective_pwm_limit=" << profile.driveLimitPwm
                 << " pwm_slew_per_s=" << MaslowCalibrationHold::maxSlewPWMPerSecond);
        log_debug("CALDIAG fixed_reference wp=" << point << " TL=" << Maslow.axis[_TL].getTarget()
                 << " TR=" << Maslow.axis[_TR].getTarget());
        return false;
    }

    // Once reference positions are fixed, a discontinuity cannot be repaired by
    // waiting for the wrong cumulative value to look stable. Stop before PID uses it.
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (Maslow.axis[arm].getEncoderReadFailures() != horizontalSampling.readFailures[arm]
            || Maslow.axis[arm].getEncoderLargeSteps() != horizontalSampling.largeSteps[arm]) {
            return failHorizontalSampling("保位基准建立后出现编码器读取失败或跳变", 1U << arm);
        }
    }

    if (!horizontalSampling.holdingSamples) {
        diagnosticStage("horizontal_tension_fixed_reference");
        if (static_cast<unsigned long>(now - horizontalSampling.phaseStarted) >= tensionTimeoutMs) {
            const unsigned pending = (horizontalTight[_BL] ? 0U : 1U << _BL)
                                   | (horizontalTight[_BR] ? 0U : 1U << _BR);
            return failHorizontalSampling("下方皮带拉紧超过 30 秒", pending);
        }
        for (int arm = _TL; arm <= _TR; ++arm) {
            if (!Maslow.axis[arm].recomputeCalibrationHold(profile))
                return failHorizontalSampling("保位编码器数据过期或无效", 1U << arm, true);
        }
        // Keep a completed bottom belt at its captured position while the other
        // belt tightens. Previously it was left without active position control.
        for (int arm = _BL; arm <= _BR; ++arm) {
            if (horizontalTight[arm] && !Maslow.axis[arm].recomputeCalibrationHold(profile))
                return failHorizontalSampling("保位编码器数据过期或无效", 1U << arm, true);
        }
        const int first = horizontalSampling.firstBottom;
        const int second = first == _BL ? _BR : _BL;
        const int pulling = !horizontalTight[first] ? first : second;
        if (!horizontalTight[pulling] && Maslow.axis[pulling].pull_tight(current, holdAfterTight, rampMs)) {
            horizontalTight[pulling] = true;
            // Each sequential bootstrap pull gets its own timeout.
            if (calibrationBootstrap17 && pulling == first) horizontalSampling.phaseStarted = now;
            Maslow.axis[pulling].setTarget(Maslow.axis[pulling].getPosition());
            Maslow.axis[pulling].resetPID();
        }
        diagnosticTightMask = 3U | (horizontalTight[_BL] ? 4U : 0U) | (horizontalTight[_BR] ? 8U : 0U);
        if (horizontalTight[_BL] && horizontalTight[_BR]) {
            horizontalSampling.holdingSamples = true;
            horizontalSampling.phaseStarted = now;
            horizontalSampling.stability.reset();
        }
    } else {
        diagnosticStage("horizontal_settle_fixed_reference");
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            if (!Maslow.axis[arm].recomputeCalibrationHold(profile))
                return failHorizontalSampling("保位编码器数据过期或无效", 1U << arm, true);
        }
        diagnosticTightMask = 15U;
        // Separates "cannot move at all" from "did not finish settling".  The
        // breakaway assist runs to its cap only when the axis is off target and
        // stationary, so time spent there means no duty this loop may use can
        // produce motion: a jam or an over-tensioned belt, not a slow settle.
        unsigned holdStuck = 0;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            if (Maslow.axis[arm].getCalibrationHoldStuckMs() >= MaslowCalibrationHold::breakawayStuckLimitMs)
                holdStuck |= 1U << arm;
        }
        if (holdStuck) return failHorizontalSampling("保位加力到上限仍无位移（疑似卡滞或过紧）", holdStuck, true);
    }

    unsigned holdConflict = 0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if ((arm == _TL || arm == _TR || horizontalTight[arm])
            && std::fabs(Maslow.axis[arm].getPosition() - Maslow.axis[arm].getTarget()) > 25.0
            && std::fabs(Maslow.axis[arm].getMotorPower()) >= profile.driveLimitPwm - 1.0)
            holdConflict |= 1U << arm;
    }
    if (holdConflict) {
        if (horizontalHoldConflictStart == 0) horizontalHoldConflictStart = now;
        else if (static_cast<unsigned long>(now - horizontalHoldConflictStart) >= 1500)
            return failHorizontalSampling("保位偏差超过 25 mm 且持续满输出", holdConflict, true);
    } else {
        horizontalHoldConflictStart = 0;
    }
    if (!horizontalSampling.holdingSamples) return false;
    if (static_cast<unsigned long>(now - horizontalSampling.phaseStarted) >= settlingTimeoutMs) {
        // Explain WHY the window never closed, not just who is off target now.
        // The held flag also fails on full pwm (>=1000), so an arm can block
        // sampling even when the reported position is within tolerance.
        unsigned errMask = 0, fullPwmMask = 0, driveLossMask = 0;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& belt = Maslow.axis[arm];
            if (std::fabs(belt.getPosition() - belt.getTarget()) > MaslowCalibrationStability::maxWaypointPositionErrorMm)
                errMask |= 1U << arm;
            if (std::fabs(belt.getMotorPower()) >= profile.driveLimitPwm - 1.0) fullPwmMask |= 1U << arm;
            if (belt.getDriveLossEvents() > 0) driveLossMask |= 1U << arm;
        }
        log_error("校准停止 | 第 " << horizontalSampling.point + 1
                  << " 点 | 8 秒稳定窗口诊断 | 偏差超" << MaslowCalibrationStability::maxWaypointPositionErrorMm
                  << "mm掩码=" << errMask << " 满输出掩码=" << fullPwmMask
                  << " 跨度复位掩码=" << horizontalSampling.stabilityDiagnostics.spanResetMask
                  << " 观测间隙复位=" << horizontalSampling.stabilityDiagnostics.observationGapResets
                  << " 次 | 驱动失灵累计掩码=" << driveLossMask
                  << " | 掩码位: TL=1 TR=2 BL=4 BR=8");
        // Print the per-arm detail line for every arm, not only off-target ones:
        // a drifting or fully-driven arm can be back inside tolerance at the
        // timeout instant and would otherwise leave no evidence.
        return failHorizontalSampling("8 秒内未能稳定采样", 15U, true);
    }

    float position[ARM_COUNT];
    bool held = true;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        position[arm] = Maslow.axis[arm].getPosition();
        held = held && std::fabs(position[arm] - Maslow.axis[arm].getTarget())
                           <= MaslowCalibrationStability::maxWaypointPositionErrorMm
                    && std::fabs(Maslow.axis[arm].getMotorPower()) < 1000.0;
    }
    if (!horizontalSampling.stability.update(static_cast<uint32_t>(now), position, held,
                                             &horizontalSampling.stabilityDiagnostics)) return false;
    auto kinematics = getKinematics();
    if (!kinematics) return failHorizontalSampling("采样时无法读取运动学配置");
    const float z = get_mpos()[2];
    const float zOffset[ARM_COUNT] = { kinematics->getTlZ(), kinematics->getTrZ(),
                                      kinematics->getBlZ(), kinematics->getBrZ() };
    for (int arm = _TL; arm < ARM_COUNT; ++arm)
        result[arm] = measurementToXYPlane(position[arm], z + zOffset[arm]);
    log_debug("CALDIAG measurement wp=" << point << " run=" << diagnosticRun
             << " TL=" << result[_TL] << " TR=" << result[_TR]
             << " BL=" << result[_BL] << " BR=" << result[_BR]);
    // Each of the six acquisitions needs its own continuously observed window.
    // All motor targets and the preload state survive warm-ups and rolling retries.
    horizontalSampling.stability.reset();
    horizontalSampling.phaseStarted = now;
    return true;
}

bool Calibration::take_measurement(float result[4], int dir, int run, int current, int waypoint) {
    serviceCalibrationWatchdogs(false);
    // A latched tensioning fault means at least one belt cannot follow.  Abort
    // before issuing any more force; pull_tight() already cut its own output.
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& belt = Maslow.axis[arm];
        if (!belt.tightFault()) continue;
        const bool noDrive = belt.tightOutcome() == MotorUnit::TIGHT_NO_DRIVE;
        if (orientation == HORIZONTAL) {
            return failHorizontalSampling(noDrive ? "拉紧时驱动无电流输出（已停止加力）"
                                                  : "拉紧时带长不变化（堵转，已停止加力）",
                                          1U << arm);
        }
        const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
        log_error("拉紧异常 | " << (noDrive ? "驱动无电流输出" : "带长不变化（堵转）") << " | " << labels[arm]
                                << " | 已停止加力，请检查该轴机械与供电");
        return false;
    }
    diagnosticRun = run;
    diagnosticCurrentThreshold = current;
    // Apply Tension and vertical/grid measurements retain their existing policy.
    if (orientation == HORIZONTAL && calibrationInProgress && calibrationBootstrap17) {
        return takeStableHorizontalMeasurement(result, current, waypoint);
    }
    if (orientation == VERTICAL || waypoint > 5) diagnosticStage("measure");

    //Shouldn't this be handled with the same code as below but with the direction set to UP?
    if (orientation == VERTICAL) {
        //first we pull two bottom belts tight one after another, if x<0 we pull left belt first, if x>0 we pull right belt first
        bool& BL_tight = measurementState.bottomLeftTight;
        bool& BR_tight = measurementState.bottomRightTight;
        Maslow.axis[_TL].recomputePID();
        Maslow.axis[_TR].recomputePID();

        // For the first six measurement points (waypoints 0-5), pull belts sequentially
        // After that, pull belts simultaneously for speed
        if (waypoint <= 5) {
            //On the left side of the sheet we want to pull the left belt tight first
            if (Maslow.x < 0) {
                if (!BL_tight) {
                    if (Maslow.axis[_BL].pull_tight(current)) {
                        BL_tight = true;
                        //log_info("Pulled BL tight");
                    }
                    return false;
                }
                if (!BR_tight) {
                    if (Maslow.axis[_BR].pull_tight(current)) {
                        BR_tight = true;
                        //log_info("Pulled BR tight");
                    }
                    return false;
                }
            }

            //On the right side of the sheet we want to pull the right belt tight first
            else {
                if (!BR_tight) {
                    if (Maslow.axis[_BR].pull_tight(current)) {
                        BR_tight = true;
                        //log_info("Pulled BR tight");
                    }
                    return false;
                }
                if (!BL_tight) {
                    if (Maslow.axis[_BL].pull_tight(current)) {
                        BL_tight = true;
                        //log_info("Pulled BL tight");
                    }
                    return false;
                }
            }
        }
        // For subsequent waypoints (6+), pull both belts simultaneously
        else {
            if (Maslow.axis[_BL].pull_tight(current)) {
                BL_tight = true;
            }
            if (Maslow.axis[_BR].pull_tight(current)) {
                BR_tight = true;
            }
        }

        //once both belts are pulled, take a measurement
        if (BR_tight && BL_tight) {
            auto kinematics = getKinematics();
            if (!kinematics)
                return false;

            // Get current Z position to accurately convert measurements to XY plane
            float* mpos     = get_mpos();
            float  currentZ = mpos[2];

            // Compute total vertical distances from each anchor to router (including current Z position)
            float tlTotalZ = (currentZ + kinematics->getTlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
            float trTotalZ = (currentZ + kinematics->getTrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
            float blTotalZ = (currentZ + kinematics->getBlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
            float brTotalZ = (currentZ + kinematics->getBrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());

            //take measurement and record it to the calibration data array.
            result[0] = measurementToXYPlane(Maslow.axis[_TL].getPosition(), tlTotalZ);
            result[1] = measurementToXYPlane(Maslow.axis[_TR].getPosition(), trTotalZ);
            result[2] = measurementToXYPlane(Maslow.axis[_BL].getPosition(), blTotalZ);
            result[3] = measurementToXYPlane(Maslow.axis[_BR].getPosition(), brTotalZ);
            BR_tight  = false;
            BL_tight  = false;
            return true;
        }
        return false;
    }
    // in HoRIZONTAL orientation we pull on the belts depending on the direction of the last move. This is important because the other two belts are likely slack
    else if (orientation == HORIZONTAL) {
        // For the first six waypoints (waypoints 0-5), use sequential pulling to handle slack belts properly
        if (waypoint <= 5) {
            bool* tight                     = horizontalTight;
            bool& initial_tension_complete = horizontalInitialTensionComplete;

            // Phase 1: Pull all four belts tight simultaneously to eliminate slack
            if (!initial_tension_complete) {
                diagnosticStage("horizontal_initial_tighten");
                // Keep calling completed axes while the other axes finish. stop()
                // is high impedance on this hardware, so leaving a completed axis
                // idle allows the remaining axes to drag the machine across the frame.
                if (Maslow.axis[_TL].pull_tight(current)) {
                    tight[_TL] = true;
                }
                if (Maslow.axis[_TR].pull_tight(current)) {
                    tight[_TR] = true;
                }
                if (Maslow.axis[_BL].pull_tight(current)) {
                    tight[_BL] = true;
                }
                if (Maslow.axis[_BR].pull_tight(current)) {
                    tight[_BR] = true;
                }

                diagnosticTightMask = (tight[_TL] ? 1U : 0U) | (tight[_TR] ? 2U : 0U)
                                    | (tight[_BL] ? 4U : 0U) | (tight[_BR] ? 8U : 0U);
                // Once all belts are tight, move to phase 2
                if (tight[_TL] && tight[_TR] && tight[_BL] && tight[_BR]) {
                    // The next phase pulls the bottom axes one at a time. Explicitly
                    // clear both outputs so the waiting axis cannot retain a command
                    // from this phase. stop() does not provide active position hold.
                    Maslow.axis[_BL].stop();
                    Maslow.axis[_BR].stop();
                    initial_tension_complete = true;
                    // Set TL and TR targets to their current positions to prevent unwanted movement
                    Maslow.axis[_TL].setTarget(Maslow.axis[_TL].getPosition());
                    Maslow.axis[_TR].setTarget(Maslow.axis[_TR].getPosition());
                    // Reset belt tight flags for the actual measurement phase
                    tight[_BL] = false;
                    tight[_BR] = false;
                }
                return false;
            }

            diagnosticTightMask = (tight[_TL] ? 1U : 0U) | (tight[_TR] ? 2U : 0U)
                                | (tight[_BL] ? 4U : 0U) | (tight[_BR] ? 8U : 0U);
            diagnosticStage("horizontal_measure_bottom");
            // Phase 2: Hold TL and TR in position, then pull BL and BR based on x-coordinate
            // This ensures TL and TR remain as stable reference points for position calculation
            Maslow.axis[_TL].recomputePID();
            Maslow.axis[_TR].recomputePID();

            const bool tlConflict = abs(Maslow.axis[_TL].getTarget() - Maslow.axis[_TL].getPosition()) > 25.0
                                 && abs(Maslow.axis[_TL].getMotorPower()) >= 1000.0;
            const bool trConflict = abs(Maslow.axis[_TR].getTarget() - Maslow.axis[_TR].getPosition()) > 25.0
                                 && abs(Maslow.axis[_TR].getMotorPower()) >= 1000.0;
            if (tlConflict || trConflict) {
                if (horizontalHoldConflictStart == 0) {
                    horizontalHoldConflictStart = millis();
                } else if (millis() - horizontalHoldConflictStart >= 1500) {
                    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
                        Maslow.axis[arm].stop();
                    }
                    log_error("Horizontal measurement stopped: a top hold axis remained over 25mm from target at maximum PWM. "
                              << "TL target=" << Maslow.axis[_TL].getTarget() << " actual=" << Maslow.axis[_TL].getPosition()
                              << " TR target=" << Maslow.axis[_TR].getTarget() << " actual=" << Maslow.axis[_TR].getPosition());
                    for (int arm = _TL; arm < ARM_COUNT; ++arm) horizontalTight[arm] = false;
                    horizontalInitialTensionComplete = false;
                    horizontalHoldConflictStart = 0;
                    horizontalMeasurementFault = true;
                    return false;
                }
            } else {
                horizontalHoldConflictStart = 0;
            }

            // Pull bottom belts based on x-coordinate (same logic as vertical mode)
            if (Maslow.x < 0) {
                // On the left side, pull BL first, then BR
                if (!tight[_BL]) {
                    if (Maslow.axis[_BL].pull_tight(current)) {
                        tight[_BL] = true;
                    }
                    return false;
                }
                if (!tight[_BR]) {
                    if (Maslow.axis[_BR].pull_tight(current)) {
                        tight[_BR] = true;
                    }
                    return false;
                }
            } else {
                // On the right side, pull BR first, then BL
                if (!tight[_BR]) {
                    if (Maslow.axis[_BR].pull_tight(current)) {
                        tight[_BR] = true;
                    }
                    return false;
                }
                if (!tight[_BL]) {
                    if (Maslow.axis[_BL].pull_tight(current)) {
                        tight[_BL] = true;
                    }
                    return false;
                }
            }

            // Once both bottom belts are tight, take the measurement
            if (tight[_BL] && tight[_BR]) {
                auto kinematics = getKinematics();
                if (!kinematics)
                    return false;

                // Get current Z position to accurately convert measurements to XY plane
                float* mpos     = get_mpos();
                float  currentZ = mpos[2];

                // Compute total vertical distances from each anchor to router (including current Z position)
                float tlTotalZ = currentZ + kinematics->getTlZ();
                float trTotalZ = currentZ + kinematics->getTrZ();
                float blTotalZ = currentZ + kinematics->getBlZ();
                float brTotalZ = currentZ + kinematics->getBrZ();

                //take measurement and record it to the calibration data array.
                result[0] = measurementToXYPlane(Maslow.axis[_TL].getPosition(), tlTotalZ);
                result[1] = measurementToXYPlane(Maslow.axis[_TR].getPosition(), trTotalZ);
                result[2] = measurementToXYPlane(Maslow.axis[_BL].getPosition(), blTotalZ);
                result[3] = measurementToXYPlane(Maslow.axis[_BR].getPosition(), brTotalZ);
                log_debug("CALDIAG measurement wp=" << waypoint << " run=" << run
                         << " TL=" << result[_TL] << " TR=" << result[_TR]
                         << " BL=" << result[_BL] << " BR=" << result[_BR]);
                // Reset all flags for next measurement
                tight[_TL]               = false;
                tight[_TR]               = false;
                tight[_BL]               = false;
                tight[_BR]               = false;
                initial_tension_complete = false;
                return true;
            }
            return false;
        }
        // For subsequent waypoints (6+), pull belts simultaneously for faster measurements
        else {
            MotorUnit* pullAxis1;
            MotorUnit* pullAxis2;
            MotorUnit* holdAxis1;
            MotorUnit* holdAxis2;
            bool& pull1_tight = measurementState.pull1Tight;
            bool& pull2_tight = measurementState.pull2Tight;
            switch (dir) {
                case UP:
                    holdAxis1 = &Maslow.axis[_TL];
                    holdAxis2 = &Maslow.axis[_TR];
                    if (Maslow.x < 0) {
                        pullAxis1 = &Maslow.axis[_BL];
                        pullAxis2 = &Maslow.axis[_BR];
                    } else {
                        pullAxis1 = &Maslow.axis[_BR];
                        pullAxis2 = &Maslow.axis[_BL];
                    }
                    break;
                case DOWN:
                    holdAxis1 = &Maslow.axis[_BL];
                    holdAxis2 = &Maslow.axis[_BR];
                    if (Maslow.x < 0) {
                        pullAxis1 = &Maslow.axis[_TL];
                        pullAxis2 = &Maslow.axis[_TR];
                    } else {
                        pullAxis1 = &Maslow.axis[_TR];
                        pullAxis2 = &Maslow.axis[_TL];
                    }
                    break;
                case LEFT:
                    holdAxis1 = &Maslow.axis[_TL];
                    holdAxis2 = &Maslow.axis[_BL];
                    if (Maslow.y < 0) {
                        pullAxis1 = &Maslow.axis[_BR];
                        pullAxis2 = &Maslow.axis[_TR];
                    } else {
                        pullAxis1 = &Maslow.axis[_TR];
                        pullAxis2 = &Maslow.axis[_BR];
                    }
                    break;
                case RIGHT:
                    holdAxis1 = &Maslow.axis[_TR];
                    holdAxis2 = &Maslow.axis[_BR];
                    if (Maslow.y < 0) {
                        pullAxis1 = &Maslow.axis[_BL];
                        pullAxis2 = &Maslow.axis[_TL];
                    } else {
                        pullAxis1 = &Maslow.axis[_TL];
                        pullAxis2 = &Maslow.axis[_BL];
                    }
                    break;
            }
            const bool bootstrap = calibrationInProgress && calibrationBootstrap17;
            if (bootstrap) {
                for (auto* belt : {holdAxis1, holdAxis2}) {
                    if (!belt->recomputeCalibrationHold(MaslowCalibrationHold::bootstrapSampleProfile)) {
                        const unsigned mask = 1U << (belt - Maslow.axis);
                        horizontalSampling.point = waypoint;
                        return failHorizontalSampling("采样保位反馈过期或无效", mask, true);
                    }
                }
            } else {
                holdAxis1->recomputePID();
                holdAxis2->recomputePID();
            }

            const bool holdAfterTight = !bootstrap;
            const uint16_t rampMs = bootstrap ? takeUpRampMs : 0;
            if (pullAxis1->pull_tight(current, holdAfterTight, rampMs)) {
                pull1_tight = true;
            }
            if (pullAxis2->pull_tight(current, holdAfterTight, rampMs)) {
                pull2_tight = true;
            }

            if (pull1_tight && pull2_tight) {
                auto kinematics = getKinematics();
                if (!kinematics)
                    return false;

                // Get current Z position to accurately convert measurements to XY plane
                float* mpos     = get_mpos();
                float  currentZ = mpos[2];

                // Compute total vertical distances from each anchor to router (including current Z position)
                float tlTotalZ = (currentZ + kinematics->getTlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float trTotalZ = (currentZ + kinematics->getTrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float blTotalZ = (currentZ + kinematics->getBlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float brTotalZ = (currentZ + kinematics->getBrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());

                //take measurement and record it to the calibration data array.
                result[0]   = measurementToXYPlane(Maslow.axis[_TL].getPosition(), tlTotalZ);
                result[1]   = measurementToXYPlane(Maslow.axis[_TR].getPosition(), trTotalZ);
                result[2]   = measurementToXYPlane(Maslow.axis[_BL].getPosition(), blTotalZ);
                result[3]   = measurementToXYPlane(Maslow.axis[_BR].getPosition(), brTotalZ);
                log_debug("CALDIAG measurement wp=" << waypoint << " run=" << run
                         << " TL=" << result[_TL] << " TR=" << result[_TR]
                         << " BL=" << result[_BL] << " BR=" << result[_BR]);
                pull1_tight = false;
                pull2_tight = false;
                return true;
            }
        }
    }

    return false;
}

bool Calibration::take_measurement_avg_with_check(int waypoint, int dir) {
    // Discard two settling samples once, then check a rolling window of four snapshots.
    int& run = measurementState.run;
    int& criticalCounter = measurementState.retries;
    auto& measurements = measurementState.samples;
    float avg = 0, sum = 0;
    const float repeatabilityLimit = calibrationBootstrap17 ? BOOTSTRAP17_REPEATABILITY_MM : 2.5f;
    const int howHardToPull = retractCurrentThreshold;

    const bool measurementTaken = take_measurement(measurements[max(run - 2, 0)], dir, run, howHardToPull, waypoint);
    if (horizontalMeasurementFault) {
        const bool referenceInvalid = horizontalSamplingReferenceInvalid;
        run = 0;
        criticalCounter = 0;
        horizontalMeasurementFault = false;
        resetCalibrationState();
        // UNKNOWN does not save positions. Legacy Apply Tension/other faults keep
        // their existing transition; only fixed-reference sampling invalidates it.
        // A failed direct-motor calibration must leave FluidNC Homing as well.
        // Keep the invalid reference and UNKNOWN state; do not save/re-enable motion.
        if (referenceInvalid) sys.set_state(State::Alarm);
        requestStateChange(referenceInvalid ? UNKNOWN : EXTENDEDOUT);
        return false;
    }
    if (measurementTaken) {  //Throw away measurements are stored in [0]
        for (int arm = 0; arm < ARM_COUNT; ++arm) {
            const float sample = measurements[max(run - 2, 0)][arm];
            if (!std::isfinite(sample) || sample <= 0.0f) {
                const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
                log_error("校准停止 | 第 " << waypoint + 1 << " 点 | " << labels[arm] << " 采样带长无效 | Find Anchors stopped");
                resetCalibrationState();
                requestStateChange(EXTENDEDOUT);
                return false;
            }
        }
        if (run < 2) {
            run++;
            return false;  //discard the first two measurements
        }

        run++;

        if (run > 5) {
            run = 0;

            const auto quality = MaslowCalibrationSamples::evaluate(measurements);
            static const char* const armLabels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
            const bool adjacentOnly = calibrationBootstrap17 && orientation == HORIZONTAL;
            const float variation = adjacentOnly ? quality.adjacent : quality.span;
            const int variationArm = adjacentOnly ? quality.adjacentArm : quality.arm;
            const char* metric = adjacentOnly ? "最大相邻差" : "全窗跨度";
            if (variation > repeatabilityLimit) {
                if (criticalCounter == 0) {
                    log_warn("校准 | 第 " << waypoint + 1 << " 点 | " << armLabels[variationArm]
                             << " " << metric << " " << variation << " mm 超过 " << repeatabilityLimit << " mm，重试中");
                }
                log_debug("CALDIAG repeatability wp=" << waypoint << " axis=" << armLabels[variationArm]
                         << " span_mm=" << quality.span << " adjacent_mm=" << quality.adjacent
                         << " span_axis=" << armLabels[quality.arm] << " min_sample=" << quality.minimumSample << " max_sample=" << quality.maximumSample);
                // One compact row per sample, using arm order rather than encoder-port labels.
                for (int sample = 0; sample < 4; ++sample) {
                    log_debug("CALDIAG retained sample=" << sample
                             << " TL=" << measurements[sample][_TL] << " TR=" << measurements[sample][_TR]
                             << " BL=" << measurements[sample][_BL] << " BR=" << measurements[sample][_BR]);
                }
                // The previous ten six-acquisition batches allowed 60 acquisitions.
                // Two warm-ups + four initial snapshots + 54 replacements keep that bound.
                if (++criticalCounter >= 55) {
                    log_error("校准停止 | 第 " << waypoint + 1 << " 点 | " << armLabels[variationArm]
                              << " " << metric << " " << variation << " mm 超过 " << repeatabilityLimit
                              << " mm，60 次采样内未达到稳定条件 | Find Anchors stopped");
                    resetCalibrationState();
                    criticalCounter = 0;
                    requestStateChange(EXTENDEDOUT);
                    return false;
                }
                // Warm-up occurs once per waypoint. Replace only the oldest snapshot, then
                // require four consecutive coherent snapshots before accepting their mean.
                MaslowCalibrationSamples::slide(measurements);
                run = 5;  // The next acquisition writes sample[3] and checks the new window.
                return false;
            }
            log_debug("CALDIAG repeatability_ok wp=" << waypoint << " span_mm=" << quality.span
                      << " windows_rejected=" << criticalCounter);
            log_info("校准 | 第 " << waypoint + 1 << " 点已采样 | " << metric << " " << variation
                     << " mm（" << armLabels[variationArm] << "），重试 " << criticalCounter << " 次");

            //If we are measurring the flex we don't want to save the result and instead we want to compare it to the last result
            // COMMENTED OUT: Frame flex measurement calculation disabled
            /*
            if (measureFlex) {
                float newLenTLBR = measurements[0][0] + measurements[0][3];
                float newLenTRBL = measurements[0][1] + measurements[0][2];

                float origLenTLBR = calibration_data[0][0] + calibration_data[0][3];
                float origLenTRBL = calibration_data[0][1] + calibration_data[0][2];

                float diffTLBR = abs(newLenTLBR - origLenTLBR);
                float diffTRBL = abs(newLenTRBL - origLenTRBL);

                log_info("Flex measurement: TLBR: " << diffTLBR << " TRBL: " << diffTRBL);

                measureFlex = false;

                return true;
            }
            */

            //If the measurements seem valid, take the average and record it to the calibration data array. This is the only place we should be writing to the calibration_data array
            for (int i = 0; i < 4; i++) {  //For each axis
                sum                           = measurements[0][i] + measurements[1][i] + measurements[2][i] + measurements[3][i];
                avg                           = sum / 4;
                calibration_data[waypoint][i] = avg;  //This is the only time we should be writing to the calibration data array
                sum                           = 0;
                criticalCounter               = 0;
            }
            log_debug("Measured waypoint " << waypoint);
            log_debug("Waypoint " << waypoint << " coordinates: X=" << calibrationGrid[waypoint][0] << " Y=" << calibrationGrid[waypoint][1]);

            //A check to see if the results on the first point are within the expected range
            //This logic should only run during calibration, not during Apply Tension
            if (waypoint == 0 && currentState == CALIBRATION_IN_PROGRESS) {
                //Recompute the machine position with the belt lenths and compare the results to that
                float x = 0;
                float y = 0;
                computeXYfromLengths(measurements[0][0], measurements[0][1], x, y);

                //If the frame size is way off, we will compute a rough (assumed to be a square) frame size from the first measurmeent
                auto kinematics = getKinematics();
                if (!kinematics)
                    return false;

                double threshold = 100;
                float  diff[ARM_COUNT];
                diff[_TL] = measurements[0][0] - measurementToXYPlane(kinematics->computeTL(x, y, 0), kinematics->getTlZ());
                diff[_TR] = measurements[0][1] - measurementToXYPlane(kinematics->computeTR(x, y, 0), kinematics->getTrZ());
                diff[_BL] = measurements[0][2] - measurementToXYPlane(kinematics->computeBL(x, y, 0), kinematics->getBlZ());
                diff[_BR] = measurements[0][3] - measurementToXYPlane(kinematics->computeBR(x, y, 0), kinematics->getBrZ());
                log_info("Center point off by: TL: " << diff[_TL] << " TR: " << diff[_TR] << " BL: " << diff[_BL] << " BR: " << diff[_BR]);

                if (abs(diff[_TL]) > threshold || abs(diff[_TR]) > threshold || abs(diff[_BL]) > threshold || abs(diff[_BR]) > threshold) {
                    log_error("Center point off by over " << threshold << "mm");

                    if (!adjustFrameSizeToMatchFirstMeasurement()) {
                        Maslow.eStop("Unable to find a valid frame size to match the first measurement");
                        resetCalibrationState();
                        criticalCounter = 0;
                        requestStateChange(EXTENDEDOUT);
                        return false;
                    }
                }

                //Compute the current XY position from the top two belt measurements...needs to be redone because we've adjusted the frame size by here
                if (!computeXYfromLengths(calibration_data[0][0], calibration_data[0][1], x, y)) {
                    Maslow.eStop("Unable to find machine position from measurements");
                    resetCalibrationState();
                    criticalCounter = 0;
                    requestStateChange(EXTENDEDOUT);
                    return false;
                }

                log_info("Machine Position computed as X: " << x << " Y: " << y);

                //Recompute the first four waypoint locations based on the current position
                calibrationGrid[0][0] =
                    x;  //This first point is never really used because we've already measured here, but it shouldn't be left undefined
                calibrationGrid[0][1] = y;
                calibrationGrid[1][0] = x + coarseStepX;
                calibrationGrid[1][1] = y;
                calibrationGrid[2][0] = x + coarseStepX;
                calibrationGrid[2][1] = y + coarseStepY;
                calibrationGrid[3][0] = x;
                calibrationGrid[3][1] = y + coarseStepY;
                calibrationGrid[4][0] = x - coarseStepX;
                calibrationGrid[4][1] = y + coarseStepY;
                calibrationGrid[5][0] = x - coarseStepX;
                calibrationGrid[5][1] = y;
            }

            //This is the exit to indicate that the measurement was successful

            //Special case where we have a good measurement but we need to take another at this point to measure the flex of the frame
            //Frame flex should only be measured during calibration process, not during "Apply Tension"
            // COMMENTED OUT: Frame flex measurement disabled
            /*
            if (waypoint == 0 && currentState == CALIBRATION_IN_PROGRESS) {
                measureFlex = true;
                log_info("Measuring Frame Flex");
                return false;
            }
            */

            return true;
        }
    }
    //We don't free memory alocated here because we will cycle through again and need it
    return false;
}

void Calibration::diagnosticMoveTracking(bool withSlack) {
    if (!calibrationInProgress || currentState != CALIBRATION_IN_PROGRESS) return;

    auto& move = measurementState;
    const auto now = static_cast<uint32_t>(millis());
    if (move.moveNeedsInit) {
        move.moveDiagnosticLastSample = now;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            move.moveReadFailures[arm] = Maslow.axis[arm].getEncoderReadFailures();
            move.moveLargeSteps[arm] = Maslow.axis[arm].getEncoderLargeSteps();
        }
        return;
    }

    if (now - move.moveDiagnosticLastSample < 1000U || !atMsgLevel(MsgLevelWarning)) return;
    move.moveDiagnosticLastSample = now;

    const bool extending[ARM_COUNT] = { move.tlExtending, move.trExtending, move.blExtending, move.brExtending };
    struct BeltStatus {
        double error;
        uint32_t readFailures, largeSteps;
        bool stale, trackingError;
    } status[ARM_COUNT] = {};
    unsigned affected = 0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& belt = Maslow.axis[arm];
        const bool positionControlled = !withSlack || (orientation == VERTICAL ? arm <= _TR : !extending[arm]);
        const auto reads = belt.getEncoderReadFailures();
        const auto steps = belt.getEncoderLargeSteps();
        const double error = belt.getPositionError();
        status[arm] = {
            error, reads - move.moveReadFailures[arm], steps - move.moveLargeSteps[arm], !belt.hasFreshEncoderFeedback(now),
            (positionControlled && (!std::isfinite(error) || std::fabs(error) >= calibrationMovePauseTrackingErrorMm)) ||
                (calibrationBootstrap17 && orientation == HORIZONTAL && !positionControlled &&
                 error <= -calibrationMovePauseTrackingErrorMm)
        };
        move.moveReadFailures[arm] = reads;
        move.moveLargeSteps[arm] = steps;
        const auto& sample = status[arm];
        if (sample.stale || sample.trackingError || sample.readFailures || sample.largeSteps) affected |= 1U << arm;
    }
    if (!affected) return;

    const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
    LogStream line("[MSG:WARN: ", LogDelivery::BestEffort);
    line << "校准移动 | 第 " << waypoint + 1 << " 点";
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(affected & (1U << arm))) continue;
        auto& belt = Maslow.axis[arm];
        const auto& sample = status[arm];
        line << " | " << labels[arm];
        if (sample.trackingError) line << " 跟踪偏差";
        if (sample.stale) line << " 编码器数据过期";
        line << "，实测 " << belt.getPosition() << " / 目标 " << belt.getTarget()
             << " mm，偏差 " << sample.error << " mm，PWM " << belt.getMotorPower()
             << "，电流 " << belt.getMotorCurrent() << " ADC，编码器新增读取失败 "
             << static_cast<unsigned>(sample.readFailures) << "，跳变 " << static_cast<unsigned>(sample.largeSteps);
    }
}

// Use slack before the first fit, then follow the selected calibrated move policy.
// Confirm preload before a horizontal bootstrap transfer. This runs without
// advancing XY targets and stays latched until the next waypoint or run reset.
bool Calibration::prepareCalibrationMove() {
    constexpr unsigned long timeoutMs = 30000;
    constexpr double maxTensionTravelMm = 10.0;
    // The point-6 BR log reached 1023 PWM but settled at 873..942 ADC.
    // Transfer preload needs less force than sampling. Preserve lower user
    // thresholds and cap this gate at 850 ADC to avoid waiting at full duty.
    constexpr int maxTransferTensionCurrentAdc = 850;
    const int tensionThreshold = std::min(retractCurrentThreshold, maxTransferTensionCurrentAdc);
    const unsigned long now = millis();
    auto& tension = measurementState.moveTension;
    if (tension.point == waypoint && tension.complete) return true;
    const char* labels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
    auto fail = [&](int arm, const char* reason) {
        auto& belt = Maslow.axis[arm];
        const double position = belt.getPosition();
        const double pwm = belt.getMotorPower();
        const double current = belt.getMotorCurrent();
        Maslow.stopMotors();
        log_error("转点前张力确认失败 | 第 " << waypoint + 1 << " 点 | " << labels[arm]
                  << " | " << reason << " | 带长 " << position << " mm，PWM " << pwm
                  << "，电流 " << current << " ADC，阈值 " << tensionThreshold);
        Maslow.eStop("Calibration move tension check failed");
        return false;
    };
    if (tension.point != waypoint) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            if (Maslow.axis[arm].tightFault()) return fail(arm, "已有拉紧故障，请检查传动和带路");
        }
        tension = MeasurementState::MoveTensionState{};
        tension.point = waypoint;
        tension.startedMs = now;
        Maslow.stopMotors();
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& belt = Maslow.axis[arm];
            tension.startPosition[arm] = belt.getPosition();
            tension.largeSteps[arm] = belt.getEncoderLargeSteps();
            belt.reset();
            belt.resetPID();
        }
        log_info("转点前张力确认 pretension-v2-850 | 第 " << waypoint + 1
                 << " 点 | 四带达到拉紧电流并持续 100 ms，带长变化不超过 0.4 mm 后放行"
                 << " | 阈值 " << tensionThreshold << " ADC（配置 " << retractCurrentThreshold << " ADC）| 限时 30 秒，单带位移上限 10 mm");
    }
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& belt = Maslow.axis[arm];
        if (belt.getEncoderLargeSteps() != tension.largeSteps[arm])
            return fail(arm, "拉紧期间编码器带长跳变");
        if (std::fabs(belt.getPosition() - tension.startPosition[arm]) > maxTensionTravelMm)
            return fail(arm, "拉紧位移超过 10 mm，滑车可能被拖动");
        if (belt.tightFault()) return fail(arm, "拉紧驱动异常或带长不动，已停止加力");
        if (!tension.tight[arm] && now - tension.startedMs >= timeoutMs)
            return fail(arm, "30 秒内未建立拉紧电流，请检查内部松带和传动");
        // Completed axes keep their captured holding duty while others finish.
        const bool tight = belt.pull_tight(tensionThreshold, true, takeUpRampMs, true);
        if (belt.tightFault()) return fail(arm, "拉紧驱动异常或带长不动，已停止加力");
        if (tight && !tension.tight[arm]) {
            tension.tight[arm] = true;
            log_info("转点前张力已确认 | 第 " << waypoint + 1 << " 点 | " << labels[arm]
                     << " | 电流 " << belt.getMotorCurrent() << " / 阈值 " << tensionThreshold << " ADC");
        }
    }
    if (!std::all_of(tension.tight, tension.tight + ARM_COUNT, [](bool tight) { return tight; })) return false;
    tension.complete = true;
    log_info("转点前四带张力确认完成 | 第 " << waypoint + 1 << " 点 | 开始移动");
    return true;
}

bool Calibration::move_with_slack(double fromX, double fromY, double toX, double toY) {
    diagnosticStage("move");
    serviceCalibrationWatchdogs(false);

    //This is where we want to introduce some slack so the system
    unsigned long& moveBeginTimer = measurementState.moveBegin;
    bool& decompress = measurementState.moveNeedsInit;
    float                stepSize       = 0.09;  // Increased by 50% from 0.06 for faster calibration movement

    int& direction = measurementState.moveDirection;

    float& xStepSize = measurementState.xStep;
    float& yStepSize = measurementState.yStep;
    bool& tlExtending = measurementState.tlExtending;
    bool& trExtending = measurementState.trExtending;
    bool& blExtending = measurementState.blExtending;
    bool& brExtending = measurementState.brExtending;

    if (!std::isfinite(fromX) || !std::isfinite(fromY) || !std::isfinite(toX) || !std::isfinite(toY)) {
        Maslow.eStop("Invalid calibration movement coordinates");
        return false;
    }
    const bool bootstrapTravel = calibrationBootstrap17 && orientation == HORIZONTAL;
    if (bootstrapTravel) {
        Maslow.serviceMotionDrive();
        const auto now = static_cast<uint32_t>(millis());
        for (auto& belt : Maslow.axis) {
            if (!belt.hasFreshEncoderFeedback(now) || !std::isfinite(belt.getPosition())) {
                Maslow.eStop("Calibration move lost belt feedback");
                return false;
            }
        }
    }
    if (std::abs(toX - fromX) < 1e-6 && std::abs(toY - fromY) < 1e-6) {
        for (int arm = 0; arm < ARM_COUNT; ++arm) {
            Maslow.axis[arm].setTarget(Maslow.axis[arm].getPosition());
            Maslow.axis[arm].stop();
            Maslow.axis[arm].reset();
        }
        decompress = true;
        measurementState.stabilizeTimer = 0;
        return true;
    }

    if (bootstrapTravel && !prepareCalibrationMove()) return false;

    const bool withSlack = waypoint <= recomputePoints[0];
    diagnosticMoveTracking(withSlack);

    if (bootstrapTravel && (!withSlack || measurementState.travelStarted)) {
        return moveCalibratedHorizontal(fromX, fromY, toX, toY, withSlack);
    }

    //This runs once at the beginning of the move
    if (decompress) {
        moveBeginTimer = millis();
        decompress     = false;
        direction      = get_direction(fromX, fromY, toX, toY);

        //Compute the X and Y step Size
        if (abs(toX - fromX) > abs(toY - fromY)) {
            xStepSize = (toX - fromX) > 0 ? stepSize : -stepSize;
            yStepSize = ((toY - fromY) > 0 ? stepSize : -stepSize) * abs(toY - fromY) / abs(toX - fromX);
        } else {
            yStepSize = (toY - fromY) > 0 ? stepSize : -stepSize;
            xStepSize = ((toX - fromX) > 0 ? stepSize : -stepSize) * abs(toX - fromX) / abs(toY - fromY);
        }

        //Compute which belts will be getting longer. If the current length is less than the final length the belt needs to get longer
        auto kinematics = getKinematics();
        if (!kinematics)
            return false;

        if (kinematics->computeTL(fromX, fromY, 0) < kinematics->computeTL(toX, toY, 0)) {
            tlExtending = true;
        } else {
            tlExtending = false;
        }
        if (kinematics->computeTR(fromX, fromY, 0) < kinematics->computeTR(toX, toY, 0)) {
            trExtending = true;
        } else {
            trExtending = false;
        }
        if (kinematics->computeBL(fromX, fromY, 0) < kinematics->computeBL(toX, toY, 0)) {
            blExtending = true;
        } else {
            blExtending = false;
        }
        if (kinematics->computeBR(fromX, fromY, 0) < kinematics->computeBR(toX, toY, 0)) {
            brExtending = true;
        } else {
            brExtending = false;
        }

        // A sampled axis must not keep its last hold output during slack release.
        if (bootstrapTravel) Maslow.stopMotors();
        Maslow.setTargets(fromX, fromY, 0);
    }

    // The horizontal bootstrap travel loop meters payout from encoder position.
    // The former timed +800 PWM pre-release bypassed that limit and could
    // over-release the right pair before point 5.
    if (bootstrapTravel) return moveCalibratedHorizontal(fromX, fromY, toX, toY, true);

    // The left pair needs less slack before a rightward bootstrap move.
    const unsigned long releaseMs = bootstrapTravel && direction == RIGHT ? 250UL : 750UL;
    const unsigned long elapsedMs = millis() - moveBeginTimer;
    if (withSlack && elapsedMs < releaseMs) {
        if (orientation == VERTICAL) {
            Maslow.axis[_TL].recomputePID();
            Maslow.axis[_TR].recomputePID();
            Maslow.axis[_BL].decompressBelt();
            Maslow.axis[_BR].decompressBelt();
        } else {
            switch (direction) {
                case UP:
                    Maslow.axis[_BL].decompressBelt();
                    Maslow.axis[_BR].decompressBelt();
                    break;
                case DOWN:
                    Maslow.axis[_TL].decompressBelt();
                    Maslow.axis[_TR].decompressBelt();
                    break;
                case LEFT:
                    Maslow.axis[_TR].decompressBelt();
                    Maslow.axis[_BR].decompressBelt();
                    break;
                case RIGHT:
                    Maslow.axis[_TL].decompressBelt();
                    Maslow.axis[_BL].decompressBelt();
                    break;
            }
        }

        return false;
    }

    // Let the belts settle for 50 ms before tracking starts.
    if (elapsedMs < releaseMs + 50UL) {
        Maslow.stopMotors();
        return false;
    }

    if (bootstrapTravel) return moveCalibratedHorizontal(fromX, fromY, toX, toY, true);

    //Set the targets
    Maslow.setTargets(Maslow.getTargetX() + xStepSize, Maslow.getTargetY() + yStepSize, 0);

    //Check to see if we have reached our target position
    if (abs(Maslow.getTargetX() - toX) < 5 && abs(Maslow.getTargetY() - toY) < 5) {
        // First, set ALL belt targets to their current position to prevent unwinding
        for (int arm = _TL; arm < ARM_COUNT; arm++) {
            Maslow.axis[arm].setTarget(Maslow.axis[arm].getPosition());
        }

        // Stabilize all belts at their new target positions to prevent unwinding
        for (int arm = _TL; arm < ARM_COUNT; arm++) {
            Maslow.axis[arm].recomputePID();
        }

        // Small delay to allow stabilization
        unsigned long& stabilizeTimer = measurementState.stabilizeTimer;
        if (stabilizeTimer == 0) {
            stabilizeTimer = millis();
            return false;  // Continue stabilizing
        }
        if (millis() - stabilizeTimer < 30) {  // 30ms stabilization period (reduced from 50ms)
            return false;                      // Continue stabilizing
        }
        stabilizeTimer = 0;  // Reset for next waypoint

        finishCalibrationMove(direction);
        return true;
    }

    //In vertical orientation we want to move with the top two belts and always have the lower ones be slack
    if (orientation == VERTICAL) {
        Maslow.axis[_TL].recomputePID();
        Maslow.axis[_TR].recomputePID();
        if (withSlack) {
            Maslow.axis[_BL].comply();
            Maslow.axis[_BR].comply();
        } else {
            Maslow.axis[_BL].recomputePID();
            Maslow.axis[_BR].recomputePID();
        }
    } else {
        //For each belt we check to see if it should be slack
        if (withSlack && tlExtending) {
            Maslow.axis[_TL].comply();
        } else {
            Maslow.axis[_TL].recomputePID();
        }

        if (withSlack && trExtending) {
            Maslow.axis[_TR].comply();
        } else {
            Maslow.axis[_TR].recomputePID();
        }

        if (withSlack && blExtending) {
            Maslow.axis[_BL].comply();
        } else {
            Maslow.axis[_BL].recomputePID();
        }

        if (withSlack && brExtending) {
            Maslow.axis[_BR].comply();
        } else {
            Maslow.axis[_BR].recomputePID();
        }
    }

    return false;  //We have not yet reached our target position
}

// Transfer the same holding pair to the measurement phase in either move mode.
void Calibration::finishCalibrationMove(int direction) {
    int first = _BL;
    int second = _BR;
    if (orientation != VERTICAL) {
        switch (direction) {
            case DOWN:
                first = _TL;
                second = _TR;
                break;
            case LEFT:
                first = _TR;
                second = _BR;
                break;
            case RIGHT:
                first = _TL;
                second = _BL;
                break;
        }
    }
    Maslow.axis[first].stop();
    Maslow.axis[second].stop();
    Maslow.axis[first].reset();
    Maslow.axis[second].reset();
    measurementState.moveNeedsInit = true;
}

// Before the first fit only the retracting sides track position. After it, all four do.
bool Calibration::moveCalibratedHorizontal(double fromX, double fromY, double toX, double toY, bool withSlack) {
    constexpr double peakSpeedMmPerSecond = 24.0;
    // All 17 bootstrap points use the provisional travel tolerances, including
    // four-belt moves after the first fit. Actual drive stalls have a separate timer.
    constexpr double endpointToleranceMm = 10.0;
    constexpr double decelerationStartMm = 3.0;
    // The freeze point must stay ABOVE the 10 mm excursion/endpoint gate: below
    // it, error in the gap freezes t forever and ends in the 2 s "stalled" eStop.
    // 12 mm leaves a 2 mm band (vs the old 12..20 band) where the target slows
    // to a near stop but still advances, so the belt can close the gap. 10 mm
    // is still far above the 4..5 mm swing that caused the original false trip.
    constexpr double pauseToleranceMm = 12.0;
    // An exact zero here froze the planner target while the hold loop kept
    // pushing at the 800 PWM cap.  The 2026-11-20 wp=9 run then ran a +/-800
    // PWM, ~1 s limit cycle with 20..30 mm belt excursions and no recovery.
    // Keep a small creep (6% of the nominal 30 mm/s profile) so a lagging belt
    // always has a moving reference to converge onto; the absolute timeout
    // below still bounds a genuinely diverging move.
    constexpr double minPace = 0.06;
    // The pre-fit slack phase deliberately starts with 100 mm+ errors on the
    // payout belts and must hold its reference while they are released.  Only
    // the post-fit four-belt move gets the anti-freeze floor.
    const double paceFloor = withSlack ? 0.0 : minPace;
    // A paying-out belt can stay lightly loaded until the pulling pair moves
    // the sled. Give only its payout deficit 8 mm of extra travel headroom.
    // The shared pause/no-progress gate then applies at 20 mm, while pulling
    // and excess-length errors still use 12 mm. Arrival checks raw errors.
    constexpr double payoutTrackingAllowanceMm = 8.0;
    constexpr double payoutLimitPwm = 400.0;
    constexpr double payoutPwmPerMm = 80.0;
    constexpr double payoutDeadbandMm = 0.5;
    // Tension confirmation ends near 850 ADC.  Do not ask the pulling pair to
    // overcome that preload while the opposite pair is only beginning to pay
    // out. Briefly unload the payout pair, then let XY motion draw belt out.
    // Outward travel is capped, NOT required: after tension is relieved an
    // unloaded belt may stop moving until the sled pulls it. Requiring 4 mm
    // here falsely stopped point 2 at 1.267 mm / 73 ADC in the field.
    constexpr double payoutPrimeMm = 4.0;
    constexpr unsigned long payoutPrimeMaxMs = 300;
    constexpr double payoutPrimeProgressMm = 0.25;
    constexpr double payoutReverseMm = 0.75;
    constexpr unsigned long payoutNoProgressMs = 1200;
    // Keep the normal 8 mm bootstrap headroom plus a 4 mm observation band.
    // Direction/no-progress diagnosis starts at 12 mm, before the releasing
    // side can load the pullers, without turning ordinary coarse lag into a stop.
    constexpr double payoutWatchDeficitMm = payoutTrackingAllowanceMm + 4.0;
    constexpr double payoutWatchMinPwm = 350.0;
    constexpr double payoutLowCurrentAdc = 50.0;
    constexpr unsigned long settledMs = 150;
    constexpr unsigned long maxUpdateMs = 20;

    const double dx = toX - fromX;
    const double dy = toY - fromY;
    // The quintic interpolator's peak slope is 1.875 with zero endpoint velocity and acceleration.
    const double durationMs = std::max(500.0, 1875.0 * std::hypot(dx, dy) / peakSpeedMmPerSecond);
    const unsigned long now = millis();
    auto& move = measurementState;
    const bool slack[ARM_COUNT] = {
        withSlack && move.tlExtending, withSlack && move.trExtending,
        withSlack && move.blExtending, withSlack && move.brExtending
    };
    if (!move.travelStarted) {
        if (std::all_of(slack, slack + ARM_COUNT, [](bool releasing) { return releasing; })) {
            Maslow.eStop("Calibration move has no tracking belt");
            return false;
        }
        if (!getKinematics()) {
            Maslow.eStop("Kinematics unavailable for calibration move");
            return false;
        }
        move.moveNeedsInit = false;
        move.travelStarted = true;
        move.progressArm = -1;
        move.movePayoutPrimeComplete = true;
        for (auto& excursion : move.excursion) excursion = {};
        move.moveBegin = move.moveLastUpdate = now;
        Maslow.stopMotors();
        move.moveElapsedMs = 0;
        move.stabilizeTimer = 0;
        // Post-fit travel bypasses the pre-fit direction initialization.
        // Determine payout from this segment's geometric endpoint lengths.
        Maslow.setTargets(toX, toY, 0);
        double endpointLengths[ARM_COUNT];
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            endpointLengths[arm] = Maslow.axis[arm].getTarget();
        }
        Maslow.setTargets(fromX, fromY, 0);
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            const double geometricStart = axis.getTarget();
            // Apply geometric belt-length changes to the measured starting lengths.
            // Carry the offset through this segment so starting tension does not jump.
            move.movePayout[arm] = endpointLengths[arm] > geometricStart;
            move.moveBeltOffset[arm] = axis.getPosition() - geometricStart;
            move.movePayoutPrimeStart[arm] = axis.getPosition();
            move.movePayoutPrimeRequired[arm] = move.movePayout[arm]
                                                      ? std::min(payoutPrimeMm, endpointLengths[arm] - geometricStart)
                                                      : 0.0;
            move.movePayoutPrimed[arm] = move.movePayoutPrimeRequired[arm] < payoutPrimeProgressMm;
            move.movePayoutWatchPosition[arm] = axis.getPosition();
            move.movePayoutWatchStartedAt[arm] = 0;
            if (!move.movePayoutPrimed[arm]) move.movePayoutPrimeComplete = false;
            axis.setTarget(axis.getPosition());
            axis.resetPID();
            move.moveSafetyLargeSteps[arm] = axis.getEncoderLargeSteps();
        }
        log_info("水平17点宽松转点 | 第 " << waypoint + 1 << " 点 | 起点实测减几何带长 TL/TR/BL/BR (mm) "
                 << move.moveBeltOffset[_TL] << "/" << move.moveBeltOffset[_TR] << "/"
                 << move.moveBeltOffset[_BL] << "/" << move.moveBeltOffset[_BR]);
        // The offsets above are the direct measure of how far the sled is from
        // the point this segment is planned on.  A segment planned from geometry
        // the sled is not standing on can never converge: one belt is asked for
        // travel the rig cannot deliver and burns its full drive limit until the
        // stall timer fires.  Healthy post-fit points measured ~2 mm; the
        // 2026-11-20 run that had the sled dragged during tensioning measured
        // 110 mm.
        //
        // Only judge this AFTER the first fit.  The first six points deliberately
        // run on whatever anchors are currently saved, and finding out how wrong
        // those are is the whole purpose of the bootstrap: the 2026-11-20 restart
        // opened with BL/BR at -61/-83 mm because the saved bottom anchors were
        // that far out, which is a condition to measure, not to abort on.  The
        // pre-fit phase still logs the value below so a genuine drag is visible.
        constexpr double maxStartOffsetMm = 40.0;
        double worstOffset = 0.0;
        int    worstOffsetArm = _TL;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            const double offset = std::fabs(move.moveBeltOffset[arm]);
            if (offset > worstOffset) {
                worstOffset    = offset;
                worstOffsetArm = arm;
            }
        }
        const char* offsetLabels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
        if (withSlack) {
            if (worstOffset > maxStartOffsetMm) {
                log_warn("校准提示 | 第 " << waypoint + 1 << " 点 | 拟合前起点偏差 " << worstOffset
                         << " mm (" << offsetLabels[worstOffsetArm] << ")，几何基准待修正 | 四带 TL/TR/BL/BR "
                         << move.moveBeltOffset[_TL] << "/" << move.moveBeltOffset[_TR] << "/"
                         << move.moveBeltOffset[_BL] << "/" << move.moveBeltOffset[_BR]
                         << " mm | 前六点即用于测量该偏差，继续");
            }
        } else if (worstOffset > maxStartOffsetMm) {
            Maslow.stopMotors();
            move.travelStarted = false;
            log_error("校准停止 | 第 " << waypoint + 1 << " 点 | 起点与几何不符，滑车不在标定点上"
                      << " | 最大偏差 " << worstOffset << " mm (" << offsetLabels[worstOffsetArm] << ")"
                      << "，上限 " << maxStartOffsetMm << " mm"
                      << " | 四带 TL/TR/BL/BR " << move.moveBeltOffset[_TL] << "/" << move.moveBeltOffset[_TR]
                      << "/" << move.moveBeltOffset[_BL] << "/" << move.moveBeltOffset[_BR]
                      << " mm | 常见原因：拟合后几何与实际不符、张紧阶段滑车被拖动、或上一段未真正到点");
            // Fixed string, like the neighbouring eStop calls: the detail lives in
            // the error line above so the host harness does not need Arduino String.
            Maslow.eStop("Calibration move started from a point that does not match the geometry");
            return false;
        }
        log_info("校准转点控制 payout-relief-v4-all17 | 第 " << waypoint + 1
                 << " 点 | 卸载最多 " << static_cast<unsigned int>(payoutPrimeMaxMs) << " ms / " << payoutPrimeMm
                 << " mm，不要求最小放带位移 | 峰值速度 " << peakSpeedMmPerSecond << " mm/s"
                 << " | 放带跟踪额外余量 " << payoutTrackingAllowanceMm
                 << " mm | 收带到点误差上限 " << endpointToleranceMm
                 << " mm | 放带到点误差上限 " << endpointToleranceMm + (withSlack ? payoutTrackingAllowanceMm : 0.0) << " mm");
        log_debug("CALDIAG move_profile wp=" << waypoint << " duration_ms=" << durationMs
                 << " peak_speed_mm_s=" << peakSpeedMmPerSecond);
    }

    const char* axisLabels[ARM_COUNT] = { "左上(TL)", "右上(TR)", "左下(BL)", "右下(BR)" };
    auto failPayout = [&](int arm, const char* reason, double outwardTravel, double required) {
        auto& axis = Maslow.axis[arm];
        const double position = axis.getPosition();
        const double target = axis.getTarget();
        const double pwm = axis.getMotorPower();
        const double current = axis.getMotorCurrent();
        Maslow.eStop("Calibration payout failed to move outward");
        log_error("校准停止 | 第 " << waypoint + 1 << " 点 | 放带轴 " << axisLabels[arm]
                  << " " << reason << " | 向外位移 " << outwardTravel << " / 要求 " << required
                  << " mm，实测 " << position << " / 目标 " << target << " mm，PWM " << pwm
                  << "，电流 " << current << " ADC"
                  << (current < payoutLowCurrentAdc ? " | 疑似驱动无输出、供电或接线异常"
                                                    : " | 疑似带路受阻、卷带卡滞或被对侧反拉"));
        return false;
    };

    // Bounded preload relief. A stationary unloaded belt is expected here,
    // so direction/no-progress faults are judged only during the XY trajectory.
    if (!move.movePayoutPrimeComplete) {
        const unsigned long deltaMs = std::min(now - move.moveLastUpdate, maxUpdateMs);
        move.moveLastUpdate = now;
        bool allPrimed = true;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            if (!std::isfinite(axis.getPosition()) ||
                axis.getEncoderLargeSteps() != move.moveSafetyLargeSteps[arm]) {
                Maslow.eStop("Calibration relief lost belt feedback");
                return false;
            }
            if (move.movePayoutPrimed[arm]) {
                axis.stop();
                continue;
            }
            allPrimed = false;
            const double outwardTravel = axis.getPosition() - move.movePayoutPrimeStart[arm];
            if (outwardTravel >= move.movePayoutPrimeRequired[arm] ||
                now - move.moveBegin >= payoutPrimeMaxMs) {
                move.movePayoutPrimed[arm] = true;
                axis.stop();
                continue;
            }
            const double slewLimit = std::max(0.0, axis.getMotorPower()) +
                                     MaslowCalibrationHold::maxSlewPWMPerSecond * deltaMs / 1000.0;
            axis.driveOut(static_cast<int>(std::ceil(std::min(payoutLimitPwm, slewLimit))));
        }
        if (!allPrimed && !std::all_of(move.movePayoutPrimed, move.movePayoutPrimed + ARM_COUNT,
                                       [](bool primed) { return primed; }))
            return false;

        Maslow.stopMotors();
        Maslow.setTargets(fromX, fromY, 0);
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            move.moveBeltOffset[arm] = axis.getPosition() - axis.getTarget();
            axis.setTarget(axis.getPosition());
            axis.resetPID();
            move.movePayoutWatchPosition[arm] = axis.getPosition();
            move.movePayoutWatchStartedAt[arm] = 0;
        }
        move.movePayoutPrimeComplete = true;
        move.moveBegin = move.moveLastUpdate = now;
        move.moveElapsedMs = 0;
        move.progressArm = -1;
        move.stabilizeTimer = 0;
        log_info("校准卸载结束 | 第 " << waypoint + 1
                 << " 点 | 实际放带 TL/TR/BL/BR "
                 << Maslow.axis[_TL].getPosition() - move.movePayoutPrimeStart[_TL] << "/"
                 << Maslow.axis[_TR].getPosition() - move.movePayoutPrimeStart[_TR] << "/"
                 << Maslow.axis[_BL].getPosition() - move.movePayoutPrimeStart[_BL] << "/"
                 << Maslow.axis[_BR].getPosition() - move.movePayoutPrimeStart[_BR]
                 << " mm | 开始 XY 协同移动");
        return false;
    }

    int worstArm = -1;
    double maxError = 0.0;
    double maxEndpointError = 0.0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (Maslow.axis[arm].getEncoderLargeSteps() != move.moveSafetyLargeSteps[arm]) {
            Maslow.eStop("Calibration move rejected an encoder position jump");
            return false;
        }
        const double signedError = Maslow.axis[arm].getPositionError();
        const double error = std::fabs(signedError);
        if (!std::isfinite(error)) {
            Maslow.eStop("Calibration move lost belt feedback");
            return false;
        }
        // Surplus payout is slack. A payout deficit still loads the pulling side.
        if (slack[arm] && signedError >= 0.0) continue;
        maxEndpointError = std::max(maxEndpointError, error);
        // A payout deficit can also hold the first six points at the pause
        // boundary. Apply the same bounded allowance before and after fitting.
        const bool payoutDeficit = move.movePayout[arm] && signedError < 0.0;
        const double trackingError = payoutDeficit ? std::max(0.0, error - payoutTrackingAllowanceMm) : error;
        if (worstArm < 0 || trackingError > maxError) {
            worstArm = arm;
            maxError = trackingError;
        }
    }

    // A paused segment must see real recovery. One encoder count must not renew
    // the timer. The absolute timeout also bounds alternating errors across arms.
    // Coarse travel slows continuously towards the pause limit. Encoder quantization
    // can leave a frozen belt just below it without ever crossing the exact value.
    const double progressCheckMm = pauseToleranceMm - 0.05;
    if (maxError < progressCheckMm) {
        move.progressArm = -1;
    } else if (move.progressArm != worstArm || move.progressError - maxError >= 0.5) {
        move.progressArm = worstArm;
        move.progressError = maxError;
        move.progressCheckedAt = now;
    }
    const bool stalled = move.progressArm >= 0 && now - move.progressCheckedAt >= 2000;
    if (stalled || now - move.moveBegin >= 3.0 * durationMs + 3000.0) {
        const int faultArm = worstArm;
        auto& belt = Maslow.axis[faultArm];
        const int point = waypoint + 1;
        const bool stillMoving = move.moveElapsedMs < durationMs;
        const double actual = belt.getPosition(), target = belt.getTarget();
        const double pwm = belt.getMotorPower(), current = belt.getMotorCurrent();
        const auto readFailures = static_cast<unsigned>(belt.getEncoderReadFailures() - diagnosticEncoderBaseline[faultArm]);
        const double remainingXY = std::hypot(toX - Maslow.getTargetX(), toY - Maslow.getTargetY());
        Maslow.eStop("Calibration move failed to track or settle");
        const char* reason = stillMoving ? "移动跟踪超时" : "到点后稳定超时";
        if (stalled) reason = "暂停后跟踪无进展";
        log_error("校准停止 | 第 " << point << " 点 | " << reason
                  << " | 触发带 " << axisLabels[faultArm] << "，实测 " << actual << " / 目标 " << target
                  << " mm，偏差 " << actual - target << " mm，PWM " << pwm << "，电流 " << current
                  << " ADC，规划剩余行程 " << remainingXY << " mm，读取失败 " << readFailures);
        return false;
    }

    // Slow the common trajectory as any belt falls behind, but never freeze it.
    // Bound the advance after loop delays.
    const double pace = std::max(paceFloor, std::min(1.0, (pauseToleranceMm - maxError)
                                                               / (pauseToleranceMm - decelerationStartMm)));
    const unsigned long deltaMs = std::min(now - move.moveLastUpdate, maxUpdateMs);
    move.moveLastUpdate = now;
    move.moveElapsedMs = std::min(durationMs, move.moveElapsedMs + deltaMs * pace);
    const double t = move.moveElapsedMs / durationMs;
    const double progress = t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
    Maslow.setTargets(fromX + dx * progress, fromY + dy * progress, 0);
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        axis.setTarget(axis.getTarget() + move.moveBeltOffset[arm]);
        if (slack[arm]) {
            // Meter outward travel against this segment's measured starting
            // length. A stationary belt can start paying out. Once enough belt
            // is out, de-energize so the pulling pair need not fight a brake.
            const double missing = axis.getTarget() - axis.getPosition() - payoutDeadbandMm;
            if (missing <= 0.0) {
                axis.stop();
            } else {
                const double slewLimit = std::max(0.0, axis.getMotorPower()) +
                                         MaslowCalibrationHold::maxSlewPWMPerSecond * deltaMs / 1000.0;
                const double pwm = std::min({payoutLimitPwm, missing * payoutPwmPerMm, slewLimit});
                axis.driveOut(static_cast<int>(std::ceil(pwm)));
            }
        } else if (!axis.recomputeCalibrationHold(MaslowCalibrationHold::bootstrapTravelProfile)) {
            Maslow.eStop("Calibration move lost tracking feedback");
            return false;
        }

        // A payout deficit is safe only while the encoder confirms outward
        // progress.  Detect the point-5 signature directly: positive payout
        // command followed by an inward encoder move or no useful motion.
        const double payoutDeficit = axis.getTarget() - axis.getPosition();
        const double payoutPwm = axis.getMotorPower();
        if (move.movePayout[arm] && payoutDeficit >= payoutWatchDeficitMm &&
            payoutPwm >= payoutWatchMinPwm) {
            if (move.movePayoutWatchStartedAt[arm] == 0) {
                move.movePayoutWatchStartedAt[arm] = now;
                move.movePayoutWatchPosition[arm] = axis.getPosition();
            } else {
                const double outwardTravel = axis.getPosition() - move.movePayoutWatchPosition[arm];
                if (outwardTravel >= payoutPrimeProgressMm) {
                    move.movePayoutWatchStartedAt[arm] = now;
                    move.movePayoutWatchPosition[arm] = axis.getPosition();
                } else if (outwardTravel <= -payoutReverseMm) {
                    return failPayout(arm, "轨迹放带时反向回缩", outwardTravel, payoutDeficit);
                } else if (now - move.movePayoutWatchStartedAt[arm] >= payoutNoProgressMs) {
                    return failPayout(arm, "轨迹放带持续无进展", outwardTravel, payoutDeficit);
                }
            }
        } else {
            move.movePayoutWatchStartedAt[arm] = 0;
            move.movePayoutWatchPosition[arm] = axis.getPosition();
        }
    }
    if (!calibrationInProgress) return false;

    // Excess length on an extending belt is allowed during bootstrap slack travel.
    // Before fitting, payout geometry is provisional. Apply its bounded
    // allowance at arrival too, while pulling errors still use the raw 10 mm
    // gate. Post-fit arrival continues to check all raw belt-length errors.
    const double arrivalError = withSlack ? maxError : maxEndpointError;
    if (t < 1.0 || arrivalError > endpointToleranceMm) {
        move.stabilizeTimer = 0;
        return false;
    }
    if (move.stabilizeTimer == 0) move.stabilizeTimer = now;
    if (now - move.stabilizeTimer < settledMs) return false;

    move.stabilizeTimer = 0;
    log_debug("CALDIAG move_settled wp=" << waypoint << " max_error_mm=" << maxEndpointError
             << " elapsed_ms=" << static_cast<unsigned int>(now - move.moveBegin));
    // The acquisition starts after a pause. Do not leave the travel drive or
    // its filtered velocity active across that transition to a fixed reference.
    Maslow.stopMotors();
    move.travelStarted = false;
    finishCalibrationMove(get_direction(fromX, fromY, toX, toY));
    return true;
}

//The number of points high and wide  must be an odd number
bool Calibration::generate_calibration_grid() {
    //Allocate memory for the calibration grid
    allocateCalibrationMemory();

    auto kinematics = getKinematics();
    if (!kinematics) return false;
    int gridSize = calibrationBootstrap17 ? 3 : calibrationGridSize;
    const bool automatic = calibration_grid_width_mm_X == 0 || calibration_grid_height_mm_Y == 0;
    float gridWidth = calibration_grid_width_mm_X;
    float gridHeight = calibration_grid_height_mm_Y;
    if (automatic) {
        gridWidth = (kinematics->getTrX() - kinematics->getTlX()) * 0.5f;
        gridHeight = (kinematics->getTlY() - kinematics->getBlY()) * 0.2f;
    }
    if (automatic || calibrationBootstrap17) {
        gridWidth = std::min(gridWidth, Maslow.workAreaX - 200.0f);
        gridHeight = std::min(gridHeight, Maslow.workAreaY - 200.0f);
    }
    if (calibrationBootstrap17) {
        // Keep the existing spacing ceiling even though we now always use 3x3.
        gridWidth = std::min(gridWidth, 2.0f * calibrationMaxSpacingMm);
        gridHeight = std::min(gridHeight, 2.0f * calibrationMaxSpacingMm);
    }
    if (!std::isfinite(gridWidth) || !std::isfinite(gridHeight) || gridWidth <= 0 || gridHeight <= 0) {
        log_error("Invalid calibration range: width=" << gridWidth << " height=" << gridHeight
                  << "; work area must allow the 200mm margin");
        return false;
    }
    if (automatic && !calibrationBootstrap17) {
        const int availableGridSizes[] = {3, 5, 7, 9};
        gridSize = 9;
        for (int size : availableGridSizes) {
            if (std::max(gridWidth, gridHeight) / (size - 1) <= calibrationMaxSpacingMm) {
                gridSize = size;
                break;
            }
        }
    }
    if (gridSize != 3 && gridSize != 5 && gridSize != 7 && gridSize != 9) {
        log_error("Invalid calibration grid size: " << gridSize);
        return false;
    }
    const float xSpacing = gridWidth / (gridSize - 1);
    const float ySpacing = gridHeight / (gridSize - 1);
    coarseStepX = calibrationBootstrap17 ? std::min(150.0f, gridWidth * 0.5f) : 150.0f;
    coarseStepY = calibrationBootstrap17 ? std::min(150.0f, gridHeight * 0.5f) : 150.0f;

    int numberOfCycles = 0;

    switch (gridSize) {
        case 3:
            numberOfCycles = 1;  // 3x3 grid
            break;
        case 5:
            numberOfCycles = 2;  // 5x5 grid
            break;
        case 7:
            numberOfCycles = 3;  // 7x7 grid
            break;
        case 9:
            numberOfCycles = 4;  // 9x9 grid
            break;
        default:
            log_error("Invalid " + M + "_calibration_grid_size: " << gridSize);
            return false;  // return false or handle error appropriately
    }

    pointCount         = 6;  //The first four points are computed dynamically
    recomputePoints[0] = 5;

    //The point in the center
    calibrationGrid[pointCount][0] = 0;
    calibrationGrid[pointCount][1] = 0;

    pointCount++;

    int maxX = 1;
    int maxY = 1;

    int currentX = 0;
    int currentY = -1;

    recomputeCount = 1;

    while (maxX <= numberOfCycles) {  //4 produces a 9x9 grid
        while (currentX > -1 * maxX) {
            calibrationGrid[pointCount][0] = currentX * xSpacing;
            calibrationGrid[pointCount][1] = currentY * ySpacing;
            pointCount++;
            currentX--;
        }
        while (currentY < maxY) {
            calibrationGrid[pointCount][0] = currentX * xSpacing;
            calibrationGrid[pointCount][1] = currentY * ySpacing;
            pointCount++;
            currentY++;
        }
        while (currentX < maxX) {
            calibrationGrid[pointCount][0] = currentX * xSpacing;
            calibrationGrid[pointCount][1] = currentY * ySpacing;
            pointCount++;
            currentX++;
        }
        while (currentY > -1 * maxY) {
            calibrationGrid[pointCount][0] = currentX * xSpacing;
            calibrationGrid[pointCount][1] = currentY * ySpacing;
            pointCount++;
            currentY--;
        }

        //Add the last point to the recompute list
        calibrationGrid[pointCount][0] = currentX * xSpacing;
        calibrationGrid[pointCount][1] = currentY * ySpacing;
        pointCount++;

        recomputePoints[recomputeCount] = pointCount - 1;  //Minus one because we increment after each point is generated
        recomputeCount++;

        maxX = maxX + 1;
        maxY = maxY + 1;

        currentY = currentY + -1;
    }

    //Move back to the center
    calibrationGrid[pointCount][0] = 0;
    calibrationGrid[pointCount][1] = (currentY + 1) * ySpacing;  //The last loop added an nunecessary -1 to the y position
    pointCount++;

    calibrationGrid[pointCount][0] = 0;
    calibrationGrid[pointCount][1] = 0;

    recomputePoints[recomputeCount] = pointCount;
    log_info("Find Anchors profile=" << (calibrationBootstrap17 ? "bootstrap17" : "precision")
             << " points=" << (pointCount + 1) << " grid=" << gridSize
             << " range=" << gridWidth << "x" << gridHeight << "mm"
             << " coarse_step=" << coarseStepX << "," << coarseStepY << "mm"
             << " repeatability=" << (calibrationBootstrap17 ? BOOTSTRAP17_REPEATABILITY_MM : 2.5)
             << "mm rms_limit=" << (calibrationBootstrap17 ? BOOTSTRAP17_RMS_LIMIT_MM : FITNESS_RMS_FAIL_MM)
             << "mm max_limit=" << (calibrationBootstrap17 ? BOOTSTRAP17_MAX_RESIDUAL_MM : FITNESS_MAX_RES_FAIL_MM) << "mm");
    return true;
}

/*
* This function takes a single measurement and adjusts the frame dimensions to find a valid frame size that matches the measurement
* Uses the algorithm described in https://math.stackexchange.com/questions/5013127/find-square-size-from-inscribed-triangles?noredirect=1#comment10752043_5013127 for calculating square size from distances to vertices
*/
bool Calibration::adjustFrameSizeToMatchFirstMeasurement() {
    const auto& measurements = measurementState.samples;
    //Get the last measurements
    // samples[0] 的原始顺序是 {TL, TR, BL, BR}（measurementToXYPlane 的 belt 顺序）。
    // SquareCalculation::calculateSquareSideLength(a,b,c,d) 使用 heron 分解，
    // 要求 a,b,c,d 按绕框顺序（相邻顶点）传入，即 TL -> TR -> BR -> BL。
    // 因此这里把 BL 与 BR 对调：a=TL, b=TR, c=BR, d=BL。
    const double tlLen = measurements[0][0];  // distance to TL (a)
    const double trLen = measurements[0][1];  // distance to TR (b)
    const double brLen = measurements[0][3];  // distance to BR (c)
    const double blLen = measurements[0][2];  // distance to BL (d)

    // Use the Stack Exchange algorithm to compute the square side length
    // The algorithm works for any interior point E inside the square
    double L = SquareCalculation::calculateSquareSideLength(tlLen, trLen, brLen, blLen);

    if (!std::isfinite(L) || L < 500.0 || L > 5500.0) {  // Sanity check on square size
        log_error("Unable to adjust frame size. Calculated size " << L << "mm is outside reasonable range");
        return false;
    }

    //Adjust the frame size to match the computed size
    auto kinematics = getKinematics();
    if (!kinematics) {
        log_error("adjustFrameSizeToMatchFirstMeasurement: MaslowKinematics not available");
        return false;
    }

    // Update the frame size in the MaslowKinematics system
    kinematics->setFrameSize(L);

    log_info("Frame size successfully adjusted to: " << L << " x " << L);
    return true;
}

//non-blocking delay, just pauses everything for specified time
void Calibration::hold(unsigned long time) {
    holdTime  = time;
    holding   = true;
    holdTimer = millis();
}

//Print calibration grid
// void Calibration::printCalibrationGrid() {
//     for (int i = 0; i <= pointCount; i++) {
//         log_info("Point " << i << ": " << calibrationGrid[i][0] << ", " << calibrationGrid[i][1]);
//     }
//     log_info("Max value for pointCount: " << pointCount);

//     for(int i = 0; i < recomputeCount; i++){
//         log_info("Recompute point: " << recomputePoints[i]);
//     }

//     log_info("Times to recompute: " << recomputeCount);

// }

//------------------------------------------------------
//------------------------------------------------------ Utility Functions
//------------------------------------------------------

//This function is used for release tension...is this function still needed?
void Calibration::comply() {
    complyCallTimer = millis();
    retracting[_TL] = false;
    retracting[_TR] = false;
    retracting[_BL] = false;
    retracting[_BR] = false;
    for (int arm = _TL; arm < ARM_COUNT; arm++) {
        Maslow.axis[arm].reset();  //This just resets the thresholds for pull tight
    }
}

// Direction from maslow current coordinates to the target coordinates
int Calibration::get_direction(double x, double y, double targetX, double targetY) {
    int direction = UP;

    if (targetX - x > 1) {
        direction = RIGHT;
    } else if (targetX - x < -1) {
        direction = LEFT;
    } else if (targetY - y > 1) {
        direction = UP;
    } else if (targetY - y < -1) {
        direction = DOWN;
    }

    return direction;
}

// Function to allocate memory for calibration arrays
void Calibration::allocateCalibrationMemory() {
    if (calibrationGrid == nullptr) {  //Check to prevent realocating
        calibrationGrid = new float[CALIBRATION_GRID_SIZE_MAX][2]{};
    }
    if (calibration_data == nullptr) {
        calibration_data = new float*[CALIBRATION_GRID_SIZE_MAX]{};
        for (int i = 0; i < CALIBRATION_GRID_SIZE_MAX; ++i) {
            calibration_data[i] = new float[4]{};
        }
    }
}

// Function to deallocate memory for calibration arrays
void Calibration::deallocateCalibrationMemory() {
    delete[] calibrationGrid;
    calibrationGrid = nullptr;
    if (calibration_data != nullptr) {
        for (int i = 0; i < CALIBRATION_GRID_SIZE_MAX; ++i) {
            delete[] calibration_data[i];
        }
        delete[] calibration_data;
        calibration_data = nullptr;
    }
}

void Calibration::resetMeasurementState() {
    measurementState = MeasurementState{};
    resetHorizontalSampling();
    horizontalSamplingReferenceInvalid = false;
    for (int arm = 0; arm < ARM_COUNT; ++arm) horizontalTight[arm] = false;
    horizontalInitialTensionComplete = false;
    horizontalMeasurementFault = false;
    horizontalHoldConflictStart = 0;
    orientationDetectionDone = false;
    orientationDetectTimer = 0;
    holding = false;
}

// Function to reset all calibration state variables to initial values
void Calibration::resetCalibrationState() {
    Maslow.stopMotors();
    if (geometryBeforeCalibration.valid && !keepCalibrationGeometry) {
        if (auto* kinematics = getKinematics()) {
            kinematics->setCalibrationAnchors(geometryBeforeCalibration.tlX, geometryBeforeCalibration.tlY,
                                              geometryBeforeCalibration.trX, geometryBeforeCalibration.trY,
                                              geometryBeforeCalibration.brX);
            extendDist = geometryBeforeCalibration.extendDistance;
            log_info("Find Anchors failure/cancel restored the pre-run geometry");
        }
    }
    geometryBeforeCalibration = GeometrySnapshot{};
    keepCalibrationGeometry = false;
    savedAnchorHoldActive = false;
    applyTensionRecovery = ApplyTensionRecoveryState{};
    resetMeasurementState();
    diagnosticPhase = nullptr;
    diagnosticWaypoint = -1;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) horizontalTight[arm] = false;
    horizontalInitialTensionComplete = false;
    horizontalMeasurementFault = false;
    horizontalHoldConflictStart = 0;
    // Reset calibration progress variables
    waypoint               = 0;
    pointCount             = 0;
    recomputeCountIndex    = 0;
    calibrationInProgress  = false;

    // Reset calibration loop state variables
    calibrationDirection  = UP;    // Default direction
    measurementInProgress = true;  // Start by taking a measurement

    // Reset orientation detection variables so it runs on next calibration
    orientationDetectionDone = false;
    orientationDetectTimer   = 0;

    // Reset fitness tracking so a fresh calibration run starts clean
    previousFitnessRms  = -1.0;
    lastRecomputePassed = false;

    // Deallocate memory if allocated
    deallocateCalibrationMemory();

    log_debug("Find Anchors state reset");
}

//Takes a raw measurement, projects it into the XY plane, then adds the belt end extension and arm length to get the actual distance.
float Calibration::measurementToXYPlane(float measurement, float zHeight) {
    auto kinematics = getKinematics();
    if (!kinematics)
        return 0.0f;

    // Include spoilboard and work thickness in the total Z height to match normal operation
    // This ensures calibration measurements are consistent with actual cutting operations
    float totalZHeight = zHeight + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness();

    // Validate that measurement is sufficient to reach the XY plane at this Z height
    // If totalZHeight >= measurement, the belt would be too short to reach the anchor point
    if (totalZHeight * totalZHeight >= measurement * measurement) {
        log_error("Invalid geometry: belt length " << measurement << " too short for Z height " << totalZHeight);
        return 0.0f;
    }

    float lengthInXY = sqrt(measurement * measurement - totalZHeight * totalZHeight);
    return lengthInXY + kinematics->getBeltEndExtension() +
           kinematics->getArmLength();  //Add the belt end extension and arm length to get the actual distance
}

//Takes an XY plane distance, subtracts the belt end extension and arm length, then calculates the angled belt measurement.
float Calibration::measurementFromXYPlane(float xyPlaneDistance, float zHeight) {
    auto kinematics = getKinematics();
    if (!kinematics)
        return 0.0f;

    // Include spoilboard and work thickness in the total Z height to match normal operation
    // This ensures calibration measurements are consistent with actual cutting operations
    float totalZHeight = zHeight + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness();
    float lengthInXY =
        xyPlaneDistance - kinematics->getBeltEndExtension() - kinematics->getArmLength();  //Subtract the belt end extension and arm length

    // Validate that the XY plane distance is sufficient after subtracting mechanical offsets
    // Negative lengthInXY indicates an invalid configuration (router position too close to anchor)
    if (lengthInXY < 0.0f) {
        log_error("Invalid geometry: XY distance " << xyPlaneDistance << " too short for belt end extension + arm length");
        return 0.0f;
    }

    return sqrt(lengthInXY * lengthInXY + totalZHeight * totalZHeight);  //Calculate the angled belt length
}

/* Calculates and updates the center (X, Y) position based on the coordinates of the four corners
* (top-left, top-right, bottom-left, bottom-right) of a rectangular area. The center is determined
* by finding the intersection of the diagonals of the rectangle.
*/
void Calibration::updateCenterXY() {
    // The MaslowKinematics system handles center calculation automatically
    // We no longer maintain separate center coordinates in the Maslow class
    auto kinematics = getKinematics();
    if (kinematics) {
        // The center is already calculated in MaslowKinematics and accessible via getters
    }
}

// True if all axis were zeroed
bool Calibration::all_axis_homed() {
    return axis_homed[0] && axis_homed[1] && axis_homed[2] && axis_homed[3];
}

// True if all axis were extended
bool Calibration::allAxisExtended() {
    return extended[_TL] && extended[_TR] && extended[_BL] && extended[_BR];
}

bool Calibration::checkOverides() {
    if (TLIOveride || TRIOveride || BLIOveride || BRIOveride || TLOOveride || TROOveride || BLOOveride || BROOveride) {
        return true;
    }
    return false;
}

void Calibration::clearMotorOverrides() {
    TLIOveride = false;
    TRIOveride = false;
    BLIOveride = false;
    BRIOveride = false;
    TLOOveride = false;
    TROOveride = false;
    BLOOveride = false;
    BROOveride = false;
}

void Calibration::setSafety(bool state) {
    safetyOn = state;
}

//------------------------------------------------------
//------------------------------------------------------ Motor Overides
//------------------------------------------------------

//These are used to force one motor to rotate
void Calibration::TLI() {
    TLIOveride   = true;
    overideTimer = millis();
}
void Calibration::TRI() {
    TRIOveride   = true;
    overideTimer = millis();
}
void Calibration::BLI() {
    BLIOveride   = true;
    overideTimer = millis();
}
void Calibration::BRI() {
    BRIOveride   = true;
    overideTimer = millis();
}
void Calibration::TLO() {
    TLOOveride   = true;
    overideTimer = millis();
}
void Calibration::TRO() {
    TROOveride   = true;
    overideTimer = millis();
}
void Calibration::BLO() {
    BLOOveride   = true;
    overideTimer = millis();
}
void Calibration::BRO() {
    BROOveride   = true;
    overideTimer = millis();
}

/*
* This function is used to manuall force the motors to move for a fraction of a second to clear jams
*/
void Calibration::handleMotorOverides() {
    const auto pulse = [&](bool& active, int arm, const char* label, bool inward) {
        if (!active) return;
        auto& belt = Maslow.axis[arm];
        if (millis() - overideTimer < 200) {
            if (inward) belt.fullIn();
            else belt.fullOut();
        } else {
            active = false;
            belt.stop();
            log_info("单轴" << (inward ? "收带" : "放带") << " | " << label << " | 脉冲结束，带长 "
                     << belt.getPosition() << " mm");
        }
    };
    pulse(TLIOveride, _TL, "左上(TL)", true);
    pulse(BRIOveride, _BR, "右下(BR)", true);
    pulse(TRIOveride, _TR, "右上(TR)", true);
    pulse(BLIOveride, _BL, "左下(BL)", true);
    pulse(TLOOveride, _TL, "左上(TL)", false);
    pulse(BROOveride, _BR, "右下(BR)", false);
    pulse(TROOveride, _TR, "右上(TR)", false);
    pulse(BLOOveride, _BL, "左下(BL)", false);
}

/*
 * Detects the orientation (horizontal vs vertical) of the machine
 * by measuring TL and TR belt extension under gravity.
 * Returns true when detection is complete.
 */
bool Calibration::detectOrientation() {
    if (calibrationBootstrap17) {
        if (!orientationDetectionDone) {
            log_info("Find Anchors bootstrap17: using configured " << (orientation == VERTICAL ? "VERTICAL" : "HORIZONTAL") << " orientation");
            orientationDetectionDone = true;
        }
        return true;
    }
    const unsigned long STARTUP_DELAY_MS                = 50;    // Delay before starting test to ensure stable starting position
    const unsigned long ORIENTATION_DETECT_DURATION_MS  = 1500;  // Duration in ms to run orientation detection test (1.5 seconds)
    const float         ORIENTATION_DETECT_THRESHOLD_MM = 35.0;  // Minimum extension in mm to detect vertical orientation
    const int           ORIENTATION_DETECT_SPEED        = 716;   // PWM speed for motors (70% of max 1023)
    const unsigned long MOTOR_SETTLING_PAUSE_MS         = 500;   // Pause duration after retraction to allow motors to settle

    // Track whether the settling pause has completed
    bool& settlingCompleted = measurementState.settlingCompleted;

    // If settling has already completed, return true immediately on subsequent calls
    // This prevents re-running detection on subsequent calibration_loop iterations
    if (settlingCompleted) {
        return true;
    }

    // Initialize timer on first call
    if (orientationDetectTimer == 0) {
        orientationDetectTimer = millis();
        settlingCompleted      = false;  // Reset the flag when starting new detection
    }

    unsigned long elapsedTime = millis() - orientationDetectTimer;

    // Phase 1: Record starting positions (once at beginning)
    if (!orientationDetectionDone && elapsedTime < STARTUP_DELAY_MS) {
        diagnosticStage("orientation_start");
        // Only record and log on first cycle (elapsedTime will be very small)
        if (elapsedTime < 10) {  // First few milliseconds only
            tlStartPosition = Maslow.axis[_TL].getPosition();
            trStartPosition = Maslow.axis[_TR].getPosition();
        }
        return false;
    }

    // Phase 2: Actively drive TL and TR motors outward at 70% speed for 1.5 seconds
    // BL and BR motors are kept stopped (not powered)
    // In vertical orientation, gravity assists and belts extend significantly
    // In horizontal orientation, belts extend minimally despite motor drive
    if (!orientationDetectionDone && elapsedTime >= STARTUP_DELAY_MS && elapsedTime < (STARTUP_DELAY_MS + ORIENTATION_DETECT_DURATION_MS)) {
        diagnosticStage("orientation_extend");
        // Drive TL and TR motors at 70% speed in extend direction
        Maslow.axis[_TL].driveOut(ORIENTATION_DETECT_SPEED);
        Maslow.axis[_TR].driveOut(ORIENTATION_DETECT_SPEED);
        // Ensure BL and BR are stopped
        Maslow.axis[_BL].stop();
        Maslow.axis[_BR].stop();
        return false;
    }

    // Phase 3: Measure extension and return to starting positions
    if (!orientationDetectionDone && elapsedTime >= (STARTUP_DELAY_MS + ORIENTATION_DETECT_DURATION_MS)) {
        double tlCurrentPosition = Maslow.axis[_TL].getPosition();
        double trCurrentPosition = Maslow.axis[_TR].getPosition();

        double tlExtension  = tlCurrentPosition - tlStartPosition;
        double trExtension  = trCurrentPosition - trStartPosition;
        double avgExtension = (tlExtension + trExtension) / 2.0;

        // Determine orientation based on extension amount
        bool detectedOrientation = HORIZONTAL;
        if (avgExtension > ORIENTATION_DETECT_THRESHOLD_MM) {
            detectedOrientation = VERTICAL;
            log_info("Detected VERTICAL orientation (extension > " << ORIENTATION_DETECT_THRESHOLD_MM << " mm)");
        } else {
            detectedOrientation = HORIZONTAL;
            log_info("Detected HORIZONTAL orientation (extension <= " << ORIENTATION_DETECT_THRESHOLD_MM << " mm)");
        }

        // Update the calibration object's orientation
        // This will be reflected in the Maslow_vertical configuration parameter
        orientation = detectedOrientation;
        log_info("Orientation set to: " << (orientation == VERTICAL ? "VERTICAL" : "HORIZONTAL")
                                        << " (Maslow_vertical=" << (orientation ? "true" : "false") << ")");

        // Set targets to return to starting positions
        Maslow.axis[_TL].setTarget(tlStartPosition);
        Maslow.axis[_TR].setTarget(trStartPosition);

        log_debug("CALDIAG orientation_return_start TL=" << tlStartPosition << " TR=" << trStartPosition
                 << " TL_now=" << tlCurrentPosition << " TR_now=" << trCurrentPosition);
        diagnosticStage("orientation_return");
        orientationDetectionDone = true;
        return false;
    }

    // Phase 4: Return to starting positions
    if (orientationDetectionDone) {
        // Use PID to return to starting positions
        Maslow.axis[_TL].recomputePID();
        Maslow.axis[_TR].recomputePID();

        double tlCurrentPosition = Maslow.axis[_TL].getPosition();
        double trCurrentPosition = Maslow.axis[_TR].getPosition();

        // Check if we've returned to starting positions (within 5mm tolerance)
        if (fabs(tlCurrentPosition - tlStartPosition) < 5.0 && fabs(trCurrentPosition - trStartPosition) < 5.0) {
            // Phase 5: Power down all motors and pause to allow settling
            // This prevents current spikes when immediately trying to pull belts tight in horizontal orientation
            unsigned long& settlingStartTime = measurementState.settlingStart;

            // Initialize settling timer on first entry to this phase
            if (settlingStartTime == 0) {
                settlingStartTime = millis();
            }

            // Power down all four motors during the settling pause
            for (int arm = _TL; arm < ARM_COUNT; arm++) {
                Maslow.axis[arm].stop();
            }

            // Check if settling pause is complete
            if (millis() - settlingStartTime >= MOTOR_SETTLING_PAUSE_MS) {
                settlingStartTime = 0;     // Reset for next calibration run
                log_debug("CALDIAG orientation_return_complete");
                diagnosticStage("measurement_start");
                settlingCompleted = true;  // Mark settling as complete to prevent re-running detection
                return true;
            }

            return false;  // Continue settling pause
        }
    }

    return false;
}
