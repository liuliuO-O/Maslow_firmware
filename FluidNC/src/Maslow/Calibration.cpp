#include "Calibration.h"
#include "BeltMotionControl.h"
#include "Maslow.h"
#include "../Kinematics/MaslowKinematics.h"
#include "../Serial.h"
#include "../Settings.h"
#include "../System.h"
#include "SquareCalculation.h"
#include <esp_task_wdt.h>
#include <algorithm>
#include <cmath>
#include <new>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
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
    if (newState == RETRACTING || newState == EXTENDING || newState == TAKING_SLACK || newState == CALIBRATION_IN_PROGRESS) {
        String why;
        if (Maslow.failingEncoder(why, newState != RETRACTING, millis()) >= 0) {
            log_error("Cannot start belt operation: " << why.c_str());
            return false;
        }
    }
    log_info("Requesting state change from " << stateNames[currentState].name << " to " << stateNames[newState].name);

    bool success = false;

    switch (newState) {
        case UNKNOWN:  //We can enter unknown from any stable state (the machine is not currently performing an action)
            currentState = UNKNOWN;
            success      = true;
            break;
        case RETRACTING:  //We can enter retracting from any state
            currentState = RETRACTING;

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
                success = true;
                break;
            } else {
                break;
            }
        case EXTENDING:  //We can enter extending from retracted or extended out
            if (currentState == RETRACTED || currentState == EXTENDEDOUT) {
                // 结后估算长度仅用于拒绝明显越界的请求，仍须实测固定段与带路余量。
                if (!Spider::allAllow(Maslow.travel, extendDist)) {
                    log_error("Extend All refused: extend_mm=" << extendDist
                              << " net_mm=" << BeltMotion::netLength << " check usable length and frame config");
                    return false;
                }
                currentState = EXTENDING;
                Maslow.stop();
                sys.set_state(State::Homing);

                extended[_TL] = false;
                extended[_TR] = false;
                extended[_BL] = false;
                extended[_BR] = false;

                updateCenterXY();  //Why is this needed here?
                // Start the decompression window on each accepted Extend All request.
                extendCallTimer = millis();
                success = true;
                break;
            } else {
                log_info("Cannot extend the belts until they have been retracted");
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
        case TAKING_SLACK:  //We can enter taking slack from extended or ready to cut
            if (currentState == EXTENDEDOUT || currentState == READY_TO_CUT) {
                currentState = TAKING_SLACK;
                tightTrace.reset();
                horizontalStability = {};
                horizontalInitialTensionComplete = horizontalMeasurementFault = false;
                horizontalHoldConflictStart = measurementRun = measurementCriticalCounter = 0;
                for (auto& monitor : tighteningStall) monitor = {};

                //Reset the axis targets at the beginning of taking slack
                Maslow.axis[_TL].setTarget(Maslow.axis[_TL].getPosition());
                Maslow.axis[_TR].setTarget(Maslow.axis[_TR].getPosition());

                retracting[_TL] = false;  //Should be replaced by state now
                retracting[_TR] = false;
                retracting[_BL] = false;
                retracting[_BR] = false;

                for (int arm = _TL; arm < ARM_COUNT; arm++) {
                    Maslow.axis[arm].reset();
                }

                Maslow.x  = 0;
                Maslow.y  = 0;
                takeSlack = true;

                //Alocate the memory to store the measurements in. This is used here because take slack will use the same memory as the calibration
                allocateCalibrationMemory();
                success = true;
                break;
            } else {
                log_info("Cannot take slack until the belts have been extended");
                break;
            }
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
                if (currentState == EXTENDEDOUT || currentState == READY_TO_CUT) {
                    horizontalStability = {};
                    horizontalInitialTensionComplete = horizontalMeasurementFault = false;
                    horizontalHoldConflictStart = 0;
                    tightTrace.reset();
                    if (TightTrace::verbose) log_info("TIGHTTRACE v1 dt=10ms window=500ms fields=ms,pos_um,tgt_um,cmd,drive,adc");
                    diagnosticPhase = nullptr;
                    diagnosticWaypoint = -1;
                    diagnosticRun = -1;
                    horizontalTightMask = 0;
                    diagnosticCurrentThreshold = 0;
                    diagnosticPhaseStart = diagnosticLastLog = millis();
                    for (int arm = 0; arm < ARM_COUNT; ++arm)
                        diagnosticEncoderBaseline[arm] = Maslow.axis[arm].getEncoderReadFailures();
                    log_info("CALDIAG snapshots 3000ms; horizontal 6 x 750ms stable windows, retain last 4; "
                             "snap fields: pos/tgt=mm pwm=output adc=10-sample avg enc=encoder read failures");
                    measurementRun = 0;
                    measurementCriticalCounter = 0;
                    for (auto& monitor : tighteningStall) monitor = {};
                    waypoint            = 0;
                    recomputeCountIndex = 0;
                    previousFitnessRms  = -1.0;
                    lastRecomputePassed = false;
                }

                currentState = CALIBRATION_IN_PROGRESS;

                //Reset the axis targets at the beginning of calibration
                Maslow.axis[_TL].setTarget(Maslow.axis[_TL].getPosition());
                Maslow.axis[_TR].setTarget(Maslow.axis[_TR].getPosition());

                sys.set_state(State::Homing);

                //If we are at the first point we need to generate the grid before we can start
                if (waypoint == 0) {
                    // Initialize calibration loop state for fresh start
                    calibrationDirection     = UP;
                    measurementInProgress    = true;
                    orientationDetectionDone = false;  // Reset orientation detection flag for new calibration
                    orientationDetectTimer   = 0;      // Reset timer so detection starts fresh

                    if (!generate_calibration_grid()) {  //Fail out if the grid cannot be generated
                        resetCalibrationState();
                        requestStateChange(EXTENDEDOUT);
                        return false;
                    }
                }
                //We have just finished the first six points and have updated anchor locations so it's time to generate the grid again
                //if the user has selected for it to be generated automatically
                if (waypoint == 6 && calibration_grid_width_mm_X == 0 && calibration_grid_height_mm_Y == 0) {
                    if (!generate_calibration_grid()) {  //Fail out if the grid cannot be generated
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
                if (!kinematics) {
                    abortBeltOperation("Missing Maslow kinematics");
                    return false;
                }

                // Get current Z position to accurately convert measurements to XY plane
                float* mpos     = get_mpos();
                float  currentZ = kinematics->dynamicZ(mpos[2]);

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

                    log_info("Setting motor positions from hardware readings:");
                    log_info("TL: " << beltLength[_TL] << " TR: " << beltLength[_TR] << " BL: " << beltLength[_BL]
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
                log_info("Cannot start Find Anchors until the belts have been extended");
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

                log_info("Synchronizing motor positions for READY_TO_CUT:");
                log_info("TL: " << beltLength[_TL] << " TR: " << beltLength[_TR] << " BL: " << beltLength[_BL]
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
        log_info("Succeeded");
    }

    printCurrentState();

    return success;
}

void Calibration::serviceTightTrace() {
    if (!TightTrace::verbose || !tightTrace.active()) return;
    char line[224];
    if (tightTrace.service(Maslow.axis, millis(), line, sizeof(line))) {
        log_info(line);
    }
}

// 阶段切换时仅输出一行摘要，不改变控制状态。
void Calibration::diagnosticStage(const char* stage) {
    if (!calibrationInProgress || currentState != CALIBRATION_IN_PROGRESS) return;
    if (diagnosticPhase && strcmp(diagnosticPhase, stage) == 0) return;
    const bool traceBelts = orientation == HORIZONTAL;
    if (traceBelts && diagnosticPhase && strcmp(diagnosticPhase, "horizontal_initial_tighten") == 0
        && (strcmp(stage, "horizontal_hold") == 0 || strcmp(stage, "horizontal_measure_bottom") == 0)) {
        diagnosticBeltChange("tightened");
    }
    diagnosticPhase = stage;
    diagnosticPhaseStart = diagnosticLastLog = millis();
    // 阶段切换输出短摘要，水平各点另记带长变化。
    log_info("CALDIAG stage=" << stage << " wp=" << waypoint << " run=" << diagnosticRun);
    if (traceBelts && (strcmp(stage, "move") == 0 || strcmp(stage, "horizontal_initial_tighten") == 0)) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm) diagnosticBeltStart[arm] = Maslow.axis[arm].getPosition();
        diagnosticBeltChange("start");
    }
}

// 相对本阶段起点的编码器带长变化，正值为放长。平均 ADC 复用现有缓存。
void Calibration::diagnosticBeltChange(const char* event) {
    if (!calibrationInProgress || currentState != CALIBRATION_IN_PROGRESS || !diagnosticPhase) return;
    auto& tl = Maslow.axis[_TL];
    auto& tr = Maslow.axis[_TR];
    auto& bl = Maslow.axis[_BL];
    auto& br = Maslow.axis[_BR];
    log_info("CALDIAG belt stage=" << diagnosticPhase << " wp=" << waypoint << " event=" << event
             << " t=" << static_cast<uint32_t>(millis() - diagnosticPhaseStart) << " fields=delta_mm,adc_avg"
             << " TL=" << tl.getPosition() - diagnosticBeltStart[_TL] << "," << tl.getMotorCurrent()
             << " TR=" << tr.getPosition() - diagnosticBeltStart[_TR] << "," << tr.getMotorCurrent()
             << " BL=" << bl.getPosition() - diagnosticBeltStart[_BL] << "," << bl.getMotorCurrent()
             << " BR=" << br.getPosition() - diagnosticBeltStart[_BR] << "," << br.getMotorCurrent());
}

// 每 3000 ms 输出一行四轴合并快照，仅读取现有状态，不改变控制。
void Calibration::diagnosticSnapshot() {
    diagnosticLastLog = millis();
    // 轴序固定为 TL/TR/BL/BR（0..3），与日志标签一致
    auto& tl = Maslow.axis[0];
    auto& tr = Maslow.axis[1];
    auto& bl = Maslow.axis[2];
    auto& br = Maslow.axis[3];
    log_info("CALDIAG snap stage=" << (diagnosticPhase ? diagnosticPhase : "start") << " wp=" << waypoint
             << " run=" << diagnosticRun << " t=" << static_cast<uint32_t>(diagnosticLastLog - diagnosticPhaseStart)
             << " tight=" << horizontalTightMask << " thr=" << diagnosticCurrentThreshold
             << " | TL pos=" << tl.getPosition() << " tgt=" << tl.getTarget() << " pwm=" << tl.getMotorPower()
             << " adc=" << tl.getMotorCurrent() << " enc=" << (tl.getEncoderReadFailures() - diagnosticEncoderBaseline[0])
             << " | TR pos=" << tr.getPosition() << " tgt=" << tr.getTarget() << " pwm=" << tr.getMotorPower()
             << " adc=" << tr.getMotorCurrent() << " enc=" << (tr.getEncoderReadFailures() - diagnosticEncoderBaseline[1])
             << " | BL pos=" << bl.getPosition() << " tgt=" << bl.getTarget() << " pwm=" << bl.getMotorPower()
             << " adc=" << bl.getMotorCurrent() << " enc=" << (bl.getEncoderReadFailures() - diagnosticEncoderBaseline[2])
             << " | BR pos=" << br.getPosition() << " tgt=" << br.getTarget() << " pwm=" << br.getMotorPower()
             << " adc=" << br.getMotorCurrent() << " enc=" << (br.getEncoderReadFailures() - diagnosticEncoderBaseline[3]));
}

// 仅记录诊断信息，不改变控制状态。
void Calibration::diagnosticUpdate() {
    if (!calibrationInProgress || currentState != CALIBRATION_IN_PROGRESS) return;
    if (diagnosticWaypoint != waypoint) {
        diagnosticWaypoint = waypoint;
        diagnosticPhase = nullptr;
        diagnosticPhaseStart = millis();
    }
    if (millis() - diagnosticLastLog >= 3000UL) {
        diagnosticSnapshot();
        if (orientation == HORIZONTAL && waypoint <= 5 && diagnosticPhase
            && (strcmp(diagnosticPhase, "move") == 0 || strcmp(diagnosticPhase, "horizontal_initial_tighten") == 0)) {
            diagnosticBeltChange("periodic");
        }
    }
}

// -Maslow homing loop. This is used whenver any of the homing funcitons are active (belts extending or retracting)
bool Calibration::beltOperationActive() const {
    return currentState == RETRACTING || currentState == EXTENDING || currentState == TAKING_SLACK ||
           currentState == CALIBRATION_IN_PROGRESS || currentState == RELEASE_TENSION;
}

// 带长操作异常退出时清除参考，保留控制器报警状态。
bool Calibration::abortBeltOperation(const String& why) {
    if (!beltOperationActive()) return false;
    Maslow.stopMotors();
    Maslow.resetUpdateWatchdog();
    log_error("Belt operation stopped: " << why.c_str() << "; Retract All after feedback recovers");
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        retracting[arm] = false;
        extended[arm] = false;
        Maslow.axis[arm].reset();
        Maslow.axis[arm].resetPID();
    }
    clearMotorOverrides();
    resetCalibrationState();
    requestStateChange(UNKNOWN);
    if (sys.state() != State::Alarm && sys.state() != State::ConfigAlarm)
        sys.set_state(State::Idle);
    Maslow.markBeltPositionsStale();
    Maslow.resetUpdateWatchdog();
    return true;
}

void Calibration::home() {
    switch (currentState) {
        case RETRACTING:
            //run all the retract functions untill we hit the current limit
            if (retracting[_TL]) {
                if (Maslow.axis[_TL].retract()) {
                    retracting[_TL] = false;
                    axis_homed[0]   = true;
                    extended[_TL]   = false;
                }
                if (Maslow.axis[_TL].retractRefusal().length()) {
                    abortBeltOperation(String("Top Left: ") + Maslow.axis[_TL].retractRefusal());
                    return;
                }
            }
            if (retracting[_TR]) {
                if (Maslow.axis[_TR].retract()) {
                    retracting[_TR] = false;
                    axis_homed[1]   = true;
                    extended[_TR]   = false;
                }
                if (Maslow.axis[_TR].retractRefusal().length()) {
                    abortBeltOperation(String("Top Right: ") + Maslow.axis[_TR].retractRefusal());
                    return;
                }
            }
            if (retracting[_BL]) {
                if (Maslow.axis[_BL].retract()) {
                    retracting[_BL] = false;
                    axis_homed[2]   = true;
                    extended[_BL]   = false;
                }
                if (Maslow.axis[_BL].retractRefusal().length()) {
                    abortBeltOperation(String("Bottom Left: ") + Maslow.axis[_BL].retractRefusal());
                    return;
                }
            }
            if (retracting[_BR]) {
                if (Maslow.axis[_BR].retract()) {
                    retracting[_BR] = false;
                    axis_homed[3]   = true;
                    extended[_BR]   = false;
                }
                if (Maslow.axis[_BR].retractRefusal().length()) {
                    abortBeltOperation(String("Bottom Right: ") + Maslow.axis[_BR].retractRefusal());
                    return;
                }
            }

            //Once the limits are hit switch to the next state
            if (!retracting[_TL] && !retracting[_BL] && !retracting[_BR] && !retracting[_TR]) {
                requestStateChange(RETRACTED);
            }

            break;
        case EXTENDING:
            // Decompress the belts in sequence during the first 700 ms.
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
                    log_info("All belts extended to " << extendDist << "mm");
                    requestStateChange(EXTENDEDOUT);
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
    try {
        serviceCalibrationWatchdogs(true);

        if (measurementCount <= 0) {
            log_error("Find Anchors recompute failed: no measurements available");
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
            measurements.push_back({ calibration_data[i][0], calibration_data[i][1], calibration_data[i][2], calibration_data[i][3] });
        }

        // Capture initial anchor estimates for retry perturbations
        const double tlX0 = kinematics->getTlX();
        const double tlY0 = kinematics->getTlY();
        const double trX0 = kinematics->getTrX();
        const double trY0 = kinematics->getTrY();
        const double brX0 = kinematics->getBrX();
        log_info("CALDIAG fit_start points=" << measurementCount << " tl=(" << tlX0 << "," << tlY0 << ") tr=(" << trX0 << ","
                                              << trY0 << ") brX=" << brX0);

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

            std::vector<double> bestParams = params;
            double              bestSSR    = currentSSR;
            double              lambda     = LM_INITIAL_LAMBDA;
            int                 rejections = 0;
            std::vector<double> nextParams;
            std::vector<double> nextResiduals;
            int                 iterationCount = 0;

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

            for (size_t i = 0; i < measurements.size(); i++) {
                const size_t sxIndex = 5 + 2 * i;
                const size_t syIndex = sxIndex + 1;

                double w[5][2];
                double gi[2];
                double v00 = 0.0, v01 = 0.0, v11 = 0.0;
                accumulatePointBlocks(
                    measurements[i], tlX, tlY, trX, trY, brX, params[sxIndex], params[syIndex], u, ga, w, gi, v00, v01, v11);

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

            if (nextSSR < currentSSR) {
                params = std::move(nextParams);
                residuals = std::move(nextResiduals);
                currentSSR = nextSSR;
                lambda = std::max(lambda * LM_LAMBDA_DECREASE, 1e-12);
                rejections = 0;

                if (currentSSR < bestSSR) {
                    bestSSR = currentSSR;
                    bestParams = params;
                }

                double anchorStepNorm = 0.0;
                for (int i = 0; i < 5; i++) {
                    anchorStepNorm += anchorStep[i] * anchorStep[i];
                }
                if (std::sqrt(anchorStepNorm) < LM_CONVERGENCE_THRESHOLD) {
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
            const bool thisConverged = (rejections <= LM_MAX_REJECTIONS) && (lambda < LM_LAMBDA_OVERFLOW);
            log_debug("Find Anchors LM attempt=" << attempt << " iterations=" << iterationCount
                                                 << " bestSSR=" << bestSSR << " converged=" << thisConverged);

            if (bestSSR < globalBestSSR) {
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

        if (!fit.converged || fit.rms > FITNESS_RMS_FAIL_MM || fit.maxResidual > FITNESS_MAX_RES_FAIL_MM) {
            // 失败时也输出候选锚点和有符号残差，定位几何偏差；原有验收门槛不变。
            log_info("CALDIAG fit_rejected points=" << measurementCount << " rms=" << fit.rms << " max=" << fit.maxResidual
                                                  << " converged=" << fit.converged << " perAnchor=[" << fit.rmsPerAnchor[0] << ","
                                                  << fit.rmsPerAnchor[1] << "," << fit.rmsPerAnchor[2] << "," << fit.rmsPerAnchor[3]
                                                  << "] tl=(" << globalBestParams[0] << "," << globalBestParams[1] << ") tr=("
                                                  << globalBestParams[2] << "," << globalBestParams[3] << ") brX=" << globalBestParams[4]);
            for (int i = 0; i < measurementCount; ++i) {
                serviceCalibrationWatchdogs(true);
                log_info("CALDIAG fit_residual wp=" << i << " x=" << globalBestParams[5 + 2 * i]
                                                   << " y=" << globalBestParams[6 + 2 * i] << " TL=" << finalRes[4 * i]
                                                   << " TR=" << finalRes[4 * i + 1] << " BL=" << finalRes[4 * i + 2]
                                                   << " BR=" << finalRes[4 * i + 3]);
            }
        }
        // Gate 1: convergence
        if (!fit.converged) {
            log_error("Find Anchors fit failed: LM did not converge after retries - the math solver stalled; try calibrating again");
            return false;
        }

        // Gate 2: overall RMS
        if (fit.rms > FITNESS_RMS_FAIL_MM) {
            log_error("Find Anchors fit failed: rms=" << fit.rms << "mm exceeds limit " << FITNESS_RMS_FAIL_MM << "mm");
            return false;
        }

        // Gate 3: max residual — find worst anchor/measurement index for the log
        if (fit.maxResidual > FITNESS_MAX_RES_FAIL_MM) {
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
                                                              << " measurement=" << worstI << " (limit " << FITNESS_MAX_RES_FAIL_MM << "mm)");
            return false;
        }

        // ── All gates passed: log fitness and persist ─────────────────────────
        log_info("Find Anchors fit: rms=" << fit.rms << "mm max=" << fit.maxResidual << "mm"
                                          << " perAnchor=[" << fit.rmsPerAnchor[0] << "," << fit.rmsPerAnchor[1] << ","
                                          << fit.rmsPerAnchor[2] << "," << fit.rmsPerAnchor[3] << "]mm"
                                          << " converged=" << fit.converged);

        if (!kinematics->setCalibrationAnchors(globalBestParams[0], globalBestParams[1], globalBestParams[2],
                                                 globalBestParams[3], globalBestParams[4])) {
            log_error("Find Anchors fit failed: invalid frame geometry");
            lastRecomputePassed = false;
            return false;
        }
        previousFitnessRms  = fit.rms;
        lastRecomputePassed = true;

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
    const float     zPos         = kinematics->dynamicZ(get_mpos()[2]);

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
        if (!Maslow.travel[arm].allows(beltLength[arm]) || !std::isfinite(distanceToAnchor[arm]) || distanceToAnchor[arm] <= extension) {
            log_error("Find Anchors completed, but invalid anchor distance prevented updating " << M << "_Extend_Dist");
            return false;
        }
    }

    const float trBlDiagonalAverage   = 0.5f * (distanceToAnchor[_TR] + distanceToAnchor[_BL]);
    const float tlBrDiagonalAverage   = 0.5f * (distanceToAnchor[_TL] + distanceToAnchor[_BR]);
    const float longestDiagonalAverage = std::max(trBlDiagonalAverage, tlBrDiagonalAverage);

    const float computedExtendDistance = longestDiagonalAverage + safetyMargin - extension;
    if (!Spider::allAllow(Maslow.travel, computedExtendDistance)) {
        log_error("Find Anchors completed, but computed " << M << "_Extend_Dist is invalid");
        return false;
    }

    extendDist = computedExtendDistance;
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
            const bool extendOK = updateExtendDistanceFromAnchors();
            if (!extendOK) {
                log_error("Find Anchors completed, but failed to update " << M << "_Extend_Dist");
            }

            char saveCommand[] = "$CO";
            const Error saveResult = extendOK ? execute_line(saveCommand, allChannels, WebUI::AuthenticationLevel::LEVEL_ADMIN)
                                              : Error::ConfigurationInvalid;
            if (saveResult != Error::Ok) {
                log_error("Find Anchors config save failed or skipped, code=" << static_cast<int>(saveResult));
                log_error("CALRESULT fit=1 extend=" << extendOK << " saved=0 ready=0");
                resetCalibrationState();
                requestStateChange(EXTENDEDOUT);
                return;
            }

            //Reset all of the calibration variables to the defaults so that calibration can be run again
            resetCalibrationState();
            if (!requestStateChange(READY_TO_CUT)) {
                log_error("CALRESULT fit=1 extend=1 saved=1 ready=0");
                return;
            }
            log_info("CALRESULT fit=1 extend=1 saved=1 ready=1");
            log_info("Find Anchors complete");
            log_info("Calibration complete");  // 兼容当前 WebUI 的完成通知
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
            Maslow.finishMotion();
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
                // 首轮六点拟合成功后，仅重建尚未测量的自动网格。
                if (recomputeCountIndex == 0 && calibration_grid_width_mm_X == 0 && calibration_grid_height_mm_Y == 0) {
                    if (!generate_calibration_grid()) {
                        log_error("Find Anchors could not size the calibration grid from the first estimate");
                        resetCalibrationState();
                        requestStateChange(EXTENDEDOUT);
                        return;
                    }
                }
                recomputeCountIndex++;
            } else if (orientation != HORIZONTAL) {
                // 水平多点连续控制，避免停机等待期间被动底盘和带轮松弛造成拖移。
                hold(150);
            }
        }
    }

    //Move to the next point in the grid
    else {
        if (move_with_slack(calibrationGrid[waypoint - 1][0],
                            calibrationGrid[waypoint - 1][1],
                            calibrationGrid[waypoint][0],
                            calibrationGrid[waypoint][1])) {
            Maslow.finishMotion();
            measurementInProgress = true;
            calibrationDirection  = get_direction(
                calibrationGrid[waypoint - 1][0],
                calibrationGrid[waypoint - 1][1],
                calibrationGrid[waypoint][0],
                calibrationGrid[waypoint][1]);  //This is used to set the order that the belts are pulled tight in the following measurement
            Maslow.x = calibrationGrid[waypoint][0];  //Are these ever used anywhere?
            Maslow.y = calibrationGrid[waypoint][1];
            if (orientation != HORIZONTAL) hold(150);
        } else if (moveStabilizeTimer == 0) {
            // Skip the final settling interval.
            Maslow.recordMotion(MotionDiagnostics::Mode::Move, waypoint, 0x0f);
        }
    }
}

/*
* This function is used to take up the slack in the belts and confirm that the calibration values are resonable
* It is run when the "Apply Tension" button is pressed in the UI
* It does this by retracting the two lower belts and taking a measurement. The machine's position is then calculated 
* from the lenghts of the two upper belts. The lengths of the two lower belts are then compared to their expected calculated lengths
* If the difference is beyond a threshold we know that the stored anchor point locations do not match the real dimensons and and error is thrown
* Returns true when it is finished regardless of result. Otherwise returns false. 
*/
bool Calibration::takeSlackFunc() {
    if (!retractionMonitorInitialized) {
        for (int arm = _TL; arm < ARM_COUNT; arm++) {
            startBeltPosition[arm] = Maslow.axis[arm].getPosition();
        }
        retractionMonitorInitialized = true;
    }

    for (int arm = _TL; arm < ARM_COUNT; arm++) {
        const float retractedAmount = startBeltPosition[arm] - Maslow.axis[arm].getPosition();
        if (applyTensionAllowLimiting && retractedAmount > applyTensionBeltRetractionLimitMm) {
            for (int stopArm = _TL; stopArm < ARM_COUNT; stopArm++) {
                Maslow.axis[stopArm].setTarget(Maslow.axis[stopArm].getPosition());
                Maslow.axis[stopArm].stop();
            }

            log_warn("Maslow Apply Tension retraction warning: Belt "
                     << Maslow.armLabel(arm) << " retracted " << retractedAmount
                     << "mm while applying tension (limit " << applyTensionBeltRetractionLimitMm
                     << "mm). A belt may not be anchored. Continue to keep retracting or Cancel to stop. Reduce Extend Dist or extend Belt Retraction Limit (Options) if Belts Attached to Anchors. Release Tension will allow Approx. 10mm of belt to be released.");

            takeSlackState                = 0;
            retractionMonitorInitialized  = false;
            requestStateChange(EXTENDEDOUT);
            return true;
        }
    }

    //Take a measurement
    if (takeSlackState == 0) {
        if (take_measurement_avg_with_check(
                0, UP)) {  //We really shouldn't be using the first position to store the data, it should have it's own array

            float x = 0;
            float y = 0;
            if (!computeXYfromLengths(calibration_data[0][0], calibration_data[0][1], x, y)) {
                log_error("Failed to compute XY from lengths");
                retractionMonitorInitialized = false;
                return true;
            }

            auto kinematics = getKinematics();
            if (!kinematics)
            {
                retractionMonitorInitialized = false;
                return true;
            }

            // Get current Z position to accurately compute expected belt lengths
            float* mpos     = get_mpos();
            float  currentZ = kinematics->dynamicZ(mpos[2]);  // Z position from motor position array

            float extension = kinematics->getBeltEndExtension() + kinematics->getArmLength();

            // Compute total vertical distances from each anchor to router (including current Z position)
            float tlTotalZ = (currentZ + kinematics->getTlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
            float trTotalZ = (currentZ + kinematics->getTrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
            float blTotalZ = (currentZ + kinematics->getBlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
            float brTotalZ = (currentZ + kinematics->getBrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());

            //This should use it's own array, this is not calibration data
            float diff[ARM_COUNT];
            diff[_TL] = calibration_data[0][0] - measurementToXYPlane(kinematics->computeTL(x, y, currentZ), tlTotalZ);
            diff[_TR] = calibration_data[0][1] - measurementToXYPlane(kinematics->computeTR(x, y, currentZ), trTotalZ);
            diff[_BL] = calibration_data[0][2] - measurementToXYPlane(kinematics->computeBL(x, y, currentZ), blTotalZ);
            diff[_BR] = calibration_data[0][3] - measurementToXYPlane(kinematics->computeBR(x, y, currentZ), brTotalZ);
            log_info("Center point deviation: TL: " << diff[_TL] << " TR: " << diff[_TR] << " BL: " << diff[_BL] << " BR: " << diff[_BR]);
            constexpr double accurateThreshold = 12.0;
            constexpr double warningThreshold  = 25.0;
            const double      maxDeviation =
                std::max(std::max(std::abs(diff[_TL]), std::abs(diff[_TR])), std::max(std::abs(diff[_BL]), std::abs(diff[_BR])));
            if (maxDeviation > warningThreshold) {
                log_error("Center point deviation over "
                          << warningThreshold << "mm, your coordinate system is not accurate, maybe try running Find Anchors again?");
                //Should we enter an alarm state here to prevent things from going wrong?

                //Reset
                takeSlackState = 0;
                retractionMonitorInitialized = false;
                requestStateChange(EXTENDEDOUT);
                return true;
            } else {
                if (maxDeviation > accurateThreshold) {
                    log_warn("Maslow Apply Tension deviation warning: Anchor point locations are inaccurate and the resulting cuts may not be precise. "
                             "The tension in the belts may also be too high or too low, which can damage the belts. "
                             "Measured center point deviation was " << maxDeviation << "mm.");
                } else {
                    log_info("Center point deviation within " << accurateThreshold << "mm, your coordinate system is accurate");
                }
                takeSlackState = 0;
                takeSlackHoldTimer      = millis();
                retractionMonitorInitialized = false;

                // Instead of setting cartesian position and letting kinematics recalculate motor positions,
                // we need to set the motor positions directly from the measured belt lengths to avoid
                // position synchronization issues between hardware and FluidNC's motion planning system

                // Get current motor position array
                float* mpos     = get_mpos();
                float  currentZ = kinematics->dynamicZ(mpos[2]);

                // Compute total vertical distances from each anchor to router (including current Z position)
                float tlTotalZ = (currentZ + kinematics->getTlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float trTotalZ = (currentZ + kinematics->getTrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float blTotalZ = (currentZ + kinematics->getBlZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());
                float brTotalZ = (currentZ + kinematics->getBrZ() + kinematics->getSpoilboardThickness() + kinematics->getWorkThickness());

                // Convert measured XY plane distances to actual belt lengths for motor positions
                // calibration_data[0] contains measured XY plane distances: [TL, TR, BL, BR]
                float beltLength[ARM_COUNT];
                beltLength[_TL] = measurementFromXYPlane(calibration_data[0][0], tlTotalZ);
                beltLength[_TR] = measurementFromXYPlane(calibration_data[0][1], trTotalZ);
                beltLength[_BL] = measurementFromXYPlane(calibration_data[0][2], blTotalZ);
                beltLength[_BR] = measurementFromXYPlane(calibration_data[0][3], brTotalZ);

                // 校准测量返回 0 表示几何无效，必须在写入任一轴步数前拒绝整组。
                for (int arm = _TL; arm < ARM_COUNT; ++arm) {
                    if (!Maslow.travel[arm].allows(beltLength[arm])) {
                        abortBeltOperation("Invalid measured belt length");
                        return false;
                    }
                }
                // Set motor positions directly from measured belt lengths
                // Axis mapping: A=TL(0), B=TR(1), C=BL(2), D=BR(3), Z=router(4)
                set_motor_steps(0, mpos_to_steps(beltLength[_TL], 0));  // A axis = TL belt
                set_motor_steps(1, mpos_to_steps(beltLength[_TR], 1));  // B axis = TR belt
                set_motor_steps(2, mpos_to_steps(beltLength[_BL], 2));  // C axis = BL belt
                set_motor_steps(3, mpos_to_steps(beltLength[_BR], 3));  // D axis = BR belt
                // Z axis is left unchanged during Apply Tension process

                // Verify that the position was set correctly by reading back from motors
                float* verify_mpos = get_mpos();

                gc_sync_position();  //This updates the Gcode engine with the new position from the stepping engine that we set with set_motor_steps
                plan_sync_position();

                sys.set_state(State::Idle);
                requestStateChange(READY_TO_CUT);
            }
        }
    }

    //Position hold for 2 seconds
    if (takeSlackState == 1) {
        if (millis() - takeSlackHoldTimer > 2000) {
            takeSlackState = 0;
            retractionMonitorInitialized = false;
            return true;
        }
    }

    return false;
}

/*
*Computes the current xy cordinates of the sled based on the lengths of the upper two belts
*/
bool Calibration::computeXYfromLengths(double TL, double TR, float& x, float& y) {
    auto kinematics = getKinematics();
    if (!kinematics)
        return false;

    return Spider::intersectTop({kinematics->getTlX(), kinematics->getTlY()},
                                {kinematics->getTrX(), kinematics->getTrY()}, TL, TR,
                                {kinematics->getCenterX(), kinematics->getCenterY()}, x, y);
}

// 保持轴偏差超过 25 mm 且持续满输出 1.5 秒时停止。
bool Calibration::horizontalHoldConflict() {
    bool conflict = false;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(horizontalTightMask & (1U << arm))) continue;
        if (currentState == TAKING_SLACK && !horizontalStability.active &&
            (!horizontalInitialTensionComplete || arm >= _BL)) continue;
        auto& holdAxis = Maslow.axis[arm];
        conflict |= abs(holdAxis.getTarget() - holdAxis.getPosition()) > 25.0
                 && abs(holdAxis.getDrivePWM()) >= MaslowCalibrationSamplingHold::maxDrivePWM;
    }
    if (!conflict) {
        horizontalHoldConflictStart = 0;
        return false;
    }
    if (horizontalHoldConflictStart == 0) horizontalHoldConflictStart = millis();
    if (millis() - horizontalHoldConflictStart < 1500) return false;
    log_error("Horizontal measurement stopped: a hold axis remained over 25mm from target at maximum PWM");
    const char* labels[] = { "TL", "TR", "BL", "BR" };
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        log_info("CALDIAG hold_conflict axis=" << labels[arm]
                 << " target=" << axis.getTarget() << " actual=" << axis.getPosition()
                 << " pwm=" << axis.getMotorPower());
        axis.stop();
    }
    horizontalMeasurementFault = true;
    return true;
}

// 四轴共用一个稳定窗口。电流仅用于观察，静止张力尚未标定。
bool Calibration::horizontalStable(int waypoint, int run) {
    constexpr uint32_t stableMs = 750;
    constexpr uint32_t timeoutMs = 5000;
    constexpr double maxSpanMm = 0.5;
    auto& state = horizontalStability;
    const uint32_t now = millis();
    const bool first = !state.active;
    if (first) {
        state.active = true;
        state.start = state.window = state.lastLog = now;
    }

    bool valid = true;
    bool saturated = false;
    const bool newWindow = !state.windowValid;
    bool reset = newWindow || now - state.lastObservation > 100U;
    state.lastObservation = now;
    double span[ARM_COUNT] = {};
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        const double position = axis.getPosition();
        valid &= axis.encoderFeedbackFresh(now) && std::isfinite(position);
        // 水平找锚只记录满输出偏差，应用张力仍使用原判据。
        saturated |= std::abs(axis.getDrivePWM()) >= MaslowCalibrationSamplingHold::maxDrivePWM && std::abs(position - axis.getTarget()) > maxSpanMm;
        if (!state.windowValid) state.minimum[arm] = state.maximum[arm] = position;
        state.minimum[arm] = std::min(state.minimum[arm], position);
        state.maximum[arm] = std::max(state.maximum[arm], position);
        span[arm] = state.maximum[arm] - state.minimum[arm];
        reset |= span[arm] > maxSpanMm;
    }
    // 独立的严重保长冲突保护仍生效。
    state.windowValid = valid && horizontalHoldConflictStart == 0
        && (currentState == CALIBRATION_IN_PROGRESS || !saturated);
    const bool sampleDue = state.windowValid && !reset && now - state.window >= stableMs;
    const bool timeout = !sampleDue && now - state.start >= timeoutMs;
    if (first || (sampleDue && run == 5) || timeout || now - state.lastLog >= 2000U ||
        (TightTrace::verbose && (sampleDue || now - state.lastLog >= 250U))) {
        state.lastLog = now;
        // 每轴依次为相对锁定目标的带长变化、窗口极差、平均 ADC、驱动 PWM。
        log_info("CALDIAG hold wp=" << waypoint << " run=" << run << " ms=" << now - state.start
                 << " stable_ms=" << now - state.window << " valid=" << valid << " ready=" << sampleDue
                 << " conflict=" << (horizontalHoldConflictStart != 0) << " saturated=" << saturated
                 << " sample=" << sampleDue << " fields=delta_mm,span_mm,adc_avg,drive");
        const char* labels[] = { "TL", "TR", "BL", "BR" };
        if (timeout || saturated || TightTrace::verbose) for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            auto& axis = Maslow.axis[arm];
            log_info("CALDIAG hold wp=" << waypoint << " run=" << run << " ms=" << now - state.start
                     << " " << labels[arm] << "=" << axis.getPosition() - axis.getTarget()
                     << "," << span[arm] << "," << axis.getMotorCurrent() << "," << axis.getDrivePWM());
        }
    }
    if (timeout) {
        log_error("Horizontal measurement stopped: stable sampling timed out after 5000ms");
        Maslow.stopMotors();
        horizontalMeasurementFault = true;
        return false;
    }
    if (reset || !state.windowValid) {
        // 窗间正常切换保留快照，窗内中断则作废本组，不重复施力。
        if (measurementRun > 0 && (!newWindow || !state.windowValid)) {
            log_info("CALDIAG sample_reset wp=" << waypoint << " discarded=" << measurementRun);
            measurementRun = 0;
        }
        state.window = now;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            state.minimum[arm] = state.maximum[arm] = Maslow.axis[arm].getPosition();
        }
    }
    if (sampleDue) {
        state.windowValid = false;
        state.start = now;
    }
    return sampleDue;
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
 * - Find Anchors locks each taut belt immediately. Apply Tension keeps its two-stage pull.
 *
 * @param result The array to store the measurement result.
 * @param dir The direction of the last move (UP, DOWN, LEFT, RIGHT). This is used to decide which belts to tighten first
 * @param run Sample index (0-5).
 * @param current The current threshold for pulling belts tight.
 * @param waypoint The waypoint number being measured (0 = first waypoint).
 * @return True when the measurement is done, false otherwise.
 */
bool Calibration::take_measurement(float result[4], int dir, int run, int current, int waypoint) {
    serviceCalibrationWatchdogs(false);
    diagnosticRun = run;
    diagnosticCurrentThreshold = current;

    const bool findAnchors = currentState == CALIBRATION_IN_PROGRESS;
    const bool horizontal = orientation == HORIZONTAL;
    // Monitor full-output stalls during both horizontal operations.
    auto pullTight = [&](MotorUnit& axis) {
        if (horizontalMeasurementFault) return false;
        // 水平找锚沿用官方随机递增和判紧停机，随后由保长环接管。
        const bool retainLoad = horizontal ? !findAnchors : findAnchors;
        const bool tight = axis.pull_tight(current, retainLoad);
        if (!findAnchors && !horizontal) return tight;

        const int arm = static_cast<int>(&axis - Maslow.axis);
        auto& monitor = tighteningStall[arm];
        const uint32_t now = millis();
        const double pwm = axis.getMotorPower();
        const double position = axis.getPosition();
        if (tight || std::abs(pwm) < 1000.0 || !axis.encoderFeedbackFresh(now) || !std::isfinite(position)) {
            monitor = {};
            return tight;
        }

        // A new window starts after motion, a break in observations or a drop in output.
        if (!monitor.active || now - monitor.last > 100U ||
            std::max(monitor.maximum, position) - std::min(monitor.minimum, position) > 0.5) {
            monitor = { true, now, now, position, position };
            return false;
        }
        monitor.last = now;
        monitor.minimum = std::min(monitor.minimum, position);
        monitor.maximum = std::max(monitor.maximum, position);
        if (now - monitor.since < 2000U) return false;

        const double adc = axis.getMotorCurrent();
        const char* labels[] = { "TL", "TR", "BL", "BR" };
        horizontalMeasurementFault = true;
        Maslow.stopMotors();
        log_error("CALDIAG tightening_stall axis=" << labels[arm] << " wp=" << waypoint << " run=" << run
                  << " pwm=" << pwm << " adc_avg=" << adc << " threshold_adc=" << current
                  << " span_mm=" << monitor.maximum - monitor.minimum << " elapsed_ms=" << now - monitor.since);
        return false;
    };
    // 已判紧轴由 pull_tight 留下限幅保力，不重启斜坡。
    auto pullWaitingAxis = [&](MotorUnit& axis, bool& tight) {
        if (!horizontalMeasurementFault && (!tight || !findAnchors)) tight = pullTight(axis);
    };
    auto releaseMeasurementLoad = [&](MotorUnit& first, MotorUnit& second) {
        if (currentState == CALIBRATION_IN_PROGRESS) {
            first.stop();
            second.stop();
        }
    };
    if (orientation == VERTICAL) diagnosticStage("measure");

    //Shouldn't this be handled with the same code as below but with the direction set to UP?
    if (orientation == VERTICAL) {
        //first we pull two bottom belts tight one after another, if x<0 we pull left belt first, if x>0 we pull right belt first
        bool& BL_tight = verticalBLTight;
        bool& BR_tight = verticalBRTight;
        Maslow.axis[_TL].recomputePID();
        Maslow.axis[_TR].recomputePID();

        // For the first six measurement points (waypoints 0-5), pull belts sequentially
        // After that, pull belts simultaneously for speed
        if (waypoint <= 5) {
            //On the left side of the sheet we want to pull the left belt tight first
            if (Maslow.x < 0) {
                if (!BL_tight) {
                    if (pullTight(Maslow.axis[_BL])) {
                        BL_tight = true;
                        //log_info("Pulled BL tight");
                    }
                    return false;
                }
                if (!BR_tight) {
                    if (pullTight(Maslow.axis[_BR])) {
                        BR_tight = true;
                        //log_info("Pulled BR tight");
                    }
                    return false;
                }
            }

            //On the right side of the sheet we want to pull the right belt tight first
            else {
                if (!BR_tight) {
                    if (pullTight(Maslow.axis[_BR])) {
                        BR_tight = true;
                        //log_info("Pulled BR tight");
                    }
                    return false;
                }
                if (!BL_tight) {
                    if (pullTight(Maslow.axis[_BL])) {
                        BL_tight = true;
                        //log_info("Pulled BL tight");
                    }
                    return false;
                }
            }
        }
        // For subsequent waypoints (6+), pull both belts simultaneously
        else {
            pullWaitingAxis(Maslow.axis[_BL], BL_tight);
            pullWaitingAxis(Maslow.axis[_BR], BR_tight);
        }

        if (horizontalMeasurementFault) return false;

        //once both belts are pulled, take a measurement
        if (BR_tight && BL_tight) {
            auto kinematics = getKinematics();
            if (!kinematics) {
                if (currentState == CALIBRATION_IN_PROGRESS) {
                    Maslow.stopMotors();
                    horizontalMeasurementFault = true;
                }
                return false;
            }

            // Get current Z position to accurately convert measurements to XY plane
            float* mpos     = get_mpos();
            float  currentZ = kinematics->dynamicZ(mpos[2]);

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
            releaseMeasurementLoad(Maslow.axis[_BL], Maslow.axis[_BR]);
            for (int i = _TL; i < ARM_COUNT; ++i) {
                if (!std::isfinite(result[i]) || result[i] <= 0) {
                    abortBeltOperation("Invalid projected measurement");
                    return false;
                }
            }
            log_info("CALDIAG measurement wp=" << waypoint << " run=" << run
                     << " TL=" << result[_TL] << " TR=" << result[_TR]
                     << " BL=" << result[_BL] << " BR=" << result[_BR]);
            BR_tight  = false;
            BL_tight  = false;
            return true;
        }
        return false;
    }
    else if (orientation == HORIZONTAL) {
        auto& state = horizontalStability;
        const uint32_t now = millis();
        auto fail = [&](const char* reason) {
            Maslow.stopMotors();
            horizontalMeasurementFault = true;
            log_error("CALDIAG horizontal_abort wp=" << waypoint << " run=" << run << " reason=" << reason);
            return false;
        };
        if (!state.started) {
            state.started = true;
            state.pointStart = state.phaseStart = now;
            // 首点没有可继承的约束。其余点先保上两轴，首轮拟合后按来向选轴。
            unsigned holdMask = 0;
            if (findAnchors && waypoint > 0) {
                switch (waypoint <= 5 ? UP : dir) {
                    case UP:    holdMask = (1U << _TL) | (1U << _TR); break;
                    case DOWN:  holdMask = (1U << _BL) | (1U << _BR); break;
                    case LEFT:  holdMask = (1U << _TL) | (1U << _BL); break;
                    case RIGHT: holdMask = (1U << _TR) | (1U << _BR); break;
                    default: return fail("invalid_direction");
                }
            }
            horizontalTightMask = holdMask;
            for (int i = _TL; i < ARM_COUNT; ++i) {
                auto& axis = Maslow.axis[i];
                state.arrival[i] = axis.getPosition();
                if (holdMask & (1U << i)) axis.setTarget(state.arrival[i]);
                else axis.stop();
                axis.reset();
                axis.resetPID();
            }
            if (findAnchors) {
                log_info("CALDIAG pair_hold wp=" << waypoint << " hold_mask=" << holdMask << " ramp=official");
            }
        }
        if (now - state.pointStart >= 60000U) return fail("point_timeout");
        if (!state.active) {
            if (now - state.phaseStart >= 20000U) return fail("tension_timeout");
            const bool bottom = horizontalInitialTensionComplete;
            diagnosticStage(bottom ? "horizontal_measure_bottom" : "horizontal_initial_tighten");
            for (int i = _TL; i < ARM_COUNT; ++i) {
                auto& axis = Maslow.axis[i];
                const double delta = axis.getPosition() - state.arrival[i];
                if (!axis.encoderFeedbackFresh(now) || !std::isfinite(delta)) return fail("invalid_feedback");
                const bool held = horizontalTightMask & (1U << i);
                const bool lostHold = held && std::abs(axis.getPosition() - axis.getTarget()) > 8.0;
                if (findAnchors && (lostHold || (waypoint > 0 && delta > 8.0))) {
                    log_error("CALDIAG drag arm=" << i << " delta_mm=" << delta << " hold_mask=" << horizontalTightMask);
                    return fail("tightening_drag");
                }
            }
            if (TightTrace::verbose) tightTrace.observe(Maslow.axis, now, waypoint, run, bottom);
            for (int i = _TL; i < ARM_COUNT; ++i) {
                auto& axis = Maslow.axis[i];
                if (horizontalTightMask & (1U << i)) continue;
                if (pullTight(axis)) {
                    horizontalTightMask |= 1U << i;
                    if (findAnchors) axis.setTarget(axis.getPosition());
                    if (TightTrace::verbose) tightTrace.trigger(axis, i, millis(), bottom);
                }
                if (horizontalMeasurementFault) return false;
            }
            // 最后一轴判紧后按同一轮实测带长重新保长。进入采样后不再更新目标。
            if (findAnchors && horizontalTightMask == 0x0f) {
                for (auto& axis : Maslow.axis) axis.setTarget(axis.getPosition());
            }
            // 应用张力仍先四轴预紧，再保上两轴、同时复紧下两轴。
            if (!findAnchors && horizontalTightMask == 0x0f) {
                for (int i = _TL; i < ARM_COUNT; ++i) {
                    auto& axis = Maslow.axis[i];
                    axis.setTarget(axis.getPosition());
                    axis.resetPID();
                    axis.reset();
                    if (!bottom && i >= _BL) {
                        axis.stop();
                    }
                }
                if (!bottom) {
                    horizontalTightMask = 3U;
                    horizontalInitialTensionComplete = true;
                    state.phaseStart = now;
                    return false;
                }
            }
        }
        const bool allHeld = horizontalTightMask == 0x0f;
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            if (!(horizontalTightMask & (1U << arm))) continue;
            if (!findAnchors && !allHeld && (!horizontalInitialTensionComplete || arm >= _BL)) continue;
            auto& axis = Maslow.axis[arm];
            auto& control = state.hold[arm];
            if (!axis.encoderFeedbackFresh(now) ||
                !control.update(now - axis.getEncoderFeedbackAge(now), axis.getPosition(), axis.getTarget(), axis.getDrivePWM()))
                return fail("invalid_feedback");
            axis.driveLinear(control.output());
        }
        if (horizontalHoldConflict() || !allHeld) return false;
        diagnosticStage("horizontal_hold");
        Maslow.recordMotion(MotionDiagnostics::Mode::Hold, waypoint, horizontalTightMask);
        if (!state.active) tightTrace.finishRound();  // 锁定后即可分批输出判紧追踪。
        if (!horizontalStable(waypoint, run)) return false;

        auto kinematics = getKinematics();
        if (!kinematics) return fail("kinematics");
        // Get current Z position to accurately convert measurements to XY plane
        float* mpos     = get_mpos();
        float  currentZ = kinematics->dynamicZ(mpos[2]);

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
        if (run == 5 || TightTrace::verbose) {
            // 六组采样共享同一锁定参考，保留最终组；极差见 retained 汇总。
            log_info("CALDIAG measurement wp=" << waypoint << " run=" << run
                     << " TL=" << result[_TL] << " TR=" << result[_TR]
                     << " BL=" << result[_BL] << " BR=" << result[_BR]);
        }
        for (int i = 0; i < ARM_COUNT; ++i)
            if (!std::isfinite(result[i]) || result[i] <= 0) return fail("invalid_length");
        if (run < 5) return true;
        Maslow.stopMotors();
        horizontalTightMask = 0;
        horizontalInitialTensionComplete = false;
        horizontalStability = {};
        horizontalHoldConflictStart = 0;
        return true;
    }

    return false;
}

static float** measurements = nullptr;

void allocateMeasurements() {
    measurements = new float*[4];
    for (int i = 0; i < 4; ++i) {
        measurements[i] = new float[4];
    }
}

void freeMeasurements() {
    for (int i = 0; i < 4; ++i) {
        delete[] measurements[i];
    }
    delete[] measurements;
    measurements = nullptr;
}

// Takes a series of measurements, calculates average and records calibration data;  Returns true when it's done and the result has been stored
// There is way too much being done in this function. It needs to be split apart and cleaned up
bool Calibration::take_measurement_avg_with_check(int waypoint, int dir) {
    const bool singleHold = orientation == HORIZONTAL;
    constexpr int discard = 2;
    int& run = measurementRun;
    static float avg         = 0;
    static float sum         = 0;
    static bool  measureFlex = false;
    int& criticalCounter = measurementCriticalCounter;

    if (measurements == nullptr) {
        allocateMeasurements();  //This is structured [[tl],[tr],[bl],[br]],[[tl],[tr],[bl],[br]],[[tl],[tr],[bl],[br]],[[tl],[tr],[bl],[br]]
    }

    int howHardToPull = retractCurrentThreshold;
    if (measureFlex) {
        howHardToPull = retractCurrentThreshold + 500;
    }

    const bool measurementTaken = take_measurement(measurements[max(run - discard, 0)], dir, run, howHardToPull, waypoint);
    if (horizontalMeasurementFault) {
        tightTrace.finishRound();
        run = 0;
        criticalCounter = 0;
        horizontalMeasurementFault = false;
        if (measurements != nullptr) freeMeasurements();
        resetCalibrationState();
        requestStateChange(EXTENDEDOUT);
        return false;
    }
    if (measurementTaken) {
        for (auto& monitor : tighteningStall) monitor = {};
        if (run < discard) {
            run++;
            return false;  //discard the first two measurements
        }

        run++;

        if (run == discard + 4) {
            run = 0;

            // 水平采样另检查四个保留值的全跨度，防止单向慢漂。
            float maxDeviation[4] = { 0 };
            float maxDeviationAbs = 0;
            for (int i = 0; i < 4; i++) {
                for (int j = 0; j < 3; j++) {
                    //find max deviation between measurements
                    maxDeviation[i] = max(maxDeviation[i], abs(measurements[j][i] - measurements[j + 1][i]));
                }
            }

            for (int i = 0; i < 4; i++) {
                maxDeviationAbs = max(maxDeviationAbs, maxDeviation[i]);
            }
            if (singleHold) {
                float span[ARM_COUNT] = {};
                for (int arm = _TL; arm < ARM_COUNT; ++arm) {
                    float low = measurements[0][arm], high = low;
                    for (int sample = 1; sample < 4; ++sample) {
                        low = std::min(low, measurements[sample][arm]);
                        high = std::max(high, measurements[sample][arm]);
                    }
                    span[arm] = high - low;
                }
                log_info("CALDIAG retained wp=" << waypoint << " adjacent_max_mm=" << maxDeviationAbs
                         << " span_mm TL=" << span[_TL] << " TR=" << span[_TR]
                         << " BL=" << span[_BL] << " BR=" << span[_BR]);
                for (float value : span) maxDeviationAbs = std::max(maxDeviationAbs, value);
            }
            const float maxAllowedDeviation = !singleHold && currentState == CALIBRATION_IN_PROGRESS ? 5.0f : 2.5f;
            if (maxDeviationAbs > maxAllowedDeviation) {
                log_error("Measurement spread exceeds " << maxAllowedDeviation << " mm");
                log_info("Max deviation: " << maxDeviationAbs);

                //print all the measurements in readable form:
                for (int i = 0; i < 4; i++) {
                    for (int j = 0; j < 4; j++) {
                        //use axis id to label:
                        log_info(Maslow.armLabel(i) << " " << measurements[j][i]);
                    }
                }
                if (singleHold) {
                    // 单次张紧流程不允许超差后再次施力。
                    Maslow.stopMotors();
                    freeMeasurements();
                    resetCalibrationState();
                    requestStateChange(EXTENDEDOUT);
                    return false;
                }
                //reset the run counter to run the measurements again
                if (criticalCounter++ > 8) {  //This updates the counter and checks
                    log_error("Critical error, measurements are not within " << maxAllowedDeviation << " mm of each other 8 times in a row, stopping Find Anchors");
                    resetCalibrationState();
                    criticalCounter = 0;
                    freeMeasurements();
                    requestStateChange(EXTENDEDOUT);
                    return false;
                }
                freeMeasurements();
                return false;
            }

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

                freeMeasurements();  //We have completed this measurement, but we don't want to store anything this time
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
            log_info("Measured waypoint " << waypoint);

            //A check to see if the results on the first point are within the expected range
            //This logic should only run during calibration, not during Apply Tension
            if (waypoint == 0 && currentState == CALIBRATION_IN_PROGRESS) {
                //Recompute the machine position with the belt lenths and compare the results to that
                float x = 0;
                float y = 0;
                const float* center = singleHold ? calibration_data[waypoint] : measurements[0];
                computeXYfromLengths(center[0], center[1], x, y);

                //If the frame size is way off, we will compute a rough (assumed to be a square) frame size from the first measurmeent
                auto kinematics = getKinematics();
                if (!kinematics)
                    return false;

                double threshold = 100;
                float  diff[ARM_COUNT];
                const float stackZ = kinematics->getSpoilboardThickness() + kinematics->getWorkThickness();
                diff[_TL] = center[0] - measurementToXYPlane(kinematics->computeTL(x, y, 0), kinematics->getTlZ() + stackZ);
                diff[_TR] = center[1] - measurementToXYPlane(kinematics->computeTR(x, y, 0), kinematics->getTrZ() + stackZ);
                diff[_BL] = center[2] - measurementToXYPlane(kinematics->computeBL(x, y, 0), kinematics->getBlZ() + stackZ);
                diff[_BR] = center[3] - measurementToXYPlane(kinematics->computeBR(x, y, 0), kinematics->getBrZ() + stackZ);
                log_info("Center point off by: TL: " << diff[_TL] << " TR: " << diff[_TR] << " BL: " << diff[_BL] << " BR: " << diff[_BR]);

                if (abs(diff[_TL]) > threshold || abs(diff[_TR]) > threshold || abs(diff[_BL]) > threshold || abs(diff[_BR]) > threshold) {
                    log_error("Center point off by over " << threshold << "mm");

                    if (!adjustFrameSizeToMatchFirstMeasurement()) {
                        Maslow.eStop("Unable to find a valid frame size to match the first measurement");
                        resetCalibrationState();
                        criticalCounter = 0;
                        freeMeasurements();
                        requestStateChange(EXTENDEDOUT);
                        return false;
                    }
                }

                //Compute the current XY position from the top two belt measurements...needs to be redone because we've adjusted the frame size by here
                if (!computeXYfromLengths(calibration_data[0][0], calibration_data[0][1], x, y)) {
                    Maslow.eStop("Unable to find machine position from measurements");
                    resetCalibrationState();
                    criticalCounter = 0;
                    freeMeasurements();
                    requestStateChange(EXTENDEDOUT);
                    return false;
                }

                log_info("Machine Position computed as X: " << x << " Y: " << y);

                //Recompute the first four waypoint locations based on the current position
                calibrationGrid[0][0] =
                    x;  //This first point is never really used because we've already measured here, but it shouldn't be left undefined
                calibrationGrid[0][1] = y;
                calibrationGrid[1][0] = x + 150;
                calibrationGrid[1][1] = y;
                calibrationGrid[2][0] = x + 150;
                calibrationGrid[2][1] = y + 150;
                calibrationGrid[3][0] = x;
                calibrationGrid[3][1] = y + 150;
                calibrationGrid[4][0] = x - 150;
                calibrationGrid[4][1] = y + 150;
                calibrationGrid[5][0] = x - 150;
                calibrationGrid[5][1] = y;
            }

            // 首点坐标计算完成后才输出；Apply Tension 不使用校准网格坐标。
            if (currentState == CALIBRATION_IN_PROGRESS) {
                log_info("Waypoint " << waypoint << " coordinates: X=" << calibrationGrid[waypoint][0] << " Y=" << calibrationGrid[waypoint][1]);
            }

            //This is the exit to indicate that the measurement was successful
            freeMeasurements();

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

// Move pulling just two belts depending in the direction of the movement
bool Calibration::move_with_slack(double fromX, double fromY, double toX, double toY) {
    diagnosticStage("move");
    serviceCalibrationWatchdogs(false);

    //This is where we want to introduce some slack so the system
    static unsigned long moveBeginTimer = millis();
    bool& decompress = moveDecompress;
    const float stepSize = .09f;  // 仅垂直校准沿用固定步长

    static int direction = UP;
    static float xStepSize = 1;
    static float yStepSize = 1;

    bool withSlack = true;
    if (waypoint > recomputePoints[0]) {  //If we have completed the first round of calibraiton
        withSlack = false;
    }
    const bool horizontal = orientation == HORIZONTAL;

    //This runs once at the beginning of the move
    if (decompress) {
        moveBeginTimer = millis();
        decompress     = false;
        direction      = get_direction(fromX, fromY, toX, toY);

        //Compute the X and Y step Size
        if (horizontal) {
            moveArrivalStart = moveStabilizeTimer = 0;
            traverse.begin(moveBeginTimer, toX - fromX, toY - fromY);
        } else if (abs(toX - fromX) > abs(toY - fromY)) {
            xStepSize = (toX - fromX) > 0 ? stepSize : -stepSize;
            yStepSize = ((toY - fromY) > 0 ? stepSize : -stepSize) * abs(toY - fromY) / abs(toX - fromX);
        } else {
            yStepSize = (toY - fromY) > 0 ? stepSize : -stepSize;
            xStepSize = ((toX - fromX) > 0 ? stepSize : -stepSize) * abs(toX - fromX) / abs(toY - fromY);
        }

        auto kinematics = getKinematics();
        if (!kinematics)
            return false;

        //Set the target to the starting position
        if (!Maslow.setTargets(fromX, fromY, 0, horizontal)) {
            abortBeltOperation("Invalid starting belt geometry");
            return false;
        }
        if (horizontal) {
            // 水平转点全部按当前实测带长建立相对目标，四轴统一起点误差为零；
            // 拟合前锚点偏差较大时不再让收带轴追理论起点、放带轴单独追相对增量。
            for (int i = _TL; i < ARM_COUNT; ++i) {
                if (!Maslow.travel[i].allows(Maslow.axis[i].getPosition())) {
                    abortBeltOperation("Starting belt outside travel");
                    return false;
                }
                movePayoutOffset[i] = Maslow.axis[i].getPosition() - Maslow.axis[i].getTarget();
                Maslow.axis[i].setTarget(Maslow.axis[i].getTarget() + movePayoutOffset[i]);
                moveAxis[i].reset();
            }
        }
    }

    // 水平转点连续控制：取消移动前定时放带和固定停机间隔，避免无输出窗口内松带或拖移。
    const bool skipDecompress = horizontal;
    const unsigned long releaseMs = skipDecompress ? 0UL : 750UL;
    const unsigned long elapsed = millis() - moveBeginTimer;
    if (withSlack && elapsed < releaseMs) {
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

    if (!skipDecompress && elapsed < releaseMs + 50UL) {
        Maslow.stopMotors();
        return false;
    }

    const uint32_t now = millis();
    if (horizontal) {
        // 按节拍推进到终点，再按实测带长保长，待实际带速稳定后移交。
        const double currentX = Maslow.getTargetX();
        const double currentY = Maslow.getTargetY();
        double peak = 0;
        for (auto& axis : Maslow.axis)
            peak = std::max(peak, std::abs(axis.getTarget() - axis.getPosition()));
        const double fraction = traverse.advance(now, peak);
        const double nextX = fraction >= 1 ? toX : fromX + fraction * (toX - fromX);
        const double nextY = fraction >= 1 ? toY : fromY + fraction * (toY - fromY);
        if (!moveArrivalStart && (std::abs(nextX - currentX) > 1e-9 || std::abs(nextY - currentY) > 1e-9)) {
            if (!Maslow.setTargets(nextX, nextY, 0, true)) {
                abortBeltOperation("Invalid calibration geometry");
                return false;
            }
            // 水平标定使用相对目标，必须在加回起点偏置后逐轴检查。
            for (int i = _TL; i < ARM_COUNT; ++i) {
                if (!Maslow.travel[i].allows(Maslow.axis[i].getTarget() + movePayoutOffset[i])) {
                    abortBeltOperation("Calibration move outside belt travel");
                    return false;
                }
            }
            for (int i = _TL; i < ARM_COUNT; ++i) {
                Maslow.axis[i].setTarget(Maslow.axis[i].getTarget() + movePayoutOffset[i]);
            }
        }
        if (std::abs(nextX - toX) <= 1e-9 && std::abs(nextY - toY) <= 1e-9) {
            const bool arriving = !moveArrivalStart;
            if (arriving) moveArrivalStart = now;
            bool settled = true;
            const bool timedOut = now - moveArrivalStart >= 5000U;
            for (int i = _TL; i < ARM_COUNT; ++i) {
                auto& axis = Maslow.axis[i];
                if (!axis.encoderFeedbackFresh(now) || !std::isfinite(axis.getPosition())) {
                    abortBeltOperation("Invalid feedback at calibration arrival");
                    return false;
                }
                const double speed = axis.getBeltSpeed();
                const bool ready = std::abs(speed) <= 2.0;
                settled &= ready;
                if (timedOut && !ready) {
                    const double error = axis.getPosition() - axis.getTarget();
                    const int pwm = axis.getDrivePWM();
                    log_error("CALDIAG arrival_timeout wp=" << waypoint << " arm=" << i
                              << " err_mm=" << error << " speed_mm_s=" << speed << " pwm=" << pwm);
                }
            }
            if (!settled) moveStabilizeTimer = 0;
            else if (!moveStabilizeTimer) moveStabilizeTimer = now;
            else if (now - uint32_t(moveStabilizeTimer) >= 150U) {
                decompress = true;
                moveStabilizeTimer = 0;
                diagnosticBeltChange("arrival");
                return true;
            }
            if (timedOut) {
                diagnosticBeltChange("arrival_timeout");
                abortBeltOperation("Calibration arrival did not settle in 5000ms");
                return false;
            }

            // 四轴反馈均有效后只锁定一次。沿用校准保长的斜率限制，从转点输出平滑接管。
            for (int i = _TL; i < ARM_COUNT; ++i) {
                auto& axis = Maslow.axis[i];
                auto& control = moveArrivalHold[i];
                if (arriving) {
                    axis.setTarget(axis.getPosition());
                    control.reset();
                }
                if (!control.update(now - axis.getEncoderFeedbackAge(now), axis.getPosition(), axis.getTarget(), axis.getDrivePWM())) {
                    abortBeltOperation("Invalid feedback at calibration arrival");
                    return false;
                }
                axis.driveLinear(control.output());
            }
            return false;
        }

        float shortest = Maslow.axis[_TL].getPosition();
        for (int i = _TR; i < ARM_COUNT; ++i) shortest = std::min(shortest, float(Maslow.axis[i].getPosition()));
        for (int i = _TL; i < ARM_COUNT; ++i) {
            auto& axis = Maslow.axis[i];
            axis.driveLinear(moveAxis[i].update(now, float(axis.getTarget()), float(axis.getPosition()),
                                                float(axis.getMotorCurrent()), shortest, axis.getEncoderFeedbackAge(now)));
        }
        return false;
    }

    //Set the targets
    if (!Maslow.setTargets(Maslow.getTargetX() + xStepSize, Maslow.getTargetY() + yStepSize, 0)) {
        abortBeltOperation("Calibration move outside belt travel");
        return false;
    }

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
        unsigned long& stabilizeTimer = moveStabilizeTimer;
        if (stabilizeTimer == 0) {
            stabilizeTimer = millis();
            return false;  // Continue stabilizing
        }
        if (millis() - stabilizeTimer < 30) {  // 30ms stabilization period (reduced from 50ms)
            return false;                      // Continue stabilizing
        }
        stabilizeTimer = 0;  // Reset for next waypoint

        // Now stop and reset only the belts that should be slack for the upcoming measurement
        if (orientation == VERTICAL) {
            // In vertical mode, maintain top belt tension, allow bottom belts to slack
            Maslow.axis[_BL].stop();
            Maslow.axis[_BR].stop();
            // Reset only the stopped axes
            Maslow.axis[_BL].reset();
            Maslow.axis[_BR].reset();
        } else {
            // In horizontal mode, stop belts based on measurement direction
            int measurementDirection = get_direction(fromX, fromY, toX, toY);
            switch (measurementDirection) {
                case UP:
                    Maslow.axis[_BL].stop();
                    Maslow.axis[_BR].stop();
                    Maslow.axis[_BL].reset();
                    Maslow.axis[_BR].reset();
                    break;
                case DOWN:
                    Maslow.axis[_TL].stop();
                    Maslow.axis[_TR].stop();
                    Maslow.axis[_TL].reset();
                    Maslow.axis[_TR].reset();
                    break;
                case LEFT:
                    Maslow.axis[_TR].stop();
                    Maslow.axis[_BR].stop();
                    Maslow.axis[_TR].reset();
                    Maslow.axis[_BR].reset();
                    break;
                case RIGHT:
                    Maslow.axis[_TL].stop();
                    Maslow.axis[_BL].stop();
                    Maslow.axis[_TL].reset();
                    Maslow.axis[_BL].reset();
                    break;
            }
        }

        if (skipDecompress) diagnosticBeltChange("arrival");
        decompress = true;  //Reset for the next pass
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
    }

    return false;  //We have not yet reached our target position
}

//The number of points high and wide  must be an odd number
bool Calibration::generate_calibration_grid() {
    //Allocate memory for the calibration grid
    allocateCalibrationMemory();

    float xSpacing = calibration_grid_width_mm_X / (calibrationGridSize - 1);
    float ySpacing = calibration_grid_height_mm_Y / (calibrationGridSize - 1);

    //If either dimension is set to zero we automatically compute it as half the frame size
    if (calibration_grid_height_mm_Y == 0 || calibration_grid_width_mm_X == 0) {
        auto kinematics = getKinematics();
        if (!kinematics) {
            log_error("generate_calibration_grid: MaslowKinematics not available");
            return false;
        }
        // 非矩形框架采用较窄、较短的两边，避免新网格超出框架。
        float frameWidth = std::min(kinematics->getTrX() - kinematics->getTlX(), kinematics->getBrX() - kinematics->getBlX());
        float frameHeight = std::min(kinematics->getTlY() - kinematics->getBlY(), kinematics->getTrY() - kinematics->getBrY());
        if (!std::isfinite(frameWidth) || !std::isfinite(frameHeight) || frameWidth <= 0 || frameHeight <= 0) {
            log_error("Cannot size the calibration grid: invalid frame dimensions " << frameWidth << " x " << frameHeight);
            return false;
        }

        // Calculate initial grid size based on frame dimensions
        float gridWidth  = frameWidth * 0.5;
        float gridHeight = frameHeight * 0.2;

        // 保留工作区边缘 100 mm 余量，考虑工作区中心偏移；0 表示自动模式。
        if (Maslow.workAreaX > 0) {
            const float maxGridWidth = Maslow.workAreaX - 2.0f * (std::abs(Maslow.workAreaCenterOffsetX) + 100.0f);
            if (gridWidth > maxGridWidth) {
                gridWidth = maxGridWidth;
                log_info("Grid width constrained to work area: " << gridWidth << " mm (work area X: " << Maslow.workAreaX << " mm)");
            }
        }
        if (Maslow.workAreaY > 0) {
            const float maxGridHeight = Maslow.workAreaY - 2.0f * (std::abs(Maslow.workAreaCenterOffsetY) + 100.0f);
            if (gridHeight > maxGridHeight) {
                gridHeight = maxGridHeight;
                log_info("Grid height constrained to work area: " << gridHeight << " mm (work area Y: " << Maslow.workAreaY << " mm)");
            }
        }
        if (!std::isfinite(gridWidth) || !std::isfinite(gridHeight) || gridWidth <= 0 || gridHeight <= 0) {
            log_error("Cannot fit a calibration grid inside the configured work area");
            return false;
        }

        // Automatically select the grid spacing (3x3, 5x5, 7x7, or 9x9) such that
        // the smallest grid is used which will not leave more than 260mm between each point
        const int availableGridSizes[] = { 3, 5, 7, 9 };
        const int numGridSizes         = sizeof(availableGridSizes) / sizeof(availableGridSizes[0]);
        int       selectedGridSize     = availableGridSizes[numGridSizes - 1];  // Default to largest grid size

        // Try each grid size from smallest to largest
        for (int i = 0; i < numGridSizes; i++) {
            int   trySize       = availableGridSizes[i];
            float tryXSpacing   = gridWidth / (trySize - 1);
            float tryYSpacing   = gridHeight / (trySize - 1);
            float maxTrySpacing = max(tryXSpacing, tryYSpacing);

            if (maxTrySpacing <= calibrationMaxSpacingMm) {
                selectedGridSize = trySize;
                break;  // Found the smallest grid that satisfies the constraint
            }
        }

        calibrationGridSize = selectedGridSize;

        xSpacing = gridWidth / (calibrationGridSize - 1);
        ySpacing = gridHeight / (calibrationGridSize - 1);
        log_info("Calibration grid: " << calibrationGridSize << "x" << calibrationGridSize << ", " << gridWidth << " x " << gridHeight
                                      << " mm from a " << frameWidth << " x " << frameHeight << " mm frame");
    }

    int numberOfCycles = 0;

    switch (calibrationGridSize) {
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
            log_error("Invalid " + M + "_calibration_grid_size: " << calibrationGridSize);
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

    return true;
}

/*
* This function takes a single measurement and adjusts the frame dimensions to find a valid frame size that matches the measurement
* Uses the algorithm described in https://math.stackexchange.com/questions/5013127/find-square-size-from-inscribed-triangles?noredirect=1#comment10752043_5013127 for calculating square size from distances to vertices
*/
bool Calibration::adjustFrameSizeToMatchFirstMeasurement() {
    // 水平首点的坐标与框架估算使用同一组平均值。
    const auto samples = orientation == HORIZONTAL ? calibration_data : measurements;
    if (!samples || !samples[0]) return false;
    const float* center = samples[0];
    for (int i = 0; i < ARM_COUNT; ++i) {
        if (!std::isfinite(center[i]) || center[i] <= 0) return false;
    }
    double tlLen = center[0];  // distance to A (top-left)
    double trLen = center[1];  // distance to B (top-right)
    double blLen = center[2];  // distance to C (bottom-left)
    double brLen = center[3];  // distance to D (bottom-right)

    // Use the Stack Exchange algorithm to compute the square side length
    // The algorithm works for any interior point E inside the square
    double L = SquareCalculation::calculateSquareSideLength(tlLen, trLen, blLen, brLen);

    if (!std::isfinite(L) || L < 500.0 || L > 5500.0) {  // 不相容的首点可能令海伦公式开方无效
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
        calibrationGrid = new float[CALIBRATION_GRID_SIZE_MAX][2];
    }
    if (calibration_data == nullptr) {
        calibration_data = new float*[CALIBRATION_GRID_SIZE_MAX];
        for (int i = 0; i < CALIBRATION_GRID_SIZE_MAX; ++i) {
            calibration_data[i] = new float[4];
        }
    }
}

// Function to deallocate memory for calibration arrays
void Calibration::deallocateCalibrationMemory() {
    delete[] calibrationGrid;
    calibrationGrid = nullptr;
    if (calibration_data) {
        for (int i = 0; i < CALIBRATION_GRID_SIZE_MAX; ++i) {
            delete[] calibration_data[i];
        }
        delete[] calibration_data;
    }
    calibration_data = nullptr;
}

// Function to reset all calibration state variables to initial values
void Calibration::resetCalibrationState() {
    Maslow.finishMotion();
    tightTrace.finishRound();
    takeSlack = false;
    takeSlackState = 0;
    retractionMonitorInitialized = false;
    verticalBLTight = verticalBRTight = false;
    moveDecompress = true;
    moveStabilizeTimer = 0;
    for (auto& control : moveAxis) control.reset();
    holding = false;
    diagnosticPhase = nullptr;
    diagnosticWaypoint = -1;
    horizontalTightMask = 0;
    horizontalInitialTensionComplete = false;
    horizontalStability = {};
    horizontalMeasurementFault = false;
    horizontalHoldConflictStart = 0;
    for (auto& monitor : tighteningStall) monitor = {};
    measurementRun = 0;
    measurementCriticalCounter = 0;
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
    orientationSettlingCompleted = false;
    orientationSettlingStarted = 0;

    // Reset fitness tracking so a fresh calibration run starts clean
    previousFitnessRms  = -1.0;
    lastRecomputePassed = false;

    // Deallocate memory if allocated
    deallocateCalibrationMemory();

    log_info("Find Anchors state reset");
}

//Takes a raw measurement, projects it into the XY plane, then adds the belt end extension and arm length to get the actual distance.
float Calibration::measurementToXYPlane(float measurement, float zHeight) {
    const auto* k = getKinematics();
    if (!k || !Spider::insideStock(measurement)) return 0;
    return Spider::toPlane(measurement, zHeight, k->getBeltEndExtension() + k->getArmLength());
}

float Calibration::measurementFromXYPlane(float xyPlaneDistance, float zHeight) {
    const auto* k = getKinematics();
    if (!k || !(xyPlaneDistance > 0)) return 0;
    const float length = Spider::radialLength(xyPlaneDistance, 0, zHeight, k->getBeltEndExtension() + k->getArmLength());
    return Spider::insideStock(length) ? length : 0;
}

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
    if (TLIOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_TL].fullIn();
        } else {
            TLIOveride = false;
            Maslow.axis[_TL].stop();
        }
    }
    if (BRIOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_BR].fullIn();
        } else {
            BRIOveride = false;
            Maslow.axis[_BR].stop();
        }
    }
    if (TRIOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_TR].fullIn();
        } else {
            TRIOveride = false;
            Maslow.axis[_TR].stop();
        }
    }
    if (BLIOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_BL].fullIn();
        } else {
            BLIOveride = false;
            Maslow.axis[_BL].stop();
        }
    }
    if (TLOOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_TL].fullOut();
        } else {
            TLOOveride = false;
            Maslow.axis[_TL].stop();
        }
    }
    if (BROOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_BR].fullOut();
        } else {
            BROOveride = false;
            Maslow.axis[_BR].stop();
        }
    }
    if (TROOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_TR].fullOut();
        } else {
            TROOveride = false;
            Maslow.axis[_TR].stop();
        }
    }
    if (BLOOveride) {
        log_info(int(millis() - overideTimer));
        if (millis() - overideTimer < 200) {
            Maslow.axis[_BL].fullOut();
        } else {
            BLOOveride = false;
            Maslow.axis[_BL].stop();
        }
    }
}

/*
 * Detects the orientation (horizontal vs vertical) of the machine
 * by measuring TL and TR belt extension under gravity.
 * Returns true when detection is complete.
 */
bool Calibration::detectOrientation() {
    const unsigned long STARTUP_DELAY_MS                = 50;    // Delay before starting test to ensure stable starting position
    const unsigned long ORIENTATION_DETECT_DURATION_MS  = 1500;  // Duration in ms to run orientation detection test (1.5 seconds)
    const float         ORIENTATION_DETECT_THRESHOLD_MM = 35.0;  // Minimum extension in mm to detect vertical orientation
    const int           ORIENTATION_DETECT_SPEED        = 716;   // PWM speed for motors (70% of max 1023)
    const unsigned long MOTOR_SETTLING_PAUSE_MS         = 500;   // Pause duration after retraction to allow motors to settle

    // Track whether the settling pause has completed
    bool& settlingCompleted = orientationSettlingCompleted;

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

        log_info("CALDIAG orientation_return_start TL=" << tlStartPosition << " TR=" << trStartPosition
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
            unsigned long& settlingStartTime = orientationSettlingStarted;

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
                log_info("CALDIAG orientation_return_complete");
                diagnosticStage("measurement_start");
                settlingCompleted = true;  // Mark settling as complete to prevent re-running detection
                return true;
            }

            return false;  // Continue settling pause
        }
    }

    return false;
}
