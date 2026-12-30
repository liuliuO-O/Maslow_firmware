#pragma once
#include <Arduino.h>
#include "MaslowEnums.h"
#include "TightTrace.h"
#include "CalibrationSamplingHold.h"
#include "BeltMotionControl.h"

class Calibration {
public:
    // Constructor
    Calibration();

    // Public method
    void home();
    bool beltOperationActive() const;
    bool abortBeltOperation(const String& why);
    void updateCenterXY();

    bool all_axis_homed();
    bool allAxisExtended();
    void safety_control();
    void update_frame_xyz();

    //Used to override and drive the motors directly
    void TLI();
    void TRI();
    void BLI();
    void BRI();
    void TLO();
    void TRO();
    void BLO();
    void BRO();
    void handleMotorOverides();
    bool checkOverides();
    void clearMotorOverrides();

    bool generate_calibration_grid();
    //void   printCalibrationGrid();
    bool  move_with_slack(double fromX, double fromY, double toX, double toY);
    int   get_direction(double x, double y, double targetX, double targetY);
    bool  take_measurement_avg_with_check(int waypoint, int dir);
    bool  take_measurement(float result[4], int dir, int run, int current, int waypoint);
    void  serviceTightTrace();
    float measurementToXYPlane(float measurement, float zHeight);
    float measurementFromXYPlane(float xyPlaneDistance, float zHeight);
    bool  takeSlackFunc();
    bool  adjustFrameSizeToMatchFirstMeasurement();
    bool  computeXYfromLengths(double TL, double TR, float& x, float& y);
    void  calibration_loop();
    void allocateCalibrationMemory();
    void deallocateCalibrationMemory();
    void resetCalibrationState();

    void comply();
    bool detectOrientation();

    void hold(unsigned long time);

    void setSafety(bool state);

    //State machine functions
    int  getCurrentState();
    void printCurrentState();
    bool requestStateChange(int newState);

    // Set extended state variables (used when restoring from NVS)
    void setExtendedState(bool tl, bool tr, bool bl, bool br);

    //Public Variables
    //hold
    unsigned long holdTimer = millis();
    bool          holding   = false;
    unsigned long holdTime  = 0;

    //Public calibration state variables. These need to be public since they are accessed externally.
    //They probably shouldn't be.

    //Variables used by retraction
    int  retractCurrentThreshold = 1300;
    bool axisHomed[ARM_COUNT]    = { false, false, false, false };

    //Variables used by extension
    float extendDist = Spider::initialExtension;

    //Variables used by calibration
    bool  orientation;
    float acceptableCalibrationThreshold = 0.5;
    float applyTensionBeltRetractionLimitMm = 300.0;
    bool  applyTensionAllowLimiting         = true;
    int   calibrationGridSize            = 9;
    float calibration_grid_width_mm_X    = 0;      // mm grid width (0 = auto-calculate as 50% of frame width)
    float calibration_grid_height_mm_Y   = 0;      // mm grid height (0 = auto-calculate as 20% of frame height)
    float calibrationMaxSpacingMm        = 260.0;  // Maximum allowed spacing between calibration points when auto-selecting grid size
    bool  calibrationInProgress;                   //Used to turn off regular movements during calibration

    //State machine variables
    int currentState = UNKNOWN;

private:
    // 校准诊断，仅记录信息。
    CalibrationTrace tightTrace;
    void diagnosticStage(const char* stage);
    void diagnosticSnapshot();
    void diagnosticBeltChange(const char* event);
    double diagnosticBeltStart[ARM_COUNT] = {};
    void diagnosticUpdate();
    const char* diagnosticPhase = nullptr;
    unsigned long diagnosticPhaseStart = 0;
    unsigned long diagnosticLastLog = 0;
    int diagnosticWaypoint = -1;
    int diagnosticRun = -1;
    int diagnosticCurrentThreshold = 0;
    unsigned diagnosticTightMask = 0;
    uint32_t diagnosticEncoderBaseline[ARM_COUNT] = {};
    bool horizontalTight[ARM_COUNT] = { false, false, false, false };
    bool horizontalInitialTensionComplete = false;
    bool horizontalMeasurementFault = false;
    unsigned long horizontalHoldConflictStart = 0;
    int measurementRun = 0;
    int measurementCriticalCounter = 0;
    bool horizontalHoldConflict();
    struct HorizontalStability {
        bool started = false, active = false, windowValid = false;
        uint32_t pointStart = 0, phaseStart = 0, lastObservation = 0;
        double arrival[ARM_COUNT] = {};
        uint32_t balanceTime = 0;
        bool balancing = false;
        double lastPayout = 0;
        MaslowCalibrationSamplingHold::Controller hold[ARM_COUNT];
        uint32_t start = 0, window = 0, lastLog = 0;
        double minimum[ARM_COUNT] = {}, maximum[ARM_COUNT] = {};
    } horizontalStability;
    bool horizontalStable(int waypoint, int run);
    struct TighteningStallMonitor {
        bool active = false;
        uint32_t since = 0, last = 0;
        double minimum = 0, maximum = 0;
    };
    TighteningStallMonitor tighteningStall[ARM_COUNT] = {};
    //Variables used for retracting state
    bool axis_homed[4]         = { false, false, false, false };
    bool retracting[ARM_COUNT] = { false, false, false, false };

    // Store the previous state before entering RELEASE_TENSION
    int previousState = UNKNOWN;

    //Variables used by extending
    bool extended[ARM_COUNT] = { false, false, false, false };

    //Variables used by take slack
    bool takeSlack = false;
    int takeSlackState = 0;
    unsigned long takeSlackHoldTimer = 0;
    bool retractionMonitorInitialized = false;
    float startBeltPosition[ARM_COUNT] = {};
    bool verticalBLTight = false, verticalBRTight = false;
    bool orientationSettlingCompleted = false;
    unsigned long orientationSettlingStarted = 0;
    bool moveDecompress = true;
    double movePayoutOffset[ARM_COUNT] = {};
    BeltMotion::MoveAxis moveAxis[ARM_COUNT];
    BeltMotion::Traverse traverse;
    unsigned long moveStabilizeTimer = 0;

    //Variables used by calibration
    float** calibration_data      = nullptr;
    int     pointCount            = 0;     //number of actual points in the grid,  < GRID_SIZE_MAX
    int     waypoint              = 0;     //The current waypoint in the calibration process
    int     calibrationDirection  = 0;     //Direction for calibration measurements (replaces static variable)
    bool    measurementInProgress = true;  //Whether currently taking measurement or moving (replaces static variable)
    int     frame_dimention_MIN   = 400;   //Is this used? This should be enforced by the user settings. TODO.
    int     frame_dimention_MAX   = 15000;
    float (*calibrationGrid)[2]   = nullptr;
    int    recomputePoints[10];          // Stores the index of the points where we want to trigger a recompute
    int    recomputeCountIndex    = 0;   // Stores the index of the recompute point we are currently on
    int    recomputeCount         = 0;   // Stores the number of recompute points

    // Fitness tracking across recomputes
    double previousFitnessRms  = -1.0;  // RMS from prior recompute; -1.0 = no prior recompute
    bool   lastRecomputePassed = false;  // Set true only when all fitness gates pass

    //Used to keep track of how often the PID controller is updated
    unsigned long lastCallToPID    = millis();
    unsigned long lastMiss         = millis();
    unsigned long lastCallToUpdate = millis();
    unsigned long extendCallTimer  = millis();
    unsigned long complyCallTimer  = millis();

    //Variables used for orientation detection
    unsigned long orientationDetectTimer   = 0;
    double        tlStartPosition          = 0;
    double        trStartPosition          = 0;
    bool          orientationDetectionDone = false;

    //Used to overide and drive motors directly...dangerous
    bool          TLIOveride   = false;
    bool          TRIOveride   = false;
    bool          BLIOveride   = false;
    bool          BRIOveride   = false;
    bool          TLOOveride   = false;
    bool          TROOveride   = false;
    bool          BLOOveride   = false;
    bool          BROOveride   = false;
    unsigned long overideTimer = millis();

    bool safetyOn         = true;

    bool recomputeAnchorsWithLevenbergMarquardt(int measurementCount);
    void logClbmMeasurements(int measurementCount) const;
    bool updateExtendDistanceFromAnchors();

    //A structure to hold the state names
    struct StateName {
        int         state;
        const char* name;
    };
    StateName stateNames[11] = { { UNKNOWN, "Unknown" },
                                 { RETRACTING, "Retracting Belts" },
                                 { RETRACTED, "Belts Retracted" },
                                 { EXTENDING, "Extending Belts" },
                                 { EXTENDEDOUT, "Belts Extended" },
                                 { TAKING_SLACK, "Taking Slack" },
                                 { CALIBRATION_IN_PROGRESS, "Finding Anchor" },
                                 { READY_TO_CUT, "Ready To Cut" },
                                 { RELEASE_TENSION, "Releasing Tension" },
                                 { CALIBRATION_COMPUTING, "Find Anchors Computing" } };
};
