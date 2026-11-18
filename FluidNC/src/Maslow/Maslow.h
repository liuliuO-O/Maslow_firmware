// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#pragma once
#include <Arduino.h>
#include "MaslowEnums.h"
#include "MotorUnit.h"
#include "Calibration.h"
#include "../System.h"  // sys.*
#include "../Planner.h"
#include <nvs.h>
#include "FreeRTOS.h"
#include "semphr.h"

#define TCAADDR 0x70

#define CALIBRATION_GRID_SIZE_MAX (10 * 10) + 2

#define MASLOW_TELEM_FILE "M4_telemetry.bin"

// Common Default strings - especially used by config
const std::string M = "Maslow";
// Non-volatile storage name
//const char * nvs_t = "maslow";

struct TelemetryFileHeader {
    unsigned int structureSize;  // 4 bytes
    char         version[10];    // 10
    // if you add to the header take bytes from this
    char _unused[64];  // 64 bytes
};

struct TelemetryData {
    unsigned long timestamp;
    // motors - indexed by MaslowArm enum
    double Current[ARM_COUNT];
    double Power[ARM_COUNT];
    double Speed[ARM_COUNT];
    double Pos[ARM_COUNT];
    int    State[ARM_COUNT];
    bool   extended[ARM_COUNT];

    bool extendingALL;
    bool complyALL;
    bool takeSlack;

    bool   safetyOn;
    double targetX;
    double targetY;
    double targetZ;
    double x;
    double y;
    double z;

    bool          test;
    int           pointCount;
    int           waypoint;
    int           calibrationGridSize;
    unsigned long holdTimer;
    bool          holding;
    unsigned long holdTime;
    float         centerX;
    float         centerY;
    unsigned long lastCallToPID;
    unsigned long lastMiss;
    unsigned long lastCallToUpdate;
    unsigned long extendCallTimer;
    unsigned long complyCallTimer;
    unsigned int  panicCount;
};

class Maslow_ {
private:
    Maslow_() = default;  // Make constructor private

public:
    static Maslow_& getInstance();  // Accessor for singleton instance

    Maslow_(const Maslow_&)            = delete;  // no copying
    Maslow_& operator=(const Maslow_&) = delete;

public:
    //main utility functions
    void   begin(void (*sys_rt)());
    void   update();
    void   blinkIPAddress();
    void   print_motor_currents();
    bool   updateEncoderPositions();
    void   setTargets(float xTarget, float yTarget, float zTarget, bool tl = true, bool tr = true, bool bl = true, bool br = true);
    void   setEncoderGeometry(float beltToothSpacing, float encoderTeeth);
    double getTargetX();
    double getTargetY();
    double getTargetZ();
    void   recomputePID();
    void   serviceMotionDrive();
    /** Drives all four belts to the final planned lengths with the breakaway
     *  assist settle profile.  Returns false if an axis has no fresh encoder
     *  sample.  Used only by the post-jog settle; real motion keeps using
     *  recomputePID(). */
    bool   recomputeSavedAnchorSettle();

    //Save and load z-axis position, set z-stop
    void saveZPos();
    void loadZPos();
    void logLoadZPosDebug();
    /** Sets the 'bottom' Z position, this is a 'stop' beyond which travel cannot continue */
    void setZStop();

    //Save and load belt positions
    void saveBeltPositions();
    void loadBeltPositions();
    void markBeltPositionsStale();

    void stopMotors();
    /** Raises Z axis to Z home + 2mm to prevent workpiece damage after stop */
    void raiseZ();

    void   stop();
    void   eStop(String message = "Emergency stop triggered.");
    void   panic();
    void   resetUpdateWatchdog();

    /** Clears a latched error or watchdog condition and turns the red LED off.
     *  Called when the user clears the alarm with $X.  Returns true if a latched
     *  condition was actually cleared.  Before this existed both latches were
     *  permanent and the only recovery was a power cycle. */
    bool   clearError();

    // Set true during file/firmware uploads to suppress the update-loop watchdog.
    // Flash write operations stall both CPU cores; without this flag the 100 ms
    // watchdog fires spuriously and latches the red LED until a power cycle.
    volatile bool uploadInProgress = false;
    String axis_id_to_label(int axis_id);
    void   safety_control();
    bool   axis_homed[4] = { false, false, false, false };

    bool extended[ARM_COUNT] = { false, false, false, false };

    bool takeSlack = false;

    bool safetyOn = true;

    Calibration calibration;

    void getInfo();
    bool telemetry_enabled = false;
    // TODO: probably need to use this for all fields in telemetry, but we'll try without first
    // SemaphoreHandle_t telemetry_mutex = xSemaphoreCreateMutex();
    TelemetryData get_telemetry_data();
    // turns on or off telemetry gathering
    void set_telemetry(bool enabled);
    void dump_telemetry(const char* filename);
    // writes whatever is in teh telemetry buffer to SD card
    void write_telemetry_buffer(uint8_t* buffer, size_t length);

    //These are the current targets set by the setTargets function used for moving the machine during normal operations
    double targetX = 0;
    double targetY = 0;
    double targetZ = 0;

    MotorUnit axis[ARM_COUNT];

    bool readingFromSD = false;  //Used to turn off reading from the encoders when reading from the - i dont think we need this anymore TODO
    bool using_default_config = false;
    QWIICMUX I2CMux;

    bool   error = false;
    String errorMessage;

    void test_();
    void reset_all_axis();
    //keep track of where Maslow actually is
    double x;
    double y;
    float  jogMaxFeed = 800.0f;  // Cartesian XY manual jog limit in mm/min.  500 was
                                 // the 11-11 stability choice; the sled tracked cleanly
                                 // at 500 on 11-13 (peak 0.5 mm), so 800 buys speed
                                 // without spending the 2.5 mm settle budget.  Override
                                 // with Maslow_Jog_Max_Feed in maslow.yaml.
    float  scaleX = 1.0;
    float  scaleY = 1.0;

    // Work area constraints
    float workAreaX             = 2440.0;
    float workAreaY             = 1220.0;
    float workAreaCenterOffsetX = 0.0;
    float workAreaCenterOffsetY = 0.0;

    // Park position (machine coordinates, Z moved first)
    float parkZ = 2.0;
    float parkX = 0.0;
    float parkY = 0.0;

    bool test         = false;
    bool debugEnabled = false;

    // ---- Motion diagnostics: $MTRACE waveform + $MJOGE / $MTUNE measurement ----
    // 2026-11-17 13:35 field report: vibration, X drift on a Y-only jog, worse on
    // diagonals.  Deciding between "sampling-rate limit cycle" and "stick-slip
    // friction" needs the actual loop rate and a per-axis waveform, so both are
    // measurable on the machine instead of guessed from source.
    // Trace rate limits.  The control loop samples the encoders at 250 Hz
    // (Maslow.cpp encoderReadPeriodUs = 1000000/250), so a frame rate above that
    // would print the same PWM twice and add nothing but console load.
    static constexpr uint16_t TRACE_MIN_RATE_HZ   = 5;
    static constexpr uint16_t TRACE_MAX_RATE_HZ   = 250;
    static constexpr uint16_t TRACE_RATE_LEGACY_HZ = 10;  // $MTRACE=1, unchanged
    static constexpr uint16_t TRACE_FRAMES_LEGACY  = 200; // $MTRACE=1, unchanged
    static constexpr uint16_t TRACE_FRAMES_DENSE   = 400; // any explicit rate

    void setMotionTrace(bool enabled,
                        uint16_t rateHz   = TRACE_RATE_LEGACY_HZ,
                        uint16_t frameCap = TRACE_FRAMES_LEGACY);
    bool motionTraceEnabled() const { return motionTraceOn; }
    // Actual configured values, echoed by $MTRACE with no argument.
    uint16_t motionTraceRateHz() const { return traceRateHz; }
    uint16_t motionTraceFrameCap() const { return traceFrameCap; }
    // Measured over the last completed 1 s window.
    uint32_t measuredUpdateHz() const { return loopHz; }
    uint32_t measuredEncoderHz() const { return encoderHz; }
    uint32_t lastMotionDurationMs() const { return motionDurationMs; }
    // One-line summary of the rates above, used by $MTUNE and the jog-end report.
    void logMotionStats(const char* tag) const;

private:
    bool     motionTraceOn = false;
    uint32_t motionTraceStart = 0, motionTraceNext = 0;
    uint16_t motionTraceFrames = 0;
    double   motionTraceLastLength[ARM_COUNT] = {};
    uint32_t motionTraceLastMs = 0;
    uint16_t traceRateHz       = TRACE_RATE_LEGACY_HZ;
    uint16_t traceFrameCap     = TRACE_FRAMES_LEGACY;
    uint16_t tracePeriodMs     = 100;
    // 2026-11-17 21:40: a 250 Hz dither sampled at 10 Hz aliases into a fake
    // 0.1-1 Hz wave, so the err/pwm columns of a slow trace cannot even prove
    // that the drive is dithering.  These accumulators are updated on every
    // loop pass and printed once per frame; rev/window_s is a lower bound on the
    // per-axis dither frequency and aliasing cannot hide it.
    int8_t   tracePwmSign[ARM_COUNT]  = {};  // last non-zero PWM sign (-1/0/+1)
    uint16_t traceRev[ARM_COUNT]      = {};  // PWM sign changes across 0, this window
    double   traceErrMin[ARM_COUNT]   = {};  // per-axis position error extremes
    double   traceErrMax[ARM_COUNT]   = {};
    double   tracePwmPeak[ARM_COUNT]  = {};  // max |PWM| this window
    bool     traceWindowFresh         = true;
    // D0 counters: update() calls and encoder read passes per second.
    uint32_t loopCount = 0, loopWindowStart = 0, loopHz = 0;
    uint32_t encoderSampleCount = 0, encoderWindowStart = 0, encoderHz = 0;
    // Duration of the last Jog/Cycle segment (state entry -> return to Idle).
    bool     motionRunning = false;
    uint32_t motionStartMs = 0, motionDurationMs = 0;
    void     serviceMotionTrace(uint32_t now);
    void     accumulateMotionTraceWindow();
    void     resetMotionTraceWindow();
    void     updateLoopRates(uint32_t now);

    //Used to keep track of how often the PID controller is updated
    unsigned long lastCallToPID    = millis();
    unsigned long lastMiss         = millis();
    unsigned long lastCallToUpdate = millis();
    unsigned long extendCallTimer  = millis();
    unsigned long complyCallTimer  = millis();
    unsigned int  panicCount       = 0;
    bool          watchdogFired    = false;

    //Stores a reference to the global system runtime function to be called when blocking operations are needed
    void (*_sys_rt)() = nullptr;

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

    bool HeartBeatEnabled = true;
    void log_telem_hdr_csv();
    void log_telem_pt_csv(TelemetryData data);
    float currentZHome() const;
};

extern Maslow_& Maslow;

// actual task loop for gathering telemetry data (runs on utility core)
void telemetry_loop(void* unused);
