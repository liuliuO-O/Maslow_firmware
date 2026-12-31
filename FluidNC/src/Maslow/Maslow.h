// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#pragma once
#include <Arduino.h>
#include "MaslowEnums.h"
#include "MotorUnit.h"
#include "MotionDiagnostics.h"
#include "BeltMotionControl.h"
#include "WheelMotion.h"
#include "Calibration.h"
#include "../System.h"  // sys.*
#include "../Planner.h"
#include <nvs.h>
#include "FreeRTOS.h"
#include "semphr.h"

#include "BeltMux.h"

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
    int    failingEncoder(String& why, bool includeRecent, uint32_t now);
    bool   driverFaultActive() const;  // 检测共用故障输入。
    bool   motionFaultActive() const;  // 检测阻止运动的故障。
    bool   startupSelfTestPassed() const { return startupSelfTestsPassed; }
    bool setTargets(float xTarget, float yTarget, float zTarget, bool relative = false);
    void   setEncoderGeometry(float beltToothSpacing, float encoderTeeth);
    double getTargetX();
    double getTargetY();
    double getTargetZ();
    void   recomputePID();
    void recordMotion(MotionDiagnostics::Mode mode, int waypoint, unsigned mask);
    void finishMotion(bool stopped = false);
    JogHistory::Frame jogFrame(uint32_t elapsed);
    void printJogFrame();
    void recordJogCommand(const float* start, const float* target, float feed);
    void recordJogEvent(uint32_t now);
    float jogRequestedX = 0, jogRequestedY = 0;
    uint32_t jogCommandId = 0;
    bool jogCancelled = false;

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
    /** 停止后清除运动队列并同步有效带长。 */
    void haltMotionAfterStop();

    void   stop();
    void   eStop(String message = "Emergency stop triggered.");
    void   panic(const String& reason = "Maslow panic");
    void   handleControllerAlarm(const String& reason);
    void   reportLastAlarm();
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
    static const char* armLabel(int arm) {
        static const char* const labels[] = { "TL", "TR", "BL", "BR" };
        return arm >= 0 && arm < ARM_COUNT ? labels[arm] : "?";
    }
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
    MotionDiagnostics motionDiagnostics;
    void recordIdleHold(uint32_t now, State previous);
    IdleHold::Window idleWindows[ARM_COUNT];
    uint32_t idleStart = 0, idleLastLog = 0, idleJogId = 0;
    bool idleLogging = false;
    BeltMotion::Tracker beltTrack[ARM_COUNT];
    bool beltDebug = false;  // RAM only, enabled at idle
    uint32_t spoolLogTime = 0;
    WheelMotion::Output wheelOutput[ARM_COUNT];
    WheelMotion::LoadGuard loadGuard[ARM_COUNT];
    WheelMotion::SlackGuard slackGuard[ARM_COUNT];
    WheelMotion::FeedGuard feedGuard;
    BeltMotion::FollowGuard followGuard[ARM_COUNT];
    bool beltHoldRequested = false;
    uint32_t beltHoldTime = 0;
    BeltMotion::History beltHistory;
    BeltMotion::HoldRecovery beltRecovery;
    uint32_t holdLogTime = 0;
    void serviceBeltHistory();
    JogHistory jogHistory, pendingJog;

    bool readingFromSD = false;  //Used to turn off reading from the encoders when reading from the - i dont think we need this anymore TODO
    bool using_default_config = false;
    Spider::BeltMux<TwoWire> I2CMux;

    bool   error = false;
    String errorMessage;

    void test_();
    void reset_all_axis();
    //keep track of where Maslow actually is
    double x;
    double y;
    float  scaleX = 1.0;
    float  scaleY = 1.0;

    Spider::Travel travel[ARM_COUNT];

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

private:
    // 官方 v1.28：记录最近一次异常统计窗口。
    uint32_t encoderTroubleReads[ARM_COUNT] = {}, encoderTroubleFailures[ARM_COUNT] = {};
    uint32_t encoderTroubleMs[ARM_COUNT] = {};
    String encoderStopReason;
    String lastAlarmReason;
    uint32_t lastAlarmReport = 0;

    //Used to keep track of how often the PID controller is updated
    unsigned long lastCallToPID    = millis();
    unsigned long lastMiss         = millis();
    unsigned long lastCallToUpdate = millis();
    unsigned long extendCallTimer  = millis();
    unsigned long complyCallTimer  = millis();
    unsigned int  panicCount       = 0;
    bool          watchdogFired    = false;
    bool          startupSelfTestsPassed = false;
    bool          servoFaultReported = false;
    uint32_t      servoFaultStartMs = 0;
    void          reportDriverFault();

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
