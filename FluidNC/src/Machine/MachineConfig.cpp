// Copyright (c) 2021 -  Stefan de Bruijn
// Copyright (c) 2021 -  Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "MachineConfig.h"

#include "../Kinematics/Kinematics.h"
#include "../Kinematics/MaslowKinematics.h"

#include "../Motors/MotorDriver.h"
#include "../Motors/NullMotor.h"

#include "../Spindles/NullSpindle.h"
#include "../UartChannel.h"

#include "../SettingsDefinitions.h"  // config_filename
#include "../FileStream.h"

#include "../Configuration/Parser.h"
#include "../Configuration/ParserHandler.h"
#include "../Configuration/Validator.h"
#include "../Configuration/AfterParse.h"
#include "../Configuration/ParseException.h"
#include "../Config.h"  // ENABLE_*

#include "../Maslow/Maslow.h"  // using_default_config

#include <cstdio>
#include <cstring>
#include <atomic>

Machine::MachineConfig* config;

// TODO FIXME: Split this file up into several files, perhaps put it in some folder and namespace Machine?

namespace Machine {
    void MachineConfig::group(Configuration::HandlerBase& handler) {
        handler.item("board", _board);
        handler.item("name", _name);
        handler.item("meta", _meta);

        groupM4Items(handler);

        // Maslow M4 - Limited sections
        handler.section("stepping", _stepping);

        handler.section("uart1", _uarts[1], 1);

        // The following could all be commented out and left to defaults from FluidNC
        // uart2, uart_channel1, uart_channel2, i2so, i2c0, i2c1,
        // kinematics,
        // control, coolant, probe, macros, start, parking, user_outputs, oled
        handler.section("uart2", _uarts[2], 2);

        handler.section("uart_channel1", _uart_channels[1]);
        handler.section("uart_channel2", _uart_channels[2]);

        handler.section("i2so", _i2so);

        handler.section("i2c0", _i2c[0], 0);
        handler.section("i2c1", _i2c[1], 1);

        handler.section("spi", _spi);
        handler.section("sdcard", _sdCard);

        handler.section("kinematics", _kinematics);
        handler.section("axes", _axes);

        handler.section("control", _control);
        handler.section("coolant", _coolant);
        handler.section("probe", _probe);
        handler.section("macros", _macros);

        handler.section("start", _start);
        handler.section("parking", _parking);

        handler.section("user_outputs", _userOutputs);

        handler.section("oled", _oled);

        Spindles::SpindleFactory::factory(handler, _spindles);

        // Maslow M4 Specific?
        Listeners::SysListenerFactory::factory(handler, _sysListeners);

        // TODO: Consider putting these under a gcode: hierarchy level? Or motion control?
        // The following could all be commented out and left to defaults from FluidNC
        handler.item("arc_tolerance_mm", _arcTolerance, 0.001, 1.0);
        handler.item("junction_deviation_mm", _junctionDeviation, 0.01, 1.0);
        handler.item("verbose_errors", _verboseErrors);
        handler.item("report_inches", _reportInches);
        handler.item("enable_parking_override_control", _enableParkingOverrideControl);
        handler.item("use_line_numbers", _useLineNumbers);
        handler.item("planner_blocks", _planner_blocks, 10, 120);
    }

    void MachineConfig::groupM4Items(Configuration::HandlerBase& handler) {
        handler.item(M + "_vertical", Maslow.calibration.orientation);
        handler.item(M + "_calibration_grid_width_mm_X", Maslow.calibration.calibration_grid_width_mm_X, 0, 3000);
        handler.item(M + "_calibration_grid_height_mm_Y", Maslow.calibration.calibration_grid_height_mm_Y, 0, 3000);
        handler.item(M + "_calibration_grid_size", Maslow.calibration.calibrationGridSize, 3, 9);

        handler.item(M + "_Retract_Current_Threshold", Maslow.calibration.retractCurrentThreshold, 0, 3500);
        handler.item(M + "_Acceptable_Calibration_Threshold", Maslow.calibration.acceptableCalibrationThreshold, 0, 1);
        handler.item(M + "_Apply_Tension_Belt_Retraction_Limit", Maslow.calibration.applyTensionBeltRetractionLimitMm, 0.0, 4250.0);
        handler.item(M + "_Apply_Tension_Allow_Limiting", Maslow.calibration.applyTensionAllowLimiting);
        // 保留旧配置的解析兼容性，执行与自动回写另按物料上界严格拒绝，禁止自动截到带尾。
        handler.item(M + "_Extend_Dist", Maslow.calibration.extendDist, 0, 4250);

        // 默认行程由 Spider::Travel 提供。保留已有自定义行程，避免配置回写丢失限位。
        bool includeTravel = handler.handlerType() != Configuration::HandlerType::Generator;
        for (const auto& limit : Maslow.travel) {
            if (limit.minimum != 0 || limit.maximum != Spider::netLength) includeTravel = true;
        }
        if (includeTravel) {
            handler.item(M + "_TL_Min_mm", Maslow.travel[_TL].minimum, 0.0, double(Spider::netLength));
            handler.item(M + "_TL_Max_mm", Maslow.travel[_TL].maximum, 0.0, double(Spider::netLength));
            handler.item(M + "_TR_Min_mm", Maslow.travel[_TR].minimum, 0.0, double(Spider::netLength));
            handler.item(M + "_TR_Max_mm", Maslow.travel[_TR].maximum, 0.0, double(Spider::netLength));
            handler.item(M + "_BL_Min_mm", Maslow.travel[_BL].minimum, 0.0, double(Spider::netLength));
            handler.item(M + "_BL_Max_mm", Maslow.travel[_BL].maximum, 0.0, double(Spider::netLength));
            handler.item(M + "_BR_Min_mm", Maslow.travel[_BR].minimum, 0.0, double(Spider::netLength));
            handler.item(M + "_BR_Max_mm", Maslow.travel[_BR].maximum, 0.0, double(Spider::netLength));
        }

        handler.item(M + "_Scale_X", Maslow.scaleX, .8, 1.2);
        handler.item(M + "_Scale_Y", Maslow.scaleY, .8, 1.2);
        handler.item(M + "_debugEnabled", Maslow.debugEnabled);

        // Work area constraints
        handler.item(M + "_Work_Area_X", Maslow.workAreaX, 1.0, 10000.0);
        handler.item(M + "_Work_Area_Y", Maslow.workAreaY, 1.0, 10000.0);
        handler.item(M + "_Work_Area_Center_Offset_X", Maslow.workAreaCenterOffsetX, -5000.0, 5000.0);
        handler.item(M + "_Work_Area_Center_Offset_Y", Maslow.workAreaCenterOffsetY, -5000.0, 5000.0);

        // Material thickness parameters - temporary storage for machine-level config
        handler.item(M + "_spoilboardThickness", _tempSpoilboardThickness, 0.0, 50.0);
        handler.item(M + "_workThickness", _tempWorkThickness, 0.0, 50.0);

        // Park position settings (machine coordinates, Z is lifted first)
        handler.item(M + "_Park_Z", Maslow.parkZ, -100.0, 100.0);
        handler.item(M + "_Park_X", Maslow.parkX, -10000.0, 10000.0);
        handler.item(M + "_Park_Y", Maslow.parkY, -10000.0, 10000.0);
    }

    void MachineConfig::afterParse() {
        if (_axes == nullptr) {
            log_config_error(M + "M4 expects the 'axes' section to be defined in the file or the default config");
            // The following is NOT expected to yield the correct result for the M4
            _axes = new Axes();
        }

        // coolant, kinematics, probe, userOutputs all run with their FluidNC defaults
        if (_coolant == nullptr) {
            _coolant = new CoolantControl();
        }

        if (_kinematics == nullptr) {
            _kinematics = new Kinematics();
        }

        if (_probe == nullptr) {
            _probe = new Probe();
        }

        if (_userOutputs == nullptr) {
            _userOutputs = new UserOutputs();
        }

        if (_sdCard == nullptr) {
            log_config_error(M + " M4 expects the 'scCard' section to be defined in the file or the default config");
            // The following is NOT expected to yield the correct result for the M4
            _sdCard = new SDCard();
        }

        if (_spi == nullptr) {
            log_config_error(M + " M4 expects the 'spi' section to be defined in the file or the default config");
            // The following is NOT expected to yield the correct result for the M4
            _spi = new SPIBus();
        }

        if (_stepping == nullptr) {
            log_config_error(M + " M4 expects the 'stepping' section to be defined in the file or the default config");
            // The following is NOT expected to yield the correct result for the M4
            _stepping = new Stepping();
        }

        // Synchronize machine-level material thickness parameters with MaslowKinematics
        auto maslowKinematics = ::Kinematics::getMaslowKinematics();
        if (maslowKinematics != nullptr) {
            maslowKinematics->setSpoilboardThickness(_tempSpoilboardThickness);
            maslowKinematics->setWorkThickness(_tempWorkThickness);
        }

        // We do not auto-create an I2SO bus config node
        // Only if an i2so section is present will config->_i2so be non-null
        // control, start, parking all run with their FluidNC defaults
        if (_control == nullptr) {
            _control = new Control();
        }

        if (_start == nullptr) {
            _start = new Start();
        }

        if (_parking == nullptr) {
            _parking = new Parking();
        }

        if (_spindles.size() == 0) {
            _spindles.push_back(new Spindles::Null());
        }

        // Precaution in case the full spindle initialization does not happen
        // due to a configuration error
        spindle = _spindles[0];

        uint32_t next_tool = 100;
        for (auto s : _spindles) {
            if (s->_tool == -1) {
                s->_tool = next_tool++;
            }
        }

        // macros runs with its FluidNC defaults
        if (_macros == nullptr) {
            _macros = new Macros();
        }
    }

    // 仅用于配置恢复。坐标、轴序、步进信号与 data/maslow.yaml 一致。
    // 外部配置丢失时仍保留 using_default_config 联锁。
    const std::string defaultConfig = R"SPIDER(board: Maslow
name: Default (Spider S3 Board)
Maslow_vertical: false
Maslow_calibration_grid_width_mm_X: 0
Maslow_calibration_grid_height_mm_Y: 0
Maslow_calibration_grid_size: 3
Maslow_Retract_Current_Threshold: 700
Maslow_Acceptable_Calibration_Threshold: 0.45
Maslow_Apply_Tension_Belt_Retraction_Limit: 300.0
Maslow_Apply_Tension_Allow_Limiting: true
Maslow_Extend_Dist: 661.356445
Maslow_Scale_X: 1.0
Maslow_Scale_Y: 1.0
Maslow_Work_Area_X: 600.000000
Maslow_Work_Area_Y: 600.000000
Maslow_Work_Area_Center_Offset_X: 0.000000
Maslow_Work_Area_Center_Offset_Y: 0.000000
Maslow_spoilboardThickness: 0.0
Maslow_workThickness: 0.0
Maslow_Park_Z: 2.0
Maslow_Park_X: 0.0
Maslow_Park_Y: 0.0
spi:
  miso_pin: gpio.13
  mosi_pin: gpio.11
  sck_pin: gpio.12
sdcard:
  card_detect_pin: NO_PIN
  cs_pin: gpio.10
  frequency_hz: 8000000
stepping:
  engine: Timed
  idle_ms: 240
  pulse_us: 4
  dir_delay_us: 0
  disable_delay_us: 0
  segments: 12
uart1:
  txd_pin: gpio.1
  rxd_pin: gpio.2
  baud: 115200
  mode: 8N1
kinematics:
  MaslowKinematics:
    tlX: 0.000000
    tlY: 1000.000000
    tlZ: 0.000000
    trX: 1000.000000
    trY: 1000.000000
    trZ: 0.000000
    blX: 0.000000
    blY: 0.000000
    blZ: 0.000000
    brX: 1000.000000
    brY: 0.000000
    brZ: 0.000000
    beltEndExtension: 10.0
    armLength: 140.25
    beltToothSpacing: 1.9988
    encoderTeeth: 22.0
    maxSegmentLength: 5.0
    fixedZ: true
axes:
  a:
    steps_per_mm: 80
    max_rate_mm_per_min: 2000
    acceleration_mm_per_sec2: 50
    max_travel_mm: 4000
    soft_limits: false
    homing:
      cycle: -1
    motor0:
      null_motor:
  b:
    steps_per_mm: 80
    max_rate_mm_per_min: 2000
    acceleration_mm_per_sec2: 50
    max_travel_mm: 4000
    soft_limits: false
    homing:
      cycle: -1
    motor0:
      null_motor:
  c:
    steps_per_mm: 80
    max_rate_mm_per_min: 2000
    acceleration_mm_per_sec2: 50
    max_travel_mm: 4000
    soft_limits: false
    homing:
      cycle: -1
    motor0:
      null_motor:
  d:
    steps_per_mm: 80
    max_rate_mm_per_min: 2000
    acceleration_mm_per_sec2: 50
    max_travel_mm: 4000
    soft_limits: false
    homing:
      cycle: -1
    motor0:
      null_motor:
  z:
    max_rate_mm_per_min: 400
    acceleration_mm_per_sec2: 10
    max_travel_mm: 100
    steps_per_mm: 100
    homing:
      cycle: -1
    motor0:
      tmc_2209:
        addr: 0
        step_pin: gpio.15
        direction_pin: gpio.16
        uart_num: 1
        r_sense_ohms: 0.110
        run_amps: 1.000
        hold_amps: 0.500
        microsteps: 1
        stallguard: 0
        stallguard_debug: false
        toff_disable: 0
        toff_stealthchop: 5
        toff_coolstep: 3
        run_mode: StealthChop
        homing_mode: StealthChop
        use_enable: true
    motor1:
      tmc_2209:
        addr: 1
        step_pin: gpio.46
        direction_pin: NO_PIN
        uart_num: 1
        r_sense_ohms: 0.110
        run_amps: 1.000
        hold_amps: 0.500
        microsteps: 1
        stallguard: 0
        stallguard_debug: false
        toff_disable: 0
        toff_stealthchop: 5
        toff_coolstep: 3
        run_mode: StealthChop
        homing_mode: StealthChop
        use_enable: true
)SPIDER";

    bool MachineConfig::load() {
        bool configOkay;

        // If the system crashes we skip the config file and use the default
        // builtin config.  This helps prevent reset loops on bad config files.
        esp_reset_reason_t reason = esp_reset_reason();

        // TEST: Uncomment the following to mock an ESP panic reset
        //reason = ESP_RST_PANIC;

        // Always try to load the user config file, even after a panic.
        // The default config is now fixed and will be used as fallback if needed.
        if (reason == ESP_RST_PANIC) {
            log_warn("Previous boot ended in panic - attempting to load config anyway");
        }
        configOkay = load_file(config_filename->get());

        if (!configOkay) {
            log_info("Using default configuration");
            configOkay                  = load_yaml(new StringRange(defaultConfig.c_str()));
            Maslow.using_default_config = true;
        }
        //configOkay = load(config_filename->get());
        return configOkay;
    }

    bool MachineConfig::load_file(const char* filename) {
        try {
            FileStream file(std::string { filename }, "r", "");

            auto filesize = file.size();
            if (filesize <= 0) {
                log_config_error("Configuration file:" << filename << " is empty");
                return false;
            }

            char* buffer     = new char[filesize + 1];
            buffer[filesize] = '\0';
            auto actual      = file.read(buffer, filesize);
            if (actual != filesize) {
                log_config_error("Configuration file:" << filename << " read error");
                return false;
            }
            log_info("Configuration file:" << filename);
            bool retval = load_yaml(new StringRange(buffer, buffer + filesize));
            delete[] buffer;
            return retval;
        } catch (...) {
            log_config_error("Cannot open configuration file:" << filename);
            return false;
        }
    }

    bool MachineConfig::load_yaml(StringRange* input) {
        bool successful = false;
        try {
            Configuration::Parser        parser(input->begin(), input->end());
            Configuration::ParserHandler handler(parser);

            // instance() is by reference, so we can just get rid of an old instance and
            // create a new one here:
            {
                auto& machineConfig = instance();
                if (machineConfig != nullptr) {
                    delete machineConfig;
                }
                machineConfig = new MachineConfig();
            }
            config = instance();

            handler.enterSection("machine", config);

            log_debug("Running after-parse tasks");

            try {
                Configuration::AfterParse afterParse;
                config->afterParse();
                config->group(afterParse);
            } catch (std::exception& ex) { log_error("Validation error: " << ex.what()); }

            log_debug("Checking configuration");

            try {
                Configuration::Validator validator;
                config->validate();
                config->group(validator);
            } catch (std::exception& ex) { log_config_error("Validation error: " << ex.what()); }

            // log_info("Heap size after configuation load is " << uint32_t(xPortGetFreeHeapSize()));

            successful = (sys.state() != State::ConfigAlarm);

            if (!successful) {
                log_config_error("Configuration is invalid");
            }
        } catch (const Configuration::ParseException& ex) {
            sys.set_state(State::ConfigAlarm);
            log_config_error("Configuration parse error on line " << ex.LineNumber() << ": " << ex.What());
        } catch (const AssertionFailed& ex) {
            sys.set_state(State::ConfigAlarm);
            // Get rid of buffer and return
            log_config_error("Configuration loading failed: " << ex.what());
        } catch (std::exception& ex) {
            sys.set_state(State::ConfigAlarm);
            // Log exception:
            log_config_error("Configuration validation error: " << ex.what());
        } catch (...) {
            sys.set_state(State::ConfigAlarm);
            // Get rid of buffer and return
            log_config_error("Unknown error while processing config file");
        }
        delete[] input;

        std::atomic_thread_fence(std::memory_order::memory_order_seq_cst);

        return successful;
    }

    MachineConfig::~MachineConfig() {
        delete _axes;
        delete _i2so;
        delete _coolant;
        delete _probe;
        delete _sdCard;
        delete _spi;
        delete _control;
        delete _macros;

        // Maslow M4 specific?
        delete _extenders;

        // Also, what about ...
        /*
        delete _kinematics;
        delete _stepping;
        delete _userOutputs;
        delete _start;
        delete _parking;
        delete _oled;
        */

        // And proper deletion of
        // _i2c[MAX_N_I2C], _uart_channels[MAX_N_UARTS], _uarts[MAX_N_UARTS]
    }
}
