// Copyright (c) 2020 Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "Settings.h"

#include "Machine/MachineConfig.h"
#include "Configuration/RuntimeSetting.h"
#include "Configuration/AfterParse.h"
#include "Configuration/Validator.h"
#include "Configuration/ParseException.h"
#include "Machine/Axes.h"
#include "Regex.h"
#include "WebUI/Authentication.h"
#include "WebUI/WifiConfig.h"
#include "Report.h"
#include "MotionControl.h"
#include "System.h"
#include "Limits.h"               // homingAxes
#include "SettingsDefinitions.h"  // build_info, config_filename
#include "Protocol.h"             // LINE_BUFFER_SIZE
#include "UartChannel.h"          // Uart0.write()
#include "FileStream.h"           // FileStream()
#include "xmodem.h"               // xmodemReceive(), xmodemTransmit()
#include "StartupLog.h"           // startupLog
#include "Driver/fluidnc_gpio.h"  // gpio_dump()
#include "Maslow/Maslow.h"
#include "Maslow/Calibration.h"

#include "FluidPath.h"

#include <cstring>
#include <cmath>
#include <cstdlib>
#include <map>
#include <filesystem>

// WG Readable and writable as guest
// WU Readable and writable as user and admin
// WA Readable as user and admin, writable as admin

// If authentication is disabled, auth_level will be LEVEL_ADMIN
static bool auth_failed(Word* w, const char* value, WebUI::AuthenticationLevel auth_level) {
    permissions_t permissions = w->getPermissions();
    switch (auth_level) {
        case WebUI::AuthenticationLevel::LEVEL_ADMIN:  // Admin can do anything
            return false;                              // Nothing is an Admin auth fail
        case WebUI::AuthenticationLevel::LEVEL_GUEST:  // Guest can only access open settings
            return permissions != WG;                  // Anything other than RG is Guest auth fail
        case WebUI::AuthenticationLevel::LEVEL_USER:   // User is complicated...
            if (!value) {                              // User can read anything
                return false;                          // No read is a User auth fail
            }
            return permissions == WA;  // User cannot write WA
        default:
            return true;
    }
}

// Replace GRBL realtime characters with the corresponding URI-style
// escape sequence.
static std::string uriEncodeGrblCharacters(const char* clear) {
    std::string escaped;
    char        c;
    while ((c = *clear++) != '\0') {
        switch (c) {
            case '%':  // The escape character itself
                escaped += "%25";
                break;
            case '!':  // Cmd::FeedHold
                escaped += "%21";
                break;
            case '?':  // Cmd::StatusReport
                escaped += "%3F";
                break;
            case '~':  // Cmd::CycleStart
                escaped += "%7E";
                break;
            default:
                escaped += c;
                break;
        }
    }
    return escaped;
}

// Replace URI-style escape sequences like %HH with the character
// corresponding to the hex number HH.  This works with any escaped
// characters, not only those that are special to Grbl
static char* uriDecode(const char* s) {
    const int   dlen = 100;
    static char decoded[dlen + 1];
    char*       out = decoded;
    char        c;
    while ((c = *s++) != '\0') {
        if (c == '%') {
            if (strlen(s) < 2) {
                log_error("Bad % encoding - too short");
                goto done;
            }
            char escstr[3];
            escstr[0] = *s++;
            escstr[1] = *s++;
            escstr[2] = '\0';
            char*   endptr;
            uint8_t esc = strtol(escstr, &endptr, 16);
            if (endptr != &escstr[2]) {
                log_error("Bad % encoding - not hex");
                goto done;
            }
            c = (char)esc;
        }
        if ((out - decoded) == dlen) {
            log_error("String value too long");
            goto done;
        }
        *out++ = c;
    }
done:
    *out = '\0';
    return decoded;
}

static void show_setting(const char* name, const char* value, const char* description, Channel& out) {
    LogStream s(out, "$");
    s << name << "=" << uriEncodeGrblCharacters(value);
    if (description) {
        s << "    ";
        s << description;
    }
}

void settings_restore(uint8_t restore_flag) {
    if (restore_flag & SettingsRestore::Wifi) {
        WebUI::wifi_config.reset_settings();
    }

    if (restore_flag & SettingsRestore::Defaults) {
        bool restore_startup = restore_flag & SettingsRestore::StartupLines;
        for (Setting* s = Setting::List; s; s = s->next()) {
            if (!s->getDescription()) {
                const char* name = s->getName();
                if (restore_startup) {  // all settings get restored
                    s->setDefault();
                } else if ((strcmp(name, "Line0") != 0) && (strcmp(name, "Line1") != 0)) {  // non startup settings get restored
                    s->setDefault();
                }
            }
        }
        log_info("Settings reset done");
    }
    if (restore_flag & SettingsRestore::Parameters) {
        for (auto idx = CoordIndex::Begin; idx < CoordIndex::End; ++idx) {
            coords[idx]->setDefault();
        }
        coords[gc_state.modal.coord_select]->get(gc_state.coord_system);
        report_wco_counter = 0;  // force next report to include WCO
    }
    log_info("Position offsets reset done");
}

// Get settings values from non volatile storage into memory
static void load_settings() {
    for (Setting* s = Setting::List; s; s = s->next()) {
        s->load();
    }
}

extern void make_settings();
extern void make_user_commands();

namespace WebUI {
    extern void make_web_settings();
}

void settings_init() {
    make_settings();
    WebUI::make_web_settings();
    load_settings();
}

static Error show_help(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    log_to(out, "HLP:", "$$ $+ $# $S $L $G $I $N $x=val $Nx=line $J=line $SLP $C $X $H $F $E=err ~ ! ? ctrl-x");
    return Error::Ok;
}

static Error report_gcode(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    report_gcode_modes(out);
    return Error::Ok;
}

static void show_settings(Channel& out, type_t type) {
    for (Setting* s = Setting::List; s; s = s->next()) {
        if (s->getType() == type && s->getGrblName()) {
            // The following test could be expressed more succinctly with XOR,
            // but is arguably clearer when written out
            show_setting(s->getGrblName(), s->getCompatibleValue(), NULL, out);
        }
    }
}
static Error report_normal_settings(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    show_settings(out, GRBL);  // GRBL non-axis settings
    return Error::Ok;
}
static Error list_grbl_names(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    for (Setting* setting = Setting::List; setting; setting = setting->next()) {
        const char* gn = setting->getGrblName();
        if (gn) {
            log_to(out, "$", gn << " => $" << setting->getName());
        }
    }
    return Error::Ok;
}
static Error list_settings(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    for (Setting* s = Setting::List; s; s = s->next()) {
        const char* displayValue = auth_failed(s, value, auth_level) ? "<Authentication required>" : s->getStringValue();
        if (s->getType() != PIN) {
            show_setting(s->getName(), displayValue, NULL, out);
        }
    }
    return Error::Ok;
}
static Error list_changed_settings(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    for (Setting* s = Setting::List; s; s = s->next()) {
        const char* value = s->getStringValue();
        if (!auth_failed(s, value, auth_level) && strcmp(value, s->getDefaultString())) {
            if (s->getType() != PIN) {
                show_setting(s->getName(), value, NULL, out);
            }
        }
    }
    log_to(out, "(Passwords not shown)");
    return Error::Ok;
}
static Error list_commands(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    for (Command* cp = Command::List; cp; cp = cp->next()) {
        const char* name    = cp->getName();
        const char* oldName = cp->getGrblName();
        LogStream   s(out, "$");
        s << name;
        if (oldName) {
            s << " or $" << oldName;
        }
        const char* description = cp->getDescription();
        if (description) {
            s << " =" << description;
        }
    }
    return Error::Ok;
}
static Error toggle_check_mode(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (sys.state() == State::ConfigAlarm) {
        return Error::ConfigurationInvalid;
    }

    // Perform reset when toggling off. Check g-code mode should only work when
    // idle and ready, regardless of alarm locks. This is mainly to keep things
    // simple and consistent.
    if (sys.state() == State::CheckMode) {
        log_debug("Check mode");
        mc_reset();
        report_feedback_message(Message::Disabled);
    } else {
        if (sys.state() != State::Idle) {
            return Error::IdleError;  // Requires no alarm mode.
        }
        sys.set_state(State::CheckMode);
        report_feedback_message(Message::Enabled);
    }
    return Error::Ok;
}
static Error isStuck() {
    // Block if a control pin is stuck on
    if (config->_control->safety_door_ajar()) {
        rtAlarm = ExecAlarm::ControlPin;
        return Error::CheckDoor;
    }
    if (config->_control->stuck()) {
        log_info("Control pins:" << config->_control->report_status());
        rtAlarm = ExecAlarm::ControlPin;
        return Error::CheckControlPins;
    }
    return Error::Ok;
}
static Error disable_alarm_lock(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (sys.state() == State::ConfigAlarm) {
        return Error::ConfigurationInvalid;
    }
    if (sys.state() == State::Alarm) {
        Error err = isStuck();
        if (err != Error::Ok) {
            return err;
        }
        report_feedback_message(Message::AlarmUnlock);
        sys.set_state(State::Idle);

        // Don't run startup script. Prevents stored moves in startup from causing accidents.
    }  // Otherwise, no effect.

    // Clear any latched Maslow error or update-watchdog condition and turn the red LED off.
    // Those latches outlive the alarm state that raised them, so this runs regardless of the
    // state above; it is deliberately after the isStuck() check, so a genuinely stuck control
    // pin still refuses to unlock.
    Maslow.clearError();

    return Error::Ok;
}
static Error report_ngc(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    report_ngc_parameters(out);
    return Error::Ok;
}
static Error home(AxisMask axisMask) {
    if (axisMask != Machine::Homing::AllCycles) {  // if not AllCycles we need to make sure the cycle is not prohibited
        // if there is a cycle it is the axis from $H<axis>
        auto n_axis = config->_axes->_numberAxis;
        for (int axis = 0; axis < n_axis; axis++) {
            if (bitnum_is_true(axisMask, axis)) {
                auto axisConfig     = config->_axes->_axis[axis];
                auto homing_allowed = axisConfig->_homing->_allow_single_axis;
                if (!homing_allowed)
                    return Error::SingleAxisHoming;
            }
        }
    }

    if (sys.state() == State::ConfigAlarm) {
        return Error::ConfigurationInvalid;
    }
    if (!Machine::Axes::homingMask) {
        return Error::SettingDisabled;
    }

    if (config->_control->safety_door_ajar()) {
        return Error::CheckDoor;  // Block if safety door is ajar.
    }

    Machine::Homing::run_cycles(axisMask);

    do {
        protocol_execute_realtime();
    } while (sys.state() == State::Homing);

    settings_execute_startup();

    return Error::Ok;
}
static Error home_all(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    AxisMask requestedAxes = Machine::Homing::AllCycles;
    auto     retval        = Error::Ok;

    // value can be a list of cycle numbers like "21", which will run homing cycle 2 then cycle 1,
    // or a list of axis names like "XZ", which will home the X and Z axes simultaneously
    if (value) {
        int ndigits = 0;
        for (int i = 0; i < strlen(value); i++) {
            char cycleName = value[i];
            if (isdigit(cycleName)) {
                if (!Machine::Homing::axis_mask_from_cycle(cycleName - '0')) {
                    log_error("No axes for homing cycle " << cycleName);
                    return Error::InvalidValue;
                }
                ++ndigits;
            }
        }
        if (ndigits) {
            if (ndigits != strlen(value)) {
                log_error("Invalid homing cycle list");
                return Error::InvalidValue;
            } else {
                for (int i = 0; i < strlen(value); i++) {
                    char cycleName = value[i];
                    requestedAxes  = Machine::Homing::axis_mask_from_cycle(cycleName - '0');
                    retval         = home(requestedAxes);
                    if (retval != Error::Ok) {
                        return retval;
                    }
                }
                return retval;
            }
        }
        if (!config->_axes->namesToMask(value, requestedAxes)) {
            return Error::InvalidValue;
        }
    }

    return home(requestedAxes);
}

static Error home_x(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(X_AXIS));
}
static Error home_y(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(Y_AXIS));
}
static Error home_z(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(Z_AXIS));
}
static Error home_a(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(A_AXIS));
}
static Error home_b(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(B_AXIS));
}
static Error home_c(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(C_AXIS));
}
static std::string limit_set(uint32_t mask) {
    const char* motor0AxisName = "xyzabc";
    std::string s;
    for (int axis = 0; axis < MAX_N_AXIS; axis++) {
        s += bitnum_is_true(mask, Machine::Axes::motor_bit(axis, 0)) ? char(motor0AxisName[axis]) : ' ';
    }
    const char* motor1AxisName = "XYZABC";
    for (int axis = 0; axis < MAX_N_AXIS; axis++) {
        s += bitnum_is_true(mask, Machine::Axes::motor_bit(axis, 1)) ? char(motor1AxisName[axis]) : ' ';
    }
    return s;
}
static Error show_limits(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    log_to(out, "Send ! to exit");
    log_to(out, "Homing Axes : ", limit_set(Machine::Axes::homingMask));
    log_to(out, "Limit Axes : ", limit_set(Machine::Axes::limitMask));
    log_to(out, "  PosLimitPins NegLimitPins Probe");

    const TickType_t interval = 500;
    TickType_t       limit    = xTaskGetTickCount();
    runLimitLoop              = true;
    do {
        TickType_t thisTime = xTaskGetTickCount();
        if (((long)(thisTime - limit)) > 0) {
            log_to(out,
                   ": ",
                   limit_set(Machine::Axes::posLimitMask)
                       << " " << limit_set(Machine::Axes::negLimitMask) << (config->_probe->get_state() ? " P" : ""));
            limit = thisTime + interval;
        }
        vTaskDelay(1);
        protocol_handle_events();
    } while (runLimitLoop);
    log_to(out, "");
    return Error::Ok;
}
static Error go_to_sleep(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    protocol_send_event(&sleepEvent);
    return Error::Ok;
}
static Error get_report_build_info(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value) {
        report_build_info(build_info->get(), out);
        return Error::Ok;
    }
    return Error::InvalidStatement;
}
static Error report_startup_lines(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    for (int i = 0; i < config->_macros->n_startup_lines; i++) {
        log_to(out, "$N", i << "=" << config->_macros->startup_line(i));
    }
    return Error::Ok;
}

std::map<const char*, uint8_t, cmp_str> restoreCommands = {
    { "$", SettingsRestore::Defaults },   { "settings", SettingsRestore::Defaults },
    { "#", SettingsRestore::Parameters }, { "gcode", SettingsRestore::Parameters },
    { "*", SettingsRestore::All },        { "all", SettingsRestore::All },
    { "@", SettingsRestore::Wifi },       { "wifi", SettingsRestore::Wifi },
};
static Error restore_settings(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value) {
        return Error::InvalidStatement;
    }
    auto it = restoreCommands.find(value);
    if (it == restoreCommands.end()) {
        return Error::InvalidStatement;
    }
    settings_restore(it->second);
    return Error::Ok;
}

static Error showState(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    const State state = sys.state();
    const char* name  = stateName(state);

    log_to(out, "State ", int(state) << " (" << name << ")");
    return Error::Ok;
}

static Error doJog(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (sys.state() == State::ConfigAlarm) {
        return Error::ConfigurationInvalid;
    }

    // For jogging, you must give gc_execute_line() a line that
    // begins with $J=.  There are several ways we can get here,
    // including  $J, $J=xxx, [J]xxx.  For any form other than
    // $J without =, we reconstruct a $J= line for gc_execute_line().
    if (!value) {
        return Error::InvalidStatement;
    }
    char jogLine[LINE_BUFFER_SIZE];
    strcpy(jogLine, "$J=");
    strcat(jogLine, value);
    return gc_execute_line(jogLine);
}

static Error listAlarms(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (sys.state() == State::ConfigAlarm) {
        log_to(out, "Configuration alarm is active. Check the boot messages for 'ERR'.");
    } else if (rtAlarm != ExecAlarm::None) {
        log_to(out, "Active alarm: ", int(rtAlarm) << " (" << alarmString(rtAlarm));
    }
    if (value) {
        char*   endptr      = NULL;
        uint8_t alarmNumber = uint8_t(strtol(value, &endptr, 10));
        if (*endptr) {
            log_to(out, "Malformed alarm number: ", value);
            return Error::InvalidValue;
        }
        const char* alarmName = alarmString(static_cast<ExecAlarm>(alarmNumber));
        if (alarmName && strcmp(alarmName, "Unknown") != 0) {
            log_to(out, "", alarmNumber << ": " << alarmName);
            return Error::Ok;
        } else {
            log_to(out, "Unknown alarm number: ", alarmNumber);
            return Error::InvalidValue;
        }
    }

    // List all alarms from 0 to 12
    for (int i = 0; i <= 12; i++) {
        log_to(out, "", i << ": " << alarmString(static_cast<ExecAlarm>(i)));
    }
    return Error::Ok;
}

const char* errorString(Error errorNumber) {
    auto it = ErrorNames.find(errorNumber);
    return it == ErrorNames.end() ? NULL : it->second;
}

static Error listErrors(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (value) {
        char* endptr      = NULL;
        int   errorNumber = strtol(value, &endptr, 10);
        if (*endptr) {
            log_to(out, "Malformed error number: ", value);
            return Error::InvalidValue;
        }
        const char* errorName = errorString(static_cast<Error>(errorNumber));
        if (errorName) {
            log_to(out, "", errorNumber << ": " << errorName);
            return Error::Ok;
        } else {
            log_to(out, "Unknown error number: ", errorNumber);
            return Error::InvalidValue;
        }
    }

    for (auto it = ErrorNames.begin(); it != ErrorNames.end(); it++) {
        log_to(out, "", static_cast<int>(it->first) << ": " << it->second);
    }
    return Error::Ok;
}

static Error motor_control(const char* value, bool disable) {
    if (sys.state() == State::ConfigAlarm) {
        return Error::ConfigurationInvalid;
    }

    while (value && isspace(*value)) {
        ++value;
    }
    if (!value || *value == '\0') {
        log_info((disable ? "Dis" : "En") << "abling all motors");
        config->_axes->set_disable(disable);
        return Error::Ok;
    }

    auto axes = config->_axes;

    if (axes->_sharedStepperDisable.defined()) {
        log_error("Cannot " << (disable ? "dis" : "en") << "able individual axes with a shared disable pin");
        return Error::InvalidStatement;
    }

    for (int i = 0; i < config->_axes->_numberAxis; i++) {
        char axisName = axes->axisName(i);

        if (strchr(value, axisName) || strchr(value, tolower(axisName))) {
            log_info((disable ? "Dis" : "En") << "abling " << axisName << " motors");
            axes->set_disable(i, disable);
        }
    }
    return Error::Ok;
}
static Error motor_disable(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return motor_control(value, true);
}

static Error motor_enable(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    return motor_control(value, false);
}

static Error motors_init(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    config->_axes->config_motors();
    return Error::Ok;
}

static Error macros_run(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (value) {
        log_info("Running macro " << *value);
        size_t macro_num = (*value) - '0';
        config->_macros->run_macro(macro_num);
        return Error::Ok;
    }
    log_error("$Macros/Run requires a macro number argument");
    return Error::InvalidStatement;
}

static Error xmodem_receive(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        value = "uploaded";
    }
    FileStream* outfile;
    try {
        outfile = new FileStream(value, "w");
    } catch (...) {
        delay_ms(1000);   // Delay for FluidTerm to handle command echoing
        out.write(0x04);  // Cancel xmodem transfer with EOT
        log_info("Cannot open " << value);
        return Error::UploadFailed;
    }
    pollingPaused = true;
    bool oldCr    = out.setCr(false);
    delay_ms(1000);
    int size = xmodemReceive(&out, outfile);
    out.setCr(oldCr);
    pollingPaused = false;
    if (size >= 0) {
        log_info("Received " << size << " bytes to file " << outfile->path());
    } else {
        log_info("Reception failed or was canceled");
    }
    outfile->fpath().rehash_fs();
    delete outfile;
    return size < 0 ? Error::UploadFailed : Error::Ok;
}

static Error xmodem_send(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        value = "config.yaml";
    }
    FileStream* infile;
    try {
        infile = new FileStream(value, "r");
    } catch (...) {
        log_info("Cannot open " << value);
        return Error::DownloadFailed;
    }
    bool oldCr = out.setCr(false);
    log_info("Sending " << value << " via XModem");
    int size = xmodemTransmit(&out, infile);
    out.setCr(oldCr);
    delete infile;
    if (size >= 0) {
        log_info("Sent " << size << " bytes");
    } else {
        log_info("Sending failed or was canceled");
    }
    return size < 0 ? Error::DownloadFailed : Error::Ok;
}

static Error dump_config(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value) {
        // 直接输出到通道时也要把序列化失败报告给调用方，不能静默返回 Ok
        try {
            Configuration::Generator generator(out);
            config->group(generator);
        } catch (std::exception& ex) {
            log_error("Config dump error: " << ex.what());
            return Error::InvalidStatement;
        } catch (...) {
            log_error("Config dump error: unknown exception");
            return Error::InvalidStatement;
        }
        return Error::Ok;
    }

    // 先写同目录临时文件：序列化过程中出错或被中断时，正式配置保持原样，
    // 不会留下"报告成功、文件却被截断"的配置。使用同一个默认文件系统解析
    // 三个路径，保证 rename 发生在同一文件系统内（原子操作）。
    const std::string tmpName = std::string(value) + ".tmp";
    const std::string bakName = std::string(value) + ".bak";
    FluidPath         targetPath(value, "");
    FluidPath         tmpPath(tmpName.c_str(), "");
    FluidPath         bakPath(bakName.c_str(), "");

    FileStream* ss = nullptr;
    try {
        // Use a file on the local file system unless there is an explicit prefix like /sd/
        ss = new FileStream(tmpName.c_str(), "w", "");
    } catch (Error err) {
        log_error("Cannot create temporary config file " << tmpName << " err=" << static_cast<int>(err));
        std::error_code cleanupEc;
        stdfs::remove(tmpPath, cleanupEc);
        return err;
    }

    bool dumpFailed = false;
    try {
        Configuration::Generator generator(*ss);
        config->group(generator);
    } catch (std::exception& ex) {
        log_error("Config dump error: " << ex.what());
        dumpFailed = true;
    } catch (Error err) {
        log_error("Config dump error: err=" << static_cast<int>(err));
        dumpFailed = true;
    } catch (...) {
        log_error("Config dump error: unknown exception");
        dumpFailed = true;
    }

    // 先更新临时文件的文件系统哈希再关闭它，最后执行重命名，
    // 保证新配置对 WebUI 立即可见；delete 只在这里发生一次。
    ss->fpath().rehash_fs();
    drain_messages();
    delete ss;
    ss = nullptr;

    std::error_code ec;
    if (dumpFailed) {
        stdfs::remove(tmpPath, ec);
        log_error("Config dump failed; removed " << tmpName << ", original config left untouched");
        return Error::InvalidStatement;
    }

    // 保留上一份配置为 .bak（若存在先删除更早的一份），
    // 使后续原子替换失败时仍能恢复旧配置。
    stdfs::remove(bakPath, ec);
    ec.clear();
    const bool hadTarget = stdfs::exists(targetPath, ec);
    ec.clear();
    if (hadTarget) {
        stdfs::rename(targetPath, bakPath, ec);
        if (ec) {
            log_error("Cannot back up " << value << " to " << bakName << ": " << ec.message());
            std::error_code cleanupEc;
            stdfs::remove(tmpPath, cleanupEc);
            return Error::FsFailedCreateFile;
        }
    }

    // 临时文件与目标在同一目录，rename 即原子替换。
    stdfs::rename(tmpPath, targetPath, ec);
    if (ec) {
        log_error("Cannot replace " << value << " with " << tmpName << ": " << ec.message());
        if (hadTarget) {
            std::error_code restoreEc;
            stdfs::rename(bakPath, targetPath, restoreEc);
            if (restoreEc) {
                log_error("Cannot restore " << value << " from " << bakName << ": " << restoreEc.message());
            }
        }
        std::error_code cleanupEc;
        stdfs::remove(tmpPath, cleanupEc);
        return Error::FsFailedCreateFile;
    }

    targetPath.rehash_fs();
    return Error::Ok;
}

static Error fakeMaxSpindleSpeed(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value) {
        log_to(out, "$30=", spindle->maxSpeed())
    }
    return Error::Ok;
}

static Error fakeLaserMode(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value) {
        log_to(out, "$32=", (spindle->isRateAdjusted() ? "1" : "0"));
    }
    return Error::Ok;
}

static Error showChannelInfo(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    allChannels.listChannels(out);
    return Error::Ok;
}

static Error showStartupLog(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    startupLog.dump(out);
    return Error::Ok;
}

static Error showGPIOs(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    gpio_dump(out);
    return Error::Ok;
}

std::map<std::string, Pin*> pins;

static Error setGPIOInput(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
    }

    pins[value]->setAttr(Pin::Attr::Input);
    log_info("Pin " << value << " set to input");

    return Error::Ok;
}

static Error setGPIOOutput(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
    }

    pins[value]->setAttr(Pin::Attr::Output);
    log_info("Pin " << value << " set to output");

    return Error::Ok;
}

static Error readGPIO(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
        thePin->setAttr(Pin::Attr::Input);
    }

    const auto v = pins[value]->read() ? "on" : "off";
    log_info("Pin " << value << " reads " << v);

    return Error::Ok;
}

static Error writeGPIOOn(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
        thePin->setAttr(Pin::Attr::Output);
    }

    pins[value]->synchronousWrite(true);
    log_info("Pin " << value << " is on");

    return Error::Ok;
}

static Error writeGPIOOff(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
        thePin->setAttr(Pin::Attr::Output);
    }

    pins[value]->synchronousWrite(0);
    log_info("Pin " << value << " is off");

    return Error::Ok;
}

static Error setReportInterval(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value) {
        uint32_t actual = out.getReportInterval();
        if (actual) {
            log_info("Channel auto report interval is " << actual << " ms");
        } else {
            log_info("Channel auto reporting is off");
        }
        return Error::Ok;
    }
    char*    endptr;
    uint32_t intValue = strtol(value, &endptr, 10);

    if (endptr == value || *endptr != '\0') {
        return Error::BadNumberFormat;
    }

    uint32_t actual = out.setReportInterval(intValue);
#if 1
    if (actual) {
        log_info("Channel auto report interval set to " << actual << " ms");
    } else {
        log_info("Channel auto reporting turned off");
    }
#endif

    // Send a full status report immediately so the client has all the data
    report_wco_counter = 0;
    report_ovr_counter = 0;

    return Error::Ok;
}

static Error showHeap(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    log_info("Heap free: " << xPortGetFreeHeapSize() << " min: " << heapLowWater);
    return Error::Ok;
}

/*
              //////////  Maslow-specific user cmd functions  //////////////
*/

static Error maslow_retract_ALL(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    log_info("Retracting all belts");
    Maslow.calibration.requestStateChange(RETRACTING);
    return Error::Ok;
}
static Error maslow_extend_ALL(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    log_info("Extending all belts");
    Maslow.calibration.requestStateChange(EXTENDING);
    return Error::Ok;
}
static Error maslow_stop(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    // Reset the update watchdog before each operation that can block on the
    // AllChannels mutex (stopJob, Maslow.stop).  The polling task on Core 0
    // may hold that mutex while flushing the WebSocket TX buffer; without
    // these resets the 100 ms watchdog can fire and set State::Alarm.
    Maslow.resetUpdateWatchdog();
    Maslow.stopMotors();  // Stop XY belt motors immediately
    Maslow.raiseZ();      // Raise Z to Z home + 2mm to prevent workpiece damage
    Maslow.resetUpdateWatchdog();
    sys.set_state(State::Idle);
    // Explicitly save current belt and Z positions to NVS before cleanup.
    // The automatic save in Maslow.update() only fires on Cycle/Jog→Idle
    // transitions that occur inside the update() loop; when raizeZ() returns
    // without calling protocol_buffer_synchronize() (Z already at safe height),
    // update() is not called inside maslow_stop() and the auto-save would only
    // happen on the next protocol_execute_realtime() cycle — after Maslow.stop()
    // has already run. Saving here guarantees positions are always persisted,
    // regardless of whether the Z raise executed or the previous state.
    Maslow.saveZPos();
    Maslow.saveBeltPositions();
    Maslow.stop();  // Complete cleanup (calibration state, arm reset, etc.)
    return Error::Ok;
}
static Error maslow_telemetry_dump(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        value = std::string(MASLOW_TELEM_FILE).c_str();
    }
    // TODO: only call if the file exists
    Maslow.dump_telemetry(value);
    return Error::Ok;
}
static Error maslow_telemetry_set(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        // if no value, then toggle telem
        Maslow.set_telemetry(!Maslow.telemetry_enabled);
    } else {
        Maslow.set_telemetry(*value == '1');
    }
    log_info("M4 telmetry set to " << (Maslow.telemetry_enabled ? "on" : "off"));
    return Error::Ok;
}

//Get the machine's current state
static Error maslow_get_state(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    Maslow.calibration.printCurrentState();
    return Error::Ok;
}

//This is used for release tension
static Error maslow_set_comply(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    if (Maslow.calibration.requestStateChange(RELEASE_TENSION)) {
        sys.set_state(State::Homing);
    }
    return Error::Ok;
}
static Error maslow_start_calibration(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    if (Maslow.error) {
        log_error("Cannot start Find Anchors: resolve motor/encoder initialization errors first");
        return Error::ConfigurationInvalid;
    }
    // requestStateChange(CALIBRATION_IN_PROGRESS) performs significant initialization work
    // (memory allocation, grid generation, position computation). Reset the update watchdog
    // before calling it to prevent a false emergency stop.
    Maslow.resetUpdateWatchdog();
    return Maslow.calibration.requestStateChange(CALIBRATION_IN_PROGRESS) ? Error::Ok : Error::IdleError;
}

static Error overwrite_config(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    // Writing to LittleFS can block the main loop for hundreds of milliseconds.
    // Reset the update watchdog before and after to prevent a false emergency stop.
    Maslow.resetUpdateWatchdog();
    Error result = dump_config(config_filename->get(), auth_level, out);
    Maslow.resetUpdateWatchdog();
    return result;
}

static Error maslow_TLO(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.TLO();
    return Error::Ok;
}
static Error maslow_TRO(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.TRO();
    return Error::Ok;
}
static Error maslow_BLO(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.BLO();
    return Error::Ok;
}
static Error maslow_BRO(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.BRO();
    return Error::Ok;
}
static Error maslow_TLI(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.TLI();
    return Error::Ok;
}
static Error maslow_TRI(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.TRI();
    return Error::Ok;
}
static Error maslow_BLI(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.BLI();
    return Error::Ok;
}
static Error maslow_BRI(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    sys.set_state(State::Homing);
    Maslow.calibration.BRI();
    return Error::Ok;
}

static Error maslow_safety_off(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    Maslow.calibration.setSafety(false);
    return Error::Ok;
}

static Error maslow_safety_on(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    Maslow.calibration.setSafety(true);
    return Error::Ok;
}

static Error maslow_test(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    Maslow.test_();
    return Error::Ok;
}
static Error maslow_takeSlack(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    return Maslow.calibration.requestStateChange(TAKING_SLACK) ? Error::Ok : Error::IdleError;
}

static Error maslow_reset_calibration(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (Maslow.using_default_config) {
        return Error::ConfigurationInvalid;
    }
    Maslow.calibration.resetCalibrationState();
    Maslow.calibration.requestStateChange(EXTENDEDOUT);
    return Error::Ok;
}

static Error maslow_estop(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    // eStop must see Cycle/Jog/Homing before it latches Alarm and aborts motion.
    Maslow.eStop();
    return Error::Ok;
}

/** Sets the 'bottom' Z position, this is a 'stop' beyond which travel cannot continue */
static Error maslow_set_zStop(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    sys.set_state(State::Homing);
    Maslow.setZStop();
    sys.set_state(State::Idle);
    return Error::Ok;
}

static Error maslow_get_info(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    Maslow.getInfo();
    Maslow.logLoadZPosDebug();
    return Error::Ok;
}

/*
  2026-11-17 13:35 field report: whole-machine vibration, X drift during a
  Y-only 100 mm jog, worse on diagonals.  These three commands exist so the
  mechanism can be identified on the machine instead of guessed from source:
  $MTRACE shows the waveform, $MTUNE changes one loop quantity at a time, and
  $MJOG changes the jog feed.  None of them is persisted - a reboot returns to
  the compiled defaults, so an experiment cannot leak into a later job.
*/

// Both tuning commands change the loop while it is running, which would be a
// step change in output.  Refuse unless the machine is idle.
static bool motionCommandNeedsIdle(const char* name) {
    if (sys.state() == State::Idle) {
        return true;
    }
    log_error("$" << name << " 只能在 Idle 状态修改（运动中改变环参数会产生输出阶跃）| 当前状态 "
                   << static_cast<int>(sys.state()));
    return false;
}

static void reportMotionTune() {
    log_info("MTUNE kp=" << motionTune.kp << " kd=" << motionTune.kd << " deadband=" << motionTune.deadbandMm
                         << " slew=" << motionTune.slewPwmPerSecond << " kff=" << motionTune.kff
                         << " boost=" << (motionTune.boost ? 1 : 0)
                         << (motionTune.isDefault() ? " (defaults, behaviour identical to the previous build)"
                                                    : " (tuned, not persisted)"));
}

static bool parseDouble(const char* text, double& out) {
    if (!text || !*text) {
        return false;
    }
    char*       endptr = nullptr;
    const double parsed = strtod(text, &endptr);
    if (endptr == text || !endptr || *endptr != '\0' || !std::isfinite(parsed)) {
        return false;
    }
    out = parsed;
    return true;
}

static Error maslow_mtune(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        reportMotionTune();
        Maslow.logMotionStats("mtune");
        return Error::Ok;
    }
    if (!motionCommandNeedsIdle("MTUNE")) {
        return Error::IdleError;
    }

    // Parsing lives in MotorUnit.h so it can be tested on the host; nothing is
    // applied unless every field parsed and passed its range check.
    MotionTune candidate = motionTune;
    switch (parseMotionTune(value, candidate)) {
        case MotionTuneParse::Ok:
            motionTune = candidate;
            reportMotionTune();
            log_info("提示：$MTRACE=1 后点动一次，对比改动前后的 err/pwm 波形");
            return Error::Ok;
        case MotionTuneParse::KpRange:
            // kp=0 would keep the axis silent: error present, zero force, no
            // message - exactly the failure mode the 2026-11-17 session wasted an
            // hour on.  Refuse it and name the right command for "stop driving".
            log_error("$MTUNE kp 范围 20~1000（默认 300）；kp<20 会完全不出力，如需停用请用 $ESTOP/$MDI");
            break;
        case MotionTuneParse::KdRange:
            log_error("$MTUNE kd 范围 0~200 PWM/(mm/s)（默认 0）");
            break;
        case MotionTuneParse::DeadbandRange:
            log_error("$MTUNE deadband 范围 0~2 mm（默认 0）");
            break;
        case MotionTuneParse::SlewRange:
            log_error("$MTUNE slew 范围 0~20000 PWM/s，0=不限（默认 0）");
            break;
        case MotionTuneParse::KffRange:
            log_error("$MTUNE kff 范围 0~2000 PWM/(mm/s)（默认 0=关闭）");
            break;
        default:
            log_error("用法 $MTUNE=<kp>,<kd>,<deadband>,<slew>[,<kff>] | $MTUNE=boost,0|1 | $MTUNE=default | $MTUNE");
            break;
    }
    return Error::BadNumberFormat;
}

static Error maslow_mjog(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        log_info("MJOG mm_min=" << Maslow.jogMaxFeed);
        return Error::Ok;
    }
    if (!motionCommandNeedsIdle("MJOG")) {
        return Error::IdleError;
    }
    double requested = 0.0;
    if (!parseDouble(value, requested)) {
        log_error("用法 $MJOG=<mm_min>，无参数回显当前值");
        return Error::BadNumberFormat;
    }
    // The config item allows 1..10000; the field sweep stays well inside it so a
    // typo cannot command a 10 m/min jog into a frame that is not ready for it.
    if (requested < 100.0 || requested > 4000.0) {
        log_error("$MJOG 范围 100~4000 mm/min（当前 " << Maslow.jogMaxFeed << "，配置项上限 10000）");
        return Error::BadNumberFormat;
    }
    Maslow.jogMaxFeed = static_cast<float>(requested);
    log_info("MJOG mm_min=" << Maslow.jogMaxFeed << " (不持久化，重启回配置值 Maslow_Jog_Max_Feed)");
    return Error::Ok;
}

/*
  $MTRACE=<hz> exists because the 10 Hz frame rate aliases the 250 Hz control loop:
  a 250 Hz dither sampled at 10 Hz looks like a slow 0.1-1 Hz wave, so the operator
  cannot tell a real slow oscillation from a sampling artefact.  Raising the frame
  rate (and reading the per-frame rev= counter at any rate) removes that ambiguity.
  Limits: 5..250 Hz, because the encoder-paced loop itself runs at 250 Hz.
*/
static Error maslow_mtrace(const char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    if (!value || !*value) {
        log_info("MTRACE=" << (Maslow.motionTraceEnabled() ? 1 : 0) << " rate=" << Maslow.motionTraceRateHz()
                           << "Hz frames=" << Maslow.motionTraceFrameCap() << " | 用法 $MTRACE=1|0|<5~250>|max");
        return Error::Ok;
    }
    // Logging only, so this is allowed in any state.
    if (strcmp(value, "0") == 0) {
        Maslow.setMotionTrace(false);
        return Error::Ok;
    }
    if (strcmp(value, "1") == 0) {
        // Historical behaviour, byte-identical to ce082d5: 10 Hz, 200 frames.
        Maslow.setMotionTrace(true, Maslow_::TRACE_RATE_LEGACY_HZ, Maslow_::TRACE_FRAMES_LEGACY);
        return Error::Ok;
    }
    double requested = 0.0;
    if (strcmp(value, "max") == 0) {
        requested = static_cast<double>(Maslow_::TRACE_MAX_RATE_HZ);
    } else if (!parseDouble(value, requested)) {
        log_error("用法 $MTRACE=1 开启(10Hz,200帧) / $MTRACE=<5~250> 指定采样率(400帧) / $MTRACE=max / $MTRACE=0 关闭");
        return Error::BadNumberFormat;
    }
    if (requested < static_cast<double>(Maslow_::TRACE_MIN_RATE_HZ)
        || requested > static_cast<double>(Maslow_::TRACE_MAX_RATE_HZ)) {
        // Rejected without touching the current setting: a typo must not silently
        // stop an experiment that is already running.
        log_error("$MTRACE 采样率范围 5~250 Hz（当前 " << Maslow.motionTraceRateHz() << "Hz，环频上限 250Hz）");
        return Error::BadNumberFormat;
    }
    Maslow.setMotionTrace(true, static_cast<uint16_t>(requested + 0.5), Maslow_::TRACE_FRAMES_DENSE);
    return Error::Ok;
}

// Commands use the same syntax as Settings, but instead of setting or
// displaying a persistent value, a command causes some action to occur.
// That action could be anything, from displaying a run-time parameter
// to performing some system state change.  Each command is responsible
// for decoding its own value string, if it needs one.
void make_user_commands() {
    new UserCommand("GD", "GPIO/Dump", showGPIOs, anyState);
    new UserCommand("GI", "GPIO/Input", setGPIOInput, anyState);
    new UserCommand("GO", "GPIO/Output", setGPIOOutput, anyState);
    new UserCommand("G+", "GPIO/On", writeGPIOOn, anyState);
    new UserCommand("G-", "GPIO/Off", writeGPIOOff, anyState);
    new UserCommand("GR", "GPIO/Read", readGPIO, anyState);

    new UserCommand("CI", "Channel/Info", showChannelInfo, anyState);
    new UserCommand("XR", "Xmodem/Receive", xmodem_receive, notIdleOrAlarm);
    new UserCommand("XS", "Xmodem/Send", xmodem_send, notIdleOrJog);
    new UserCommand("CD", "Config/Dump", dump_config, anyState);
    new UserCommand("", "Help", show_help, anyState);
    new UserCommand("T", "State", showState, anyState);
    new UserCommand("J", "Jog", doJog, notIdleOrJog);

    new UserCommand("$", "GrblSettings/List", report_normal_settings, cycleOrHold);
    new UserCommand("L", "GrblNames/List", list_grbl_names, cycleOrHold);
    new UserCommand("Limits", "Limits/Show", show_limits, cycleOrHold);
    new UserCommand("S", "Settings/List", list_settings, cycleOrHold);
    new UserCommand("SC", "Settings/ListChanged", list_changed_settings, cycleOrHold);
    new UserCommand("CMD", "Commands/List", list_commands, cycleOrHold);
    new UserCommand("A", "Alarms/List", listAlarms, anyState);
    new UserCommand("E", "Errors/List", listErrors, anyState);
    new UserCommand("G", "GCode/Modes", report_gcode, anyState);
    new UserCommand("C", "GCode/Check", toggle_check_mode, anyState);
    new UserCommand("X", "Alarm/Disable", disable_alarm_lock, anyState);
    new UserCommand("NVX", "Settings/Erase", Setting::eraseNVS, notIdleOrAlarm, WA);
    new UserCommand("V", "Settings/Stats", Setting::report_nvs_stats, notIdleOrAlarm);
    new UserCommand("#", "GCode/Offsets", report_ngc, notIdleOrAlarm);
    new UserCommand("H", "Home", home_all, notIdleOrAlarm);
    new UserCommand("MD", "Motor/Disable", motor_disable, notIdleOrAlarm);
    new UserCommand("ME", "Motor/Enable", motor_enable, notIdleOrAlarm);
    new UserCommand("MI", "Motors/Init", motors_init, notIdleOrAlarm);

    new UserCommand("RM", "Macros/Run", macros_run, notIdleOrAlarm);

    new UserCommand("HX", "Home/X", home_x, notIdleOrAlarm);
    new UserCommand("HY", "Home/Y", home_y, notIdleOrAlarm);
    new UserCommand("HZ", "Home/Z", home_z, notIdleOrAlarm);
    new UserCommand("HA", "Home/A", home_a, notIdleOrAlarm);
    new UserCommand("HB", "Home/B", home_b, notIdleOrAlarm);
    new UserCommand("HC", "Home/C", home_c, notIdleOrAlarm);

    new UserCommand("SLP", "System/Sleep", go_to_sleep, notIdleOrAlarm);
    new UserCommand("I", "Build/Info", get_report_build_info, notIdleOrAlarm);
    new UserCommand("N", "GCode/StartupLines", report_startup_lines, notIdleOrAlarm);
    new UserCommand("RST", "Settings/Restore", restore_settings, notIdleOrAlarm, WA);

    new UserCommand("Heap", "Heap/Show", showHeap, anyState);
    new UserCommand("SS", "Startup/Show", showStartupLog, anyState);

    new UserCommand("RI", "Report/Interval", setReportInterval, anyState);

    new UserCommand("30", "FakeMaxSpindleSpeed", fakeMaxSpindleSpeed, notIdleOrAlarm);
    new UserCommand("32", "FakeLaserMode", fakeLaserMode, notIdleOrAlarm);
    //Maslow-specific commands
    new UserCommand("ALL", M + "/retract", maslow_retract_ALL, anyState);
    new UserCommand("EXT", M + "/extend", maslow_extend_ALL, anyState);
    new UserCommand("TELEMDUMP", M + "/telemetryDump", maslow_telemetry_dump, anyState);
    new UserCommand("TELEM", M + "/setTelemetry", maslow_telemetry_set, anyState);
    new UserCommand("CMP", M + "/comply", maslow_set_comply, anyState);
    new UserCommand("CAL", M + "/calibrate", maslow_start_calibration, anyState);

    new UserCommand("TLI", M + "/calibrateTLI", maslow_TLI, anyState);
    new UserCommand("TRI", M + "/calibrateTRI", maslow_TRI, anyState);
    new UserCommand("BRI", M + "/calibrateBRI", maslow_BRI, anyState);
    new UserCommand("BLI", M + "/calibrateBLI", maslow_BLI, anyState);

    new UserCommand("TLO", M + "/calibrateTLO", maslow_TLO, anyState);
    new UserCommand("TRO", M + "/calibrateTRO", maslow_TRO, anyState);
    new UserCommand("BRO", M + "/calibrateBRO", maslow_BRO, anyState);
    new UserCommand("BLO", M + "/calibrateBLO", maslow_BLO, anyState);

    new UserCommand("CO", "Config/Overwrite", overwrite_config, anyState);

    new UserCommand("STOP", M + "/stop", maslow_stop, anyState);  // experimental
    // new UserCommand("WDT", M+"/width", maslow_set_width, anyState);
    // new UserCommand("HGT", M+"/height", maslow_set_height, anyState);
    new UserCommand("SFON", M + "/safetyON", maslow_safety_on, anyState);
    new UserCommand("SFOFF", M + "/safetyOFF", maslow_safety_off, anyState);
    new UserCommand("TEST", M + "/test", maslow_test, anyState);
    new UserCommand("TKSLK", M + "/takeSlack", maslow_takeSlack, anyState);
    new UserCommand("CALRESET", M + "/resetCalibration", maslow_reset_calibration, anyState);
    new UserCommand("ESTOP", M + "/estop", maslow_estop, anyState);
    new UserCommand("SETZSTOP", M + "/setZStop", maslow_set_zStop, anyState);
    new UserCommand("MINFO", M + "/getInfo", maslow_get_info, anyState);
    new UserCommand("GSTATE", M + "/gstate", maslow_get_state, anyState);
    // Runtime motion diagnostics / tuning (not persisted, Idle-only for the two
    // that change the loop; see the handlers).
    new UserCommand("MTUNE", M + "/motionTune", maslow_mtune, anyState);
    new UserCommand("MJOG", M + "/jogMaxFeed", maslow_mjog, anyState);
    new UserCommand("MTRACE", M + "/motionTrace", maslow_mtrace, anyState);
};

// normalize_key puts a key string into canonical form -
// without whitespace.
// start points to a null-terminated string.
// Returns the first substring that does not contain whitespace.
// Case is unchanged because comparisons are case-insensitive.
char* normalize_key(char* start) {
    char c;

    // In the usual case, this loop will exit on the very first test,
    // because the first character is likely to be non-white.
    // Null ('\0') is not considered to be a space character.
    while (isspace(c = *start) && c != '\0') {
        ++start;
    }

    // start now points to either a printable character or end of string
    if (c == '\0') {
        return start;
    }

    // Having found the beginning of the printable string,
    // we now scan forward until we find a space character.
    char* end;
    for (end = start; (c = *end) != '\0' && !isspace(c); end++) {}

    // end now points to either a whitespace character or end of string
    // In either case it is okay to place a null there
    *end = '\0';

    return start;
}

// This is the handler for all forms of settings commands,
// $..= and [..], with and without a value.
Error do_command_or_setting(const char* key, char* value, WebUI::AuthenticationLevel auth_level, Channel& out) {
    // If value is NULL, it means that there was no value string, i.e.
    // $key without =, or [key] with nothing following.
    // If value is not NULL, but the string is empty, that is the form
    // $key= with nothing following the = .  It is important to distinguish
    // those cases so that you can say "$N0=" to clear a startup line.

    // First search the yaml settings by name. If found, set a new
    // value if one is given, otherwise display the current value
    try {
        Configuration::RuntimeSetting rts(key, value, out);
        config->group(rts);

        if (rts.isHandled_) {
            if (value) {
                // Validate only if something changed, not for display
                // Traversing the full config tree for validation can take significant time.
                // Reset the update watchdog before validation to prevent a false emergency stop.
                Maslow.resetUpdateWatchdog();
                try {
                    Configuration::Validator validator;
                    config->validate();
                    config->group(validator);
                } catch (std::exception& ex) {
                    log_error("Validation error: " << ex.what());
                    return Error::ConfigurationInvalid;
                }

                // Traversing the full config tree for afterParse can take significant time.
                // Reset the update watchdog before and after to prevent a false emergency stop.
                // This also serves as the post-validation watchdog reset.
                Maslow.resetUpdateWatchdog();
                Configuration::AfterParse afterParseHandler;
                config->afterParse();
                config->group(afterParseHandler);
                Maslow.resetUpdateWatchdog();
            }
            return Error::Ok;
        }
    } catch (const Configuration::ParseException& ex) {
        log_error("Configuration parse error at line " << ex.LineNumber() << ": " << ex.What());
        return Error::ConfigurationInvalid;
    } catch (const AssertionFailed& ex) {
        log_error("Configuration change failed: " << ex.what());
        return Error::ConfigurationInvalid;
    }

    // Next search the settings list by text name. If found, set a new
    // value if one is given, otherwise display the current value
    for (Setting* s = Setting::List; s; s = s->next()) {
        if (strcasecmp(s->getName(), key) == 0) {
            if (auth_failed(s, value, auth_level)) {
                return Error::AuthenticationFailed;
            }
            if (value) {
                return s->setStringValue(uriDecode(value));
            } else {
                show_setting(s->getName(), s->getStringValue(), NULL, out);
                return Error::Ok;
            }
        }
    }

    // Then search the setting list by compatible name.  If found, set a new
    // value if one is given, otherwise display the current value in compatible mode
    for (Setting* s = Setting::List; s; s = s->next()) {
        if (s->getGrblName() && strcasecmp(s->getGrblName(), key) == 0) {
            if (auth_failed(s, value, auth_level)) {
                return Error::AuthenticationFailed;
            }
            if (value) {
                return s->setStringValue(uriDecode(value));
            } else {
                show_setting(s->getGrblName(), s->getCompatibleValue(), NULL, out);
                return Error::Ok;
            }
        }
    }
    // If we did not find a setting, look for a command.  Commands
    // handle values internally; you cannot determine whether to set
    // or display solely based on the presence of a value.
    for (Command* cp = Command::List; cp; cp = cp->next()) {
        if ((strcasecmp(cp->getName(), key) == 0) || (cp->getGrblName() && strcasecmp(cp->getGrblName(), key) == 0)) {
            if (auth_failed(cp, value, auth_level)) {
                return Error::AuthenticationFailed;
            }
            return cp->action(value, auth_level, out);
        }
    }

    // If we did not find an exact match and there is no value,
    // indicating a display operation, we allow partial matches
    // and display every possibility.  This only applies to the
    // text form of the name, not to the nnn and ESPnnn forms.
    Error retval = Error::InvalidStatement;
    if (!value) {
        bool found = false;
        for (Setting* s = Setting::List; s; s = s->next()) {
            auto test = s->getName();
            // The C++ standard regular expression library supports many more
            // regular expression forms than the simple one in Regex.cpp, but
            // consumes a lot of FLASH.  The extra capability is rarely useful
            // especially now that there are only a few NVS settings.
            if (regexMatch(key, test, false)) {
                const char* displayValue = auth_failed(s, value, auth_level) ? "<Authentication required>" : s->getStringValue();
                show_setting(test, displayValue, NULL, out);
                found = true;
            }
        }
        if (found) {
            return Error::Ok;
        }
    }
    log_error("Invalid setting or command: " << key << (value ? " with value: " : "") << (value ? value : ""));
    return Error::InvalidStatement;
}

Error settings_execute_line(char* line, Channel& out, WebUI::AuthenticationLevel auth_level) {
    remove_password(line, auth_level);

    char* value;
    if (*line++ == '[') {  // [ESPxxx] form
        value = strchr(line, ']');
        if (!value) {
            // Missing ] is an error in this form
            log_error("Missing ']' in command: [" << line);
            return Error::InvalidStatement;
        }
        // ']' was found; replace it with null and set value to the rest of the line.
        *value++ = '\0';
        // If the rest of the line is empty, replace value with NULL.
        if (*value == '\0') {
            value = NULL;
        }
    } else {
        // $xxx form
        value = strchr(line, '=');
        if (value) {
            // $xxx=yyy form.
            *value++ = '\0';
        }
    }

    char* key = normalize_key(line);

    // At this point there are three possibilities for value
    // NULL - $xxx without =
    // NULL - [ESPxxx] with nothing after ]
    // empty string - $xxx= with nothing after
    // non-empty string - [ESPxxx]yyy or $xxx=yyy
    return do_command_or_setting(key, value, auth_level, out);
}

void settings_execute_startup() {
    Error status_code;
    for (int i = 0; i < config->_macros->n_startup_lines; i++) {
        auto str = config->_macros->startup_line(i);
        if (str.length()) {
            // We have to copy this to a mutable array because
            // gc_execute_line modifies the line while parsing.
            char gcline[256];
            strncpy(gcline, str.c_str(), 255);
            status_code = gc_execute_line(gcline);
            // Uart0 << ">" << gcline << ":";
            if (status_code != Error::Ok) {
                log_error("Startup line: " << errorString(status_code));
            }
        }
    }
}

Error execute_line(char* line, Channel& channel, WebUI::AuthenticationLevel auth_level) {
    // Empty or comment line. For syncing purposes.
    if (line[0] == 0) {
        return Error::Ok;
    }
    // User '$' or WebUI '[ESPxxx]' command
    if (line[0] == '$' || line[0] == '[') {
        return settings_execute_line(line, channel, auth_level);
    }
    // Everything else is gcode. Block if in alarm or jog mode.
    if (sys.state() == State::Alarm || sys.state() == State::ConfigAlarm || sys.state() == State::Jog) {
        return Error::SystemGcLock;
    }
    Error result = gc_execute_line(line);
    if (result != Error::Ok) {
        log_debug_to(channel, "Bad GCode: " << line);
    }
    return result;
}
