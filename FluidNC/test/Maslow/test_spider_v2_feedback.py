"""测试 v2 编码器基准及电机驱动指令。"""
from pathlib import Path
import subprocess
import tempfile
import unittest

from host_compiler import compiler_command, executable


FIRMWARE = Path(__file__).resolve().parents[2] / 'src/Maslow'


def extract(source, signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    for index in range(opening + 1, len(source)):
        if source[index] == '{':
            depth += 1
        elif source[index] == '}':
            depth -= 1
            if depth == 0:
                return source[start:index + 1]
    raise ValueError(signature)


def production_methods(file, signatures):
    source = (FIRMWARE / file).read_text(encoding='utf-8-sig')
    return '\n'.join(extract(source, signature) for signature in signatures)


class SpiderV2FeedbackTest(unittest.TestCase):
    def compile_and_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(source, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(FIRMWARE), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_encoder_jump_and_failed_reset_preserve_reference(self):
        methods = production_methods('AS5600.cpp', (
            'int32_t AS5600::getCumulativePosition(',
            'int32_t AS5600::resetCumulativePosition(',
            'int AS5600::lastError(',
        ))
        self.compile_and_run(r'''
#include <cassert>
#include <cstdint>
#include "EncoderPosition.h"
constexpr int AS5600_OK=0, AS5600_ERROR_POSITION_JUMP=-104, AS5600_ERROR_I2C_READ_3=-103;
class AS5600 {
public:
    int angle=0;
    int32_t getCumulativePosition(bool update=true);
    int32_t resetCumulativePosition(int32_t position=0);
    int lastError();
    int readAngle() {
        _error = angle < 0 ? AS5600_ERROR_I2C_READ_3 : AS5600_OK;
        return angle < 0 ? 0 : angle;
    }
private:
    int _error=0;
    uint16_t _lastReadAngle=0, _lastPosition=0;
    int32_t _position=0, _lastPositionDelta=0;
};
METHODS
int main() {
    AS5600 sensor;
    sensor.angle=4090; sensor.resetCumulativePosition(100);
    assert(sensor.lastError()==AS5600_OK);
    sensor.angle=10; assert(sensor.getCumulativePosition()==116);
    sensor.angle=4090; assert(sensor.getCumulativePosition()==100);
    sensor.angle=1773; assert(sensor.getCumulativePosition()==100);
    assert(sensor.lastError()==AS5600_ERROR_POSITION_JUMP);
    sensor.angle=4080; assert(sensor.getCumulativePosition()==90);
    assert(sensor.lastError()==AS5600_OK);
    sensor.angle=-1; assert(sensor.getCumulativePosition()==90);
    assert(sensor.lastError()==AS5600_ERROR_I2C_READ_3);
    sensor.resetCumulativePosition(999);
    assert(sensor.lastError()==AS5600_ERROR_I2C_READ_3);
    sensor.angle=4070; assert(sensor.getCumulativePosition()==80);
    sensor.resetCumulativePosition(0);
    assert(sensor.lastError()==AS5600_OK);
    sensor.angle=4075; assert(sensor.getCumulativePosition()==5);
}
'''.replace('METHODS', methods))

    def test_zero_pwm_and_active_low_fault_input(self):
        methods = production_methods('DCMotor.cpp', (
            'void DCMotor::runAtPWM(', 'void DCMotor::runAtSpeed(', 'void DCMotor::stop(',
        )) + '\n' + production_methods('Maslow.cpp', ('bool Maslow_::driverFaultActive(',))
        self.compile_and_run(r'''
#include <cassert>
#include <cstdint>
#include <cstdlib>
constexpr int LOW=0, SERVOFAULT=40, FORWARD=1, BACKWARD=0;
int levels[2]={0,0}; int faultLevel=1;
long map(long x,long a,long b,long c,long d){return c+(x-a)*(d-c)/(b-a);}
void ledcWrite(int channel,int value){ levels[channel]=value; }
int digitalRead(int pin){assert(pin==SERVOFAULT);return faultLevel;}
class DCMotor {
public:
    void runAtPWM(long);
    void runAtSpeed(uint8_t,uint16_t);
    void stop();
private:
    int _channel1=0, _channel2=1, _maxSpeed=1023;
public:
    int16_t lastDrivePWM=0;
};
class Maslow_ { public: bool driverFaultActive() const; };
METHODS
int main(){
    DCMotor motor;
    motor.runAtPWM(500); assert(levels[1]==1023 && levels[0]<1023);
    assert(motor.lastDrivePWM == 1023-levels[0]);
    motor.runAtPWM(0); assert(levels[0]==0 && levels[1]==0);
    assert(motor.lastDrivePWM == 0);
    motor.runAtPWM(-500); assert(levels[0]==1023 && levels[1]<1023);
    assert(motor.lastDrivePWM == levels[1]-1023);
    motor.runAtPWM(0); assert(levels[0]==0 && levels[1]==0);
    Maslow_ machine;
    assert(!machine.driverFaultActive());
    faultLevel=0; assert(machine.driverFaultActive());
    faultLevel=1; assert(!machine.driverFaultActive());
}
'''.replace('METHODS', methods))

    def test_motor_reference_requires_successful_mux_and_encoder_read(self):
        methods = production_methods('MotorUnit.cpp', (
            'bool MotorUnit::zero(', 'bool MotorUnit::setPosition(',
            'bool MotorUnit::getRawEncoderAngle(', 'bool MotorUnit::encoderFeedbackFresh(',
            'double MotorUnit::getPosition(',
        ))
        self.compile_and_run(r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
constexpr int AS5600_OK=0;
uint32_t now=100;
uint32_t millis(){return now;}
struct Mux {bool valid=true; bool setPort(int){return valid;}};
struct {Mux I2CMux;} Maslow;
struct Encoder {
    bool valid=true;
    int32_t position=0;
    int lastError(){return valid?0:-103;}
    void resetCumulativePosition(int32_t value){if(valid) position=value;}
    uint16_t readAngle(){return valid?123:0;}
};
class MotorUnit {
public:
    bool zero();
    bool setPosition(double);
    bool getRawEncoderAngle(uint16_t&);
    bool encoderFeedbackFresh(uint32_t) const;
    double getPosition();
    bool encoderReferenceValid=false;
    uint32_t encoderReadAttempts=0, encoderReadFailures=0, encoderDiagnosticLastTime=0;
    uint32_t encoderUnrecoveredFailures=0;
    uint8_t consecutiveI2CFailures=0;
    double mostRecentCumulativeEncoderReading=0, _mmPerRevolution=43.9736;
    int _encoderAddress=0;
    Encoder encoder;
};
METHODS
int main(){
    MotorUnit axis;
    assert(!axis.encoderFeedbackFresh(now));
    assert(axis.setPosition(100));
    const double before=axis.getPosition();
    assert(before>99.98 && before<=100);
    assert(axis.encoderFeedbackFresh(200));
    assert(!axis.encoderFeedbackFresh(201));
    uint16_t angle=999;
    Maslow.I2CMux.valid=false;
    assert(!axis.getRawEncoderAngle(angle) && angle==999);
    assert(!axis.zero() && axis.getPosition()==before);
    assert(!axis.encoderFeedbackFresh(now));
    Maslow.I2CMux.valid=true;
    axis.encoder.valid=false;
    assert(!axis.setPosition(20) && axis.getPosition()==before);
    assert(!axis.getRawEncoderAngle(angle) && angle==999);
    axis.encoder.valid=true;
    assert(axis.zero() && axis.getPosition()==0);
    assert(axis.getRawEncoderAngle(angle) && angle==123);
    now=UINT32_MAX-20;
    assert(axis.setPosition(20));
    assert(axis.encoderFeedbackFresh(50));
    assert(!axis.encoderFeedbackFresh(80));
}
'''.replace('METHODS', methods))

    def test_startup_self_test_requires_valid_feedback_and_no_fault(self):
        method = production_methods('MotorUnit.cpp', ('void MotorUnit::startupSelfTest(',))
        self.compile_and_run(r'''
#include <cassert>
#include <string>
using String = std::string;
#define log_warn(...) ((void)0)
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
struct Machine {
    bool error=false;
    String errorMessage;
    String axis_id_to_label(int){return "axis";}
} Maslow;
class MotorUnit {
public:
    bool encoderReferenceValid=true, feedback=true, motorResult=true;
    int _encoderAddress=0, reads=0, motorCalls=0;
    bool updateEncoderPosition(){++reads; return feedback;}
    bool motor_test(){++motorCalls; return motorResult;}
    void startupSelfTest();
};
METHOD
int main(){
    MotorUnit axis;
    Maslow.error=true;
    axis.startupSelfTest(); assert(axis.motorCalls==0);
    Maslow.error=false; axis.encoderReferenceValid=false;
    axis.startupSelfTest(); assert(axis.motorCalls==0 && Maslow.error);
    Maslow.error=false; axis.encoderReferenceValid=true; axis.feedback=false;
    axis.startupSelfTest(); assert(axis.motorCalls==0 && Maslow.error);
    Maslow.error=false; axis.feedback=true;
    axis.startupSelfTest(); assert(axis.motorCalls==1 && !Maslow.error);
    axis.motorResult=false;
    axis.startupSelfTest(); assert(axis.motorCalls==2 && Maslow.error);
}
'''.replace('METHOD', method))

    def test_startup_self_test_failure_keeps_alarm_and_rejects_motion(self):
        methods = production_methods('Maslow.cpp', ('bool Maslow_::motionFaultActive(',))
        handlers = production_methods('../ProcessSettings.cpp', (
            'static Error checkMaslowMotion(', 'static Error disable_alarm_lock(',
        ))
        self.compile_and_run(r'''
#include <cassert>
#define log_error(...) ((void)0)
enum class Error {Ok, ConfigurationInvalid, SystemGcLock};
enum class State {Idle, Alarm, ConfigAlarm};
enum class Message {AlarmUnlock};
namespace WebUI {enum class AuthenticationLevel {Guest};}
struct Channel {};
struct {State current=State::Alarm; State state(){return current;} void set_state(State s){current=s;}} sys;
void report_feedback_message(Message){}
Error isStuck(){return Error::Ok;}
class Maslow_ {
public:
    bool startupSelfTestsPassed=false, error=true, watchdogFired=false, fault=true, using_default_config=false;
    bool driverFaultActive() const{return fault;}
    bool motionFaultActive() const;
    bool clearError(){if(!startupSelfTestsPassed)return false; error=false; watchdogFired=false;return true;}
} Maslow;
METHODS
HANDLERS
int main(){
    Channel out;
    auto auth=WebUI::AuthenticationLevel::Guest;
    assert(checkMaslowMotion()==Error::SystemGcLock);
    assert(disable_alarm_lock(nullptr, auth, out)==Error::SystemGcLock);
    assert(sys.state()==State::Alarm);
    Maslow.fault=false; // 故障线恢复后仍须完成启动自检。
    assert(disable_alarm_lock(nullptr, auth, out)==Error::SystemGcLock);
    assert(sys.state()==State::Alarm);
    Maslow.startupSelfTestsPassed=true;
    assert(disable_alarm_lock(nullptr, auth, out)==Error::Ok);
    assert(sys.state()==State::Idle && checkMaslowMotion()==Error::Ok);
    Maslow.fault=true;
    assert(checkMaslowMotion()==Error::Ok); // GPIO40 只报告告警。
    Maslow.error=true;
    assert(checkMaslowMotion()==Error::SystemGcLock);
}
'''.replace('METHODS', methods).replace('HANDLERS', handlers))

    def test_driver_fault_signal_reports_transitions_without_changing_motion_state(self):
        method = production_methods('Maslow.cpp', ('void Maslow_::reportDriverFault(',))
        self.compile_and_run(r'''
#include <cassert>
#include <cstdint>
uint32_t now=100;
int warnings=0, clears=0;
uint32_t millis(){return now;}
#define log_warn(...) (++warnings)
#define log_info(...) (++clears)
class Maslow_ {
public:
    bool fault=false, servoFaultReported=false, error=false;
    uint32_t servoFaultStartMs=0;
    bool driverFaultActive() const{return fault;}
    void reportDriverFault();
};
METHOD
int main(){
    Maslow_ machine;
    machine.reportDriverFault(); assert(warnings==0 && clears==0);
    machine.fault=true; machine.reportDriverFault();
    assert(warnings==1 && machine.servoFaultStartMs==100 && !machine.error);
    now+=300; machine.reportDriverFault(); assert(warnings==1);
    machine.fault=false; machine.reportDriverFault();
    assert(clears==1 && !machine.error);
    machine.reportDriverFault(); assert(clears==1);
}
'''.replace('METHOD', method))

    def test_retract_trace_preserves_original_tightening_criteria(self):
        method = production_methods('MotorUnit.cpp', ('bool MotorUnit::pull_tight(', 'void MotorUnit::stop('))
        self.compile_and_run(r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <string>
using std::min;
uint32_t now=1000;
uint32_t millis(){return now;}
int randomValue=0;
int random(int,int){return randomValue;}
int messages=0;
#define log_info(...) (++messages)
enum { RETRACTING, EXTENDING };
struct Machine {
    bool error=false;
    struct {int currentState=RETRACTING;} calibration;
    std::string axis_id_to_label(int){return "TR";}
} Maslow;
struct Motor {
    int speed=0, adc=600, reads=0;
    void backward(int pwm){speed=pwm;}
    void stop(){speed=0;}
    int readCurrent(){++reads;return adc;}
};
class MotorUnit {
public:
    bool pull_tight(int, bool retainLoad=false);
    Motor motor;
    uint32_t lastCallToRetract=0, lastRetractTraceMs=0;
    uint16_t retract_speed=20;
    bool calibrationRampActive=false;
    uint16_t calibrationRampRemainderTicks=0;
    float retract_baseline=700, alpha=.2f;
    int incrementalThresholdHits=0, incrementalThreshold=125, _encoderAddress=1;
    double _commandPWM=0;
    double getPosition(){return 50;}
    void resetIdleHold() {}
    void stop();
};
METHOD
int main(){
    MotorUnit axis;
    assert(!axis.pull_tight(900));
    assert(messages==1 && axis.motor.reads==1 && axis.motor.speed==20);
    now+=500; assert(!axis.pull_tight(900));
    assert(messages==1 && axis.motor.reads==2);
    now+=500; assert(!axis.pull_tight(900));
    assert(messages==2 && axis.motor.reads==3);
    now+=4; axis.motor.adc=901;
    assert(axis.pull_tight(900));
    assert(messages==3 && axis.motor.reads==4 && axis.motor.speed==0);

    MotorUnit held;
    held.retract_speed=900;
    held.motor.adc=1000;
    assert(held.pull_tight(900,true));
    assert(held.motor.speed==700 && held._commandPWM==-700 && held.retract_speed==0);
    held.stop();
    assert(held.motor.speed==0);
    held.retract_speed=250;
    now+=4;
    assert(held.pull_tight(900,true));
    assert(held.motor.speed==250 && held._commandPWM==-250 && held.retract_speed==0);
    held.stop();
    assert(held.motor.speed==0);

    // The original ordinary-retract ramp still increases by one per successful random step.
    MotorUnit ordinary;
    ordinary.retract_speed=0;
    randomValue=1;
    now+=1000;
    assert(!ordinary.pull_tight(900));
    assert(ordinary.retract_speed==1);
    randomValue=0;

    // Find Anchors carries elapsed time through both slope changes with irregular updates.
    Maslow.calibration.currentState=EXTENDING;
    MotorUnit ramp;
    ramp.retract_speed=0;
    now+=5000;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.retract_speed==0);
    const auto advance = [&](int batches) {
        for (int i=0; i<batches; ++i) {
            for (unsigned dt : {4U, 7U, 13U, 16U}) {
                now+=dt;
                assert(!ramp.pull_tight(1000,true));
            }
        }
    };
    advance(16);  // 640 ms at 300 PWM/s
    assert(ramp.retract_speed==192);
    advance(9);   // 1000 ms, past PWM 200
    assert(ramp.retract_speed==273 && ramp.motor.speed==273);
    advance(10);  // 1400 ms, past PWM 350
    assert(ramp.retract_speed==359);
    now+=3;
    int reads=ramp.motor.reads;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.motor.reads==reads);
    now+=7;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.retract_speed==361);
    advance(100);
    assert(ramp.retract_speed==1023);

    // Successful tension resets the ramp and retains the previous hold limit.
    ramp.motor.adc=1100;
    now+=4;
    assert(ramp.pull_tight(1000,true));
    assert(ramp.motor.speed==700 && ramp.retract_speed==0 && !ramp.calibrationRampActive);
    ramp.stop();
    ramp.motor.adc=600;
    now+=10000;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.retract_speed==0);
    now+=100;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.retract_speed==18);
    // Long gaps cap one update, and stopping invalidates the ramp clock.
    now+=5000;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.retract_speed==36);
    now+=10;
    assert(!ramp.pull_tight(1000,true));
    assert(ramp.retract_speed==39);
    ramp.stop();
    assert(!ramp.calibrationRampActive && ramp.motor.speed==0);
}
'''.replace('METHOD', method))


if __name__ == '__main__':
    unittest.main()
