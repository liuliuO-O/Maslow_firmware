"""Regression tests for the v2 encoder reference and driver commands."""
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
};
class Maslow_ { public: bool driverFaultActive() const; };
METHODS
int main(){
    DCMotor motor;
    motor.runAtPWM(500); assert(levels[1]==1023 && levels[0]<1023);
    motor.runAtPWM(0); assert(levels[0]==0 && levels[1]==0);
    motor.runAtPWM(-500); assert(levels[0]==1023 && levels[1]<1023);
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
    uint32_t encoderReadFailures=0, encoderDiagnosticLastTime=0;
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


if __name__ == '__main__':
    unittest.main()
