"""验证 v1.28 编码器失败统计和收带归零复核。"""
from test_spider_v2_feedback import production_methods
from pathlib import Path
from host_compiler import compiler_command, executable
import subprocess
import tempfile
import unittest


STRING = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <string>
struct String {
    std::string s;
    String() = default;
    String(const char* p):s(p) {}
    String(unsigned v):s(std::to_string(v)) {}
    String(int v):s(std::to_string(v)) {}
    size_t length() const {return s.size();}
    friend String operator+(const String& a,const String& b) {
        String r; r.s=a.s+b.s; return r;
    }
};
#define log_warn(...) ((void)0)
#define log_info(...) ((void)0)
'''


class EncoderHealthTest(unittest.TestCase):
    def compile_and_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(source, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++11', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_retract_requires_five_valid_zero_reads(self):
        method = production_methods('MotorUnit.cpp', ('bool MotorUnit::retract(',))
        self.compile_and_run(STRING + r'''
struct { struct {int retractCurrentThreshold=900;} calibration; } Maslow;
class MotorUnit {
public:
    bool retract();
    bool pullReady=false, feedback=true, zeroOK=true;
    uint32_t encoderReadAttempts=0, encoderReadFailures=0;
    bool retractCounting=false, retractPendingZero=false, zeroSet=false;
    uint32_t retractStartFailures=0, retractStartReads=0;
    int zeroAttempts=0, zeroCheckReads=0, zeroGoodReads=0, zeroCalls=0;
    String _retractRefusal;
    double pos=24;
    bool pull_tight(int) {return pullReady;}
    void stop(){}
    bool updateEncoderPosition(){++encoderReadAttempts;return feedback;}
    double getPosition(){return pos;}
    bool zero(){++zeroCalls;if(zeroOK)pos=0;return zeroOK;}
};
METHOD
int main(){
    MotorUnit healthy;
    healthy.pullReady=true;
    assert(!healthy.retract());
    assert(healthy.zeroCalls==1);
    for(int i=0;i<4;++i)assert(!healthy.retract());
    assert(healthy.retract());
    MotorUnit lost;
    lost.retract();
    lost.encoderReadFailures=3;
    lost.encoderReadAttempts=40;
    lost.pullReady=true;
    assert(!lost.retract() && lost._retractRefusal.length() && lost.zeroCalls==0);
    MotorUnit bad;
    bad.pullReady=true;
    assert(!bad.retract());
    bad.pos=22;
    assert(!bad.retract() && !bad.zeroSet);
    assert(!bad.retract() && bad.zeroCalls==2);
    MotorUnit badRead;
    badRead.pullReady=true;
    assert(!badRead.retract());
    badRead.feedback=false;
    for(int i=0;i<20;++i)assert(!badRead.retract());
    assert(!badRead._retractRefusal.length());
    assert(!badRead.retract() && badRead._retractRefusal.length());
}
'''.replace('METHOD', method))

    def test_i2c_retries_do_not_publish_bad_positions(self):
        methods = production_methods('MotorUnit.cpp', ('void MotorUnit::recordEncoderI2CFailure(', 'bool MotorUnit::updateEncoderPosition(', 'bool MotorUnit::encoderFeedbackFresh('))
        self.compile_and_run(STRING + r'''
constexpr int AS5600_OK=0, AS5600_ERROR_I2C_READ_0=-100, AS5600_ERROR_I2C_READ_1=-101,
              AS5600_ERROR_I2C_READ_2=-102, AS5600_ERROR_I2C_READ_3=-103, AS5600_ERROR_POSITION_JUMP=-104;
uint32_t clockMs=100;
uint32_t millis(){return clockMs;}
struct Mux {bool valid=true; bool setPort(int){return valid;}};
struct {Mux I2CMux; String axis_id_to_label(int){return "BL";}} Maslow;
struct Encoder {
    int error=0;
    int32_t counts=500;
    int32_t getCumulativePosition(){return counts;}
    int lastError(){return error;}
    int32_t getLastPositionDelta(){return 1600;}
    uint8_t readStatus(){return 0;}
    uint8_t readAGC(){return 0;}
    uint16_t readMagnitude(){return 0;}
};
class MotorUnit {
public:
    uint32_t encoderReadAttempts=0, encoderReadFailures=0, encoderUnrecoveredFailures=0, encoderRetryRecoveries=0;
    uint8_t consecutiveI2CFailures=0;
    uint32_t encoderDiagnosticLastTime=100, encoderDiagnosticLastPrintTime=0, encoderReadFailurePrintTime=0,
             encoderDiagnosticSuppressed=0;
    bool encoderReferenceValid=true;
    int _encoderAddress=3;
    int32_t mostRecentCumulativeEncoderReading=400;
    Encoder encoder;
    bool encoderRetryExhausted() const{return consecutiveI2CFailures>=3;}
    void trackVelocity() {}
    void recordEncoderI2CFailure();
    bool updateEncoderPosition();
    bool encoderFeedbackFresh(uint32_t now) const;
};
METHODS
int main(){
    MotorUnit axis;
    axis.encoder.error=AS5600_ERROR_I2C_READ_2;
    clockMs=104;
    assert(!axis.updateEncoderPosition());
    clockMs=108;
    assert(!axis.updateEncoderPosition());
    assert(axis.encoderReadFailures==2 && axis.encoderUnrecoveredFailures==0);
    assert(axis.mostRecentCumulativeEncoderReading==400 && axis.encoderDiagnosticLastTime==100);
    axis.encoder.error=AS5600_OK;
    clockMs=112;
    assert(axis.updateEncoderPosition());
    assert(axis.encoderRetryRecoveries==1 && axis.encoderUnrecoveredFailures==0);
    assert(axis.mostRecentCumulativeEncoderReading==500 && axis.encoderDiagnosticLastTime==112);
    Maslow.I2CMux.valid=false;
    for(int i=0;i<3;++i){clockMs+=4;assert(!axis.updateEncoderPosition());}
    assert(axis.encoderRetryExhausted() && axis.encoderUnrecoveredFailures==1);
    assert(axis.encoderDiagnosticLastTime==112 && axis.mostRecentCumulativeEncoderReading==500);
    assert(!axis.encoderFeedbackFresh(213));
    Maslow.I2CMux.valid=true;
    axis.encoder.error=AS5600_ERROR_POSITION_JUMP;
    assert(!axis.updateEncoderPosition() && axis.encoderRetryExhausted());
    axis.encoder.error=AS5600_OK;
    assert(axis.updateEncoderPosition() && !axis.encoderRetryExhausted());
    axis.encoder.error=AS5600_ERROR_POSITION_JUMP;
    assert(!axis.updateEncoderPosition() && axis.consecutiveI2CFailures==0);
    assert(axis.encoderUnrecoveredFailures==3);
}
'''.replace('METHODS', methods))

    def test_round_robin_and_recent_fault_policy(self):
        methods = production_methods('Maslow.cpp', ('bool Maslow_::updateEncoderPositions(', 'int Maslow_::failingEncoder('))
        self.compile_and_run(STRING + r'''
enum {_TL,_TR,_BL,_BR,ARM_COUNT};
enum {UNKNOWN,RETRACTING,EXTENDING,TAKING_SLACK,CALIBRATION_IN_PROGRESS};
constexpr int TLEncoderLine=2, TREncoderLine=1, BLEncoderLine=3, BREncoderLine=0;
constexpr uint32_t ENCODER_READ_FREQUENCY_HZ=1000, ENCODER_TROUBLE_FAILURES=3,
                   ENCODER_TROUBLE_HOLD_MS=10000, ENCODER_STOP_MIN_FAILURES=10;
uint32_t clockMs=100;
uint32_t millis(){return clockMs;}
enum class State {Idle, Jog, Cycle, Hold};
struct {State state(){return State::Idle;}} sys;
struct Axis {
    uint32_t reads=0, failures=0, last=100, unrecovered=0, recoveries=0;
    bool exhausted=false;
    void updateEncoderPosition(){++reads;last=clockMs;}
    uint32_t getEncoderReadAttempts(){return reads;}
    uint32_t getEncoderReadFailures(){return failures;}
    uint32_t getEncoderUnrecoveredFailures(){return unrecovered;}
    uint32_t getEncoderRetryRecoveries(){return recoveries;}
    bool encoderRetryExhausted() const{return exhausted;}
    bool encoderFeedbackFresh(uint32_t now) const{return now-last<=100;}
    uint32_t getEncoderFeedbackAge(uint32_t now)const{return now-last;}
};
class Maslow_ {
public:
    bool readingFromSD=false;
    Axis axis[ARM_COUNT];
    struct {int currentState=EXTENDING;} calibration;
    uint32_t encoderTroubleReads[ARM_COUNT]={},encoderTroubleFailures[ARM_COUNT]={}, encoderTroubleMs[ARM_COUNT]={};
    String encoderStopReason;
    int stops=0;
    void stopMotors(){++stops;}
    String axis_id_to_label(int id){return id==BLEncoderLine?"BL":"other";}
    int failingEncoder(String&,bool,uint32_t);
    bool updateEncoderPositions();
};
METHODS
int main(){
    Maslow_ m;
    assert(m.updateEncoderPositions());
    clockMs+=2;
    assert(m.updateEncoderPositions() && m.axis[_TL].reads==1 && m.axis[_TR].reads==0);
    assert(m.updateEncoderPositions() && m.axis[_TR].reads==1);
    assert(m.updateEncoderPositions() && m.axis[_BL].reads==1);
    assert(m.updateEncoderPositions() && m.axis[_BR].reads==1);
    clockMs=1101;
    for(auto& a:m.axis){a.last=clockMs;a.reads=200;}
    m.axis[_BL].failures=3;
    m.axis[_BL].recoveries=3;
    assert(m.updateEncoderPositions() && m.stops==0);
    clockMs+=1001;
    for(auto& a:m.axis){a.last=clockMs;a.reads+=200;}
    m.axis[_BL].failures+=3;
    m.axis[_BL].unrecovered=3;
    assert(!m.updateEncoderPositions() && m.stops==1);
    assert(m.encoderStopReason.s.find("BL")!=std::string::npos);
    String why;
    assert(m.failingEncoder(why,false,clockMs)==-1);
    assert(m.failingEncoder(why,true,clockMs)==_BL);
    clockMs+=10000;
    for(auto& a:m.axis)a.last=clockMs;
    assert(m.failingEncoder(why,true,clockMs)==-1);
    m.axis[_BR].exhausted=true;
    assert(m.failingEncoder(why,false,clockMs)==_BR);
    m.axis[_BR].exhausted=false;
    m.axis[_BR].last=clockMs-101;
    assert(m.failingEncoder(why,false,clockMs)==_BR);
    clockMs+=1001;
    for(auto& a:m.axis){a.last=clockMs;a.reads+=200;}
    m.axis[_BL].failures+=30;
    m.axis[_BL].recoveries+=30;
    assert(!m.updateEncoderPositions());
}
'''.replace('METHODS', methods))


if __name__ == '__main__':
    unittest.main()
