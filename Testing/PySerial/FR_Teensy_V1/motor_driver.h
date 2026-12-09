#ifndef MOTOR
#define MOTOR

#include "RoboClaw.h"
#include "elapsedMillis.h"

void set_motor_speed(int motorIndex, int32_t speed);
void set_motor_speeds(int32_t lSpeed, int32_t rSpeed);
String get_telemetry();
void encoder_reset();
void init_motor_controllers(RoboClaw* RC1, RoboClaw* RC2);
void pid_set(int arg1, int arg2, int arg3);
void safety_check(int setpoint, int v);

class Wheel {
  public:
    Wheel();
    uint32_t calcAccel(int32_t newVel);
    int32_t velocity();
  private:
    uint64_t _last;
    int32_t _prevVel;
};

#endif