#include <RoboClaw.h>
#include <EEPROM.h>
#include "motor_driver.h"

#define qpps 3400     // quadrature pulses per second at max rpm
#define ADDRESS 0x80  // default roboclaw address - 128

// pointers to store reference to roboclaws on init
extern RoboClaw *ROBOCLAW_1;
extern RoboClaw *ROBOCLAW_2;

// define wheel classes to store relevant wheel info
Wheel FL;
Wheel BL;
Wheel FR;
Wheel BR;

// start custom function implementations
void set_motor_speed(int motorIndex, int32_t speed) {
  if (motorIndex == 1) {
    uint32_t accel = FL.calcAccel(speed);
    if (speed == 0) ROBOCLAW_1->SpeedM1(ADDRESS, 0);
    else            ROBOCLAW_1->SpeedAccelM1(ADDRESS, accel, speed);
  }
  else if (motorIndex == 2) {
    uint32_t accel = BL.calcAccel(speed);
    if (speed == 0) ROBOCLAW_1->SpeedM2(ADDRESS, 0);
    else            ROBOCLAW_1->SpeedAccelM2(ADDRESS, accel, speed);
  }
  else if (motorIndex == 3) {
    uint32_t accel = FR.calcAccel(speed);
    if (speed == 0) ROBOCLAW_2->SpeedM1(ADDRESS, 0);
    else            ROBOCLAW_2->SpeedAccelM1(ADDRESS, accel, speed);
  }
  else if (motorIndex == 4) {
    uint32_t accel = BR.calcAccel(speed);
    if (speed == 0) ROBOCLAW_2->SpeedM2(ADDRESS, 0);
    else            ROBOCLAW_2->SpeedAccelM2(ADDRESS, accel, speed);
  }
}

void set_motor_speeds(int32_t lSpeed, int32_t rSpeed) {
  ROBOCLAW_1->SpeedM1M2(ADDRESS, lSpeed, lSpeed);
  ROBOCLAW_2->SpeedM1M2(ADDRESS, rSpeed, rSpeed);

  FL.calcAccel(lSpeed);
  BL.calcAccel(lSpeed);
  FR.calcAccel(rSpeed);
  BR.calcAccel(rSpeed);
}

String get_telemetry() {
  int32_t telemetryData[14];

  // Retrieve Encoder counts
  uint32_t count1 = 0, count2 = 0, count3 = 0, count4 = 0;
  for (int i = 0; i < 3; i++) {
    bool v1 = ROBOCLAW_1->ReadEncoders(ADDRESS, count1, count2);
    bool v2 = ROBOCLAW_2->ReadEncoders(ADDRESS, count3, count4);
    if (v1 && v2) break;
  }

  telemetryData[0] = (int32_t)count1;
  telemetryData[1] = (int32_t)count2;
  telemetryData[2] = (int32_t)count3;
  telemetryData[3] = (int32_t)count4;

  // Retrieve Encoder velocities
  uint32_t speed1 = 0, speed2 = 0, speed3 = 0, speed4 = 0;
  for (int i = 0; i < 3; i++) {
    uint8_t status5, status6, status7, status8;
    bool v1, v2, v3, v4;
    speed1 = ROBOCLAW_1->ReadSpeedM1(ADDRESS, &status5, &v1);
    speed2 = ROBOCLAW_1->ReadSpeedM2(ADDRESS, &status6, &v2);
    speed3 = ROBOCLAW_2->ReadSpeedM1(ADDRESS, &status7, &v3);
    speed4 = ROBOCLAW_2->ReadSpeedM2(ADDRESS, &status8, &v4);
    if (v1 && v2 && v3 && v4) break;
  }

  safety_check(FL.velocity(), (int32_t)speed1);
  safety_check(BL.velocity(), (int32_t)speed2);
  safety_check(FR.velocity(), (int32_t)speed3);
  safety_check(BR.velocity(), (int32_t)speed4);

  telemetryData[4] = (int32_t)speed1;
  telemetryData[5] = (int32_t)speed2;
  telemetryData[6] = (int32_t)speed3;
  telemetryData[7] = (int32_t)speed4;

  // Read Currents
  int16_t c1 = 0, c2 = 0, c3 = 0, c4 = 0;
  for (size_t i = 0; i < 3; i++) {
    bool rc1cval = ROBOCLAW_1->ReadCurrents(ADDRESS, c1, c2);
    bool rc2cval = ROBOCLAW_2->ReadCurrents(ADDRESS, c3, c4);
    if (rc1cval && rc2cval) break;
  }
  telemetryData[8] = (int32_t)c1;
  telemetryData[9] = (int32_t)c2;
  telemetryData[10] = (int32_t)c3;
  telemetryData[11] = (int32_t)c4;

  // Read battery voltages
  uint16_t v1 = 0, v2 = 0;
  for (size_t i = 0; i < 3; i++) {
    bool v1val = false, v2val = false;
    v1 = ROBOCLAW_1->ReadMainBatteryVoltage(ADDRESS, &v1val);
    v2 = ROBOCLAW_2->ReadMainBatteryVoltage(ADDRESS, &v2val);
    if (v1val && v2val) break;
  }

  telemetryData[12] = (int32_t)v1;
  telemetryData[13] = (int32_t)v2;

  // Build return telemetry string
  String telemetry;
  telemetry.reserve(64);
  telemetry += 'e';
  for (size_t i = 0; i < 14; i++) telemetry += ' ' + String(telemetryData[i]);
  telemetry += "\r\n";

  return telemetry;
}

void encoder_reset() {
  ROBOCLAW_1->ResetEncoders(ADDRESS);
  ROBOCLAW_2->ResetEncoders(ADDRESS);
}

void pid_set(int arg1, int arg2, int arg3) {
  float p = static_cast<float>(arg1) / 100.0f;
  float i = static_cast<float>(arg2) / 100.0f;
  float d = static_cast<float>(arg3) / 100.0f;
  EEPROM.put(0, p);
  EEPROM.put(4, i);
  EEPROM.put(8, d);
}

void init_motor_controllers(RoboClaw* RC1, RoboClaw* RC2) {
  ROBOCLAW_1 = RC1;
  ROBOCLAW_2 = RC2;
  float fsettings[3] = {0}; // [vP, vI, vD]
  for (size_t idx = 0; idx < 3; idx++) {
    EEPROM.get(idx * sizeof(float), fsettings[idx]);
  }
  ROBOCLAW_1->SetM1VelocityPID(ADDRESS, fsettings[0], fsettings[1], fsettings[2], qpps);
  ROBOCLAW_1->SetM2VelocityPID(ADDRESS, fsettings[0], fsettings[1], fsettings[2], qpps);
  ROBOCLAW_2->SetM1VelocityPID(ADDRESS, fsettings[0], fsettings[1], fsettings[2], qpps);
  ROBOCLAW_2->SetM2VelocityPID(ADDRESS, fsettings[0], fsettings[1], fsettings[2], qpps);
}

void safety_check(int setpoint, int v) {
  if (!(setpoint * v >= 0) && setpoint != 0) {
    Serial.println("ENCODDER ERROR! CHECK WIRE!");
    set_motor_speeds(0, 0);
    while (true) {
      digitalWrite(13, HIGH);
      delay(500);
      digitalWrite(13, LOW);
      delay(500);
      Serial.println("ENCODDER ERROR! CHECK WIRE!");
    }
  }

  if (abs(v) > qpps * 0.75) {
    Serial.println("VELOCITY SETPOINT ERROR!");
    set_motor_speeds(0, 0);
    while (true) {
      digitalWrite(13, HIGH);
      delay(1000);
      digitalWrite(13, LOW);
      delay(1000);
      Serial.println("VELOCITY SETPOINT ERROR!");
    }
  }
}

// start wheel class implementations
Wheel::Wheel() {
  _prevVel = 0;
  _last = micros();
  return;
}


uint32_t Wheel::calcAccel(int32_t newVel){
  uint64_t now = micros();
  double dt = (now - _last) / 1e6f;
  if (dt <= 0) dt = 1e-6;
  uint16_t target_acl = abs(newVel - _prevVel) / dt;
  //Serial.println(target_acl);
  _prevVel = newVel;
  _last = now;
  return target_acl;
 }  

int32_t Wheel::velocity(){
  return _prevVel;
}