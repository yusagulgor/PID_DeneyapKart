#pragma once
#include <Arduino.h>
#include "IMUYaw.h"
#include "PIDController.h"

class RobotMotor {
public:
    RobotMotor(int ena, int in1, int in2, int enb, int in3, int in4);
    void begin();
    
    void forward(int speed);
    void backward(int speed);
    void turnLeft(int speed);
    void turnRight(int speed);
    void stop();
    void drive(float v, float w);

    void turnToAngle(float angle);
    
    // Bileşen bağlantıları
    void attachIMU(IMUYaw* imu);

    void setAnglePID(PIDController* anglePid);        
    void setPositionPID(PIDController* positionPid);    

private:

    int ENA, IN1, IN2;
    int ENB, IN3, IN4;
    
    IMUYaw* imu = nullptr;

    PIDController* anglePid = nullptr;    // Açısal kontrol için PID
    PIDController* positionPid = nullptr;    // GOXmeter için kontrol için PID (encoder)
    
    int clampSpeed(int speed);
    
    void leftStop();
    void leftForward(int speed);
    void leftBackward(int speed);
    void rightStop();
    void rightForward(int speed);
    void rightBackward(int speed);
};