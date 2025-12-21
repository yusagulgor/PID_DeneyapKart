#include "PIDController.h"

PIDController::PIDController(float Kp, float Ki, float Kd) {
    this->Kp = Kp;
    this->Ki = Ki;
    this->Kd = Kd;
    prevError = 0;
    integral = 0;
}

float PIDController::compute(float setpoint, float input, float dt) {

    // P 
    float error = setpoint - input;
    float Pout = Kp * error;
    
    // I 
    integral += error * dt;
    float Iout = Ki * integral;
    
    // D terimi 
    float derivative = (error - prevError) / dt;
    float Dout = Kd * derivative;
    
    prevError = error;
    
    return Pout + Iout + Dout;
}


void PIDController::reset() {
    prevError = 0;
    integral = 0;
}
