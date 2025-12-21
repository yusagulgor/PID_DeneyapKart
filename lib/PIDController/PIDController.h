#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
public:
    PIDController(float Kp, float Ki, float Kd);

    float compute(float target, float current, float dt);
    void reset();

    void setTunings(float Kp, float Ki, float Kd);
    
    // Getter fonksiyonları
    float getKp() const { return Kp; }
    float getKi() const { return Ki; }
    float getKd() const { return Kd; }

private:
    float Kp, Ki, Kd;
    float prevError;
    float integral;
};

#endif
