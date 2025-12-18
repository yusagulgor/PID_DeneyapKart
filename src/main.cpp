// Gyrolarda bias olur . Onun için calibrate laszım imiş.
#include <Arduino.h>
#include "IMUYaw.h"
#include "PIDController.h"
#include "RobotMotor.h"

#define ENA D0
#define IN1 D9
#define IN2 D8
#define ENB D1
#define IN3 D7
#define IN4 D6

const float Kp = 4.0;
const float Ki = 0.0;
const float Kd = 2.0;

IMUYaw imu;
RobotMotor robot(ENA, IN1, IN2, ENB, IN3, IN4);
PIDController pid(Kp, Ki, Kd);

void setup() {
    Serial.begin(115200);
    delay(2000); 
    
    if (!imu.begin()) {
        Serial.println("HATA: IMU başlatılamadı!");
        while(1);
    }
    imu.calibrateGyro(300);
    Serial.println("Kalibrasyon tamamlandı");
    
    robot.begin();
    robot.attachIMU(&imu);
    robot.attachPID(&pid);
    
    imu.reset();
}

void loop() {
    robot.turnToAngle(-90); 
    delay(2000);
}
