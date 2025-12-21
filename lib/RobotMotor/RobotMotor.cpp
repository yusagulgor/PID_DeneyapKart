#include <Arduino.h>
#include "RobotMotor.h"
#include "PIDController.h"
#include "IMUYaw.h"
#include <math.h>

RobotMotor::RobotMotor(int ena, int in1, int in2, int enb, int in3, int in4) 
    : ENA(ena), IN1(in1), IN2(in2), ENB(enb), IN3(in3), IN4(in4) {
}

void RobotMotor::begin() {
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    stop();
}

int RobotMotor::clampSpeed(int speed) {
    return constrain(speed, 0, 255);
}

// --------------------------------MOTOR KOTNROL---------------------------------------------
void RobotMotor::leftStop() {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
}

void RobotMotor::leftForward(int speed) {
    speed = clampSpeed(speed);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, speed);
}

void RobotMotor::leftBackward(int speed) {
    speed = clampSpeed(speed);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, speed);
}

void RobotMotor::rightStop() {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
}

void RobotMotor::rightForward(int speed) {
    speed = clampSpeed(speed);
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, speed);
}

void RobotMotor::rightBackward(int speed) {
    speed = clampSpeed(speed);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, speed);
}

// ---------------------------------------------GENERAL FONKSİYONLAR YAH---------------------------------------
void RobotMotor::stop() {
    leftStop();
    rightStop();
}

void RobotMotor::forward(int speed) {
    speed = clampSpeed(speed);
    leftForward(speed);
    rightForward(speed);
}

void RobotMotor::backward(int speed) {
    speed = clampSpeed(speed);
    leftBackward(speed);
    rightBackward(speed);
}

void RobotMotor::turnLeft(int speed) {
    speed = clampSpeed(speed);
    leftBackward(speed);
    rightForward(speed);
}

void RobotMotor::turnRight(int speed) {
    speed = clampSpeed(speed);
    leftForward(speed);
    rightBackward(speed);
}

void RobotMotor::drive(float v, float w) {

    // w > 0 → sağa dönüş 

    int leftSpeed = static_cast<int>(v + w);    
    int rightSpeed = static_cast<int>(v - w);  
    
    leftSpeed = clampSpeed(abs(leftSpeed));
    rightSpeed = clampSpeed(abs(rightSpeed));
    
    if ((v + w) >= 0) {    
        leftForward(leftSpeed);
    } else {
        leftBackward(leftSpeed);
    }
    
    if ((v - w) >= 0) {    
        rightForward(rightSpeed);
    } else {
        rightBackward(rightSpeed);
    }
}


// --------------------------------------------- PID -----------------------------------------------------------------

void RobotMotor::turnToAngle(float angle) {
    if (imu == nullptr || anglePid == nullptr) {
        Serial.println("IMU veya PID bağlı değil!");
        return;
    }
    
    // Hedef açıyı normalize et
    float targetAngle = fmod(angle, 360.0f);
    if (targetAngle > 180.0f) {
        targetAngle -= 360.0f;
    } else if (targetAngle < -180.0f) {
        targetAngle += 360.0f;
    }
    
    // Serial.print("Hedef açı: ");
    // Serial.println(targetAngle);
    
    anglePid->reset();
    unsigned long lastTime = millis();
    
    while (true) {
        unsigned long now = millis();
        float dt = (now - lastTime) / 1000.0f;
        lastTime = now;
        
        if (dt < 0.001f || dt > 0.1f) {
            dt = 0.01f;
        }
        
        imu->update();
        float currentYaw = imu->getYaw();
        
        // IMU yaw'ını -180 ile 180 aralığına normalize et
        if (currentYaw > 180.0f) {
            currentYaw -= 360.0f;
        }
        
        // Hata hesapla
        float error = targetAngle - currentYaw;
        
        // En kısa yolu seç
        if (error > 180.0f) {
            error -= 360.0f;
        } else if (error < -180.0f) {
            error += 360.0f;
        }
        
        float w = anglePid->compute(0, error, dt);
        
        w = constrain(w, -255.0f, 255.0f);
        
        // Debug çıktıları (daha yavaş)
        static unsigned long lastPrintTime = 0;
        // if (now - lastPrintTime > 200) {
        //     Serial.print("Yaw: ");
        //     Serial.print(currentYaw, 1);
        //     Serial.print("° | Hata: ");
        //     Serial.print(error, 1);
        //     Serial.print("° | w: ");
        //     Serial.println(w, 1);
        //     lastPrintTime = now;
        // }
        
        drive(0, w);
        
        // Hedefe ulaşıldı mı kontrol et (küçük tolerans)
        if (fabs(error) < 0.1f) {
            break;
        }
        
        delay(10);
    }
    
    stop();
    Serial.println("Dönüş tamamlandı");
}

void RobotMotor::attachIMU(IMUYaw* imuRef) {
    imu = imuRef;
}

void RobotMotor::setAnglePID(PIDController* pid) {
    anglePid = pid;
    Serial.println("Açısal PID ayarlandı");
}

void RobotMotor::setPositionPID(PIDController* pid) {
    positionPid = pid;
    Serial.println("Hız PID ayarlandı");
}