#include "IMUYaw.h"
#include <Arduino.h>

IMUYaw::IMUYaw() 
    : yaw(0.0f), gyroBias(0.0f), lastGyroZ(0.0f), 
      lastUpdateTime(0), isCalibrated(false) {
}

bool IMUYaw::begin(uint8_t address) {
    status_t result = imu.begin(address);
    
    if (result == IMU_SUCCESS) {
        reset(); 
        delay(100); 
        
        calibrateGyro(50);
        return true;
    }
    
    return false;
}

void IMUYaw::update() {
    if (lastUpdateTime == 0) {
        lastUpdateTime = millis();
        return;
    }
    
    unsigned long currentTime = millis();
    float dt = (currentTime - lastUpdateTime) / 1000.0f;
    lastUpdateTime = currentTime;
    
    if (dt <= 0.0f || dt > 0.5f) {
        dt = 0.01f; 
    }
    
    lastGyroZ = imu.readFloatGyroZ();
    
    // Bias düzeltmesi yap
    float gyroZCorrected = lastGyroZ;
    if (isCalibrated) {
        gyroZCorrected -= gyroBias;
    }
    
    yaw += gyroZCorrected * dt;
    
    if (yaw >= 360.0f) {
        yaw = fmod(yaw, 360.0f);
    } else if (yaw < 0.0f) {
        yaw = 360.0f + fmod(yaw, 360.0f);
    }
}

void IMUYaw::calibrateGyro(int samples) {
    float sum = 0.0f;
    delay(50);
    
    for (int i = 0; i < samples; i++) {
        float gyroZ = imu.readFloatGyroZ();
        sum += gyroZ;
        delay(10); 
    }
    
    gyroBias = sum / samples;
    isCalibrated = true;
    
    Serial.print("Gyro kalibrasyon tamamlandı. Bias: ");
    Serial.println(gyroBias, 6);
}

void IMUYaw::reset() {
    yaw = 0.0f;
    lastGyroZ = 0.0f;
    lastUpdateTime = millis();
}

float IMUYaw::getRawGyroZ() const {
    return lastGyroZ;
}

float IMUYaw::getYaw() const {
    return yaw;
}

float IMUYaw::getYawRate() const {
    if (isCalibrated) {
        return lastGyroZ - gyroBias;
    }
    return lastGyroZ;
}