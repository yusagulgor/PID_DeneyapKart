#ifndef IMUYAW_H
#define IMUYAW_H

#include <Arduino.h>
#include "Deneyap_6EksenAtaletselOlcumBirimi.h"

class IMUYaw {
public:
    IMUYaw();
    
    bool begin(uint8_t address = 0x6B); 
    void update();                     
    void calibrateGyro(int samples = 100); 
    void reset();                       
    
    float getRawGyroZ() const;          
    
    float getYaw() const;              
    float getYawRate() const;           
    
private:
    LSM6DSM imu;
    float yaw;                         
    float gyroBias;                     
    float lastGyroZ;                  
    unsigned long lastUpdateTime;      
    bool isCalibrated;                
};

#endif