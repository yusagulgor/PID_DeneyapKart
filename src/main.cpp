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

const float ANGLE_Kp = 7.0;
const float ANGLE_Ki = 2.1;
const float ANGLE_Kd = 0.3;

IMUYaw imu;
RobotMotor robot(ENA, IN1, IN2, ENB, IN3, IN4);
PIDController anglePid(ANGLE_Kp, ANGLE_Ki, ANGLE_Kd);

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("Robot başlatılıyor...");
    
    if (!imu.begin()) {
        Serial.println("IMU hatası!");
        while(1);
    }
    
    imu.calibrateGyro(300);
    Serial.println("Kalibrasyon tamam");
    
    robot.begin();
    robot.attachIMU(&imu);
    robot.setAnglePID(&anglePid);
    imu.reset();  
    
}



void loop() {
    robot.turnToAngle(90);
    
    while(1) {
        delay(1000);
    }
}


// // Farklı açılarda test
//     float testAngles[] = {-90, 45, 180, -45, 0};
    
//     for (float angle : testAngles) {
//         Serial.print("\n\n");
//         Serial.print(">>> ");
//         Serial.print(angle);
//         Serial.println(" dereceye dönüyor...");
        
//         robot.turnToAngle(angle);
        
//         delay(2000); // Testler arası bekleme
        
//         // Manuel kontrol için IMU değerini göster
//         imu.update();
//         Serial.print("Şu anki yaw: ");
//         Serial.println(imu.getYaw());
//     }
    
//     Serial.println("\nTüm testler tamamlandı!");
//     while(1) {
//         delay(1000);
//     }