// imu.h - MPU-6050 driver for the hovercraft on P7 (Arduino Wire, SDA = A4, SCL = A5)

#ifndef IMU_H
#define IMU_H

#include <Arduino.h>

uint8_t IMU_Init(void);              // 1 = IMU found
uint8_t IMU_Calibrate(void);         // ~2 s, still, fans off. 1 = OK
void    IMU_Update(void);            // call every loop
float   IMU_Yaw(void);               // degrees, -180..+180
void    IMU_SetTarget(float change); // target = yaw + change
uint8_t IMU_TurnFinished(void);      // 1 = within tolerance of target
float   IMU_Steer(void);             // servo correction in degrees

float   IMU_Target(void);
float   IMU_HeadingError(void);      // target - yaw, -180..+180
float   IMU_YawRate(void);           // deg/s
uint8_t IMU_Connected(void);
void    IMU_SetSpinBrake(float rate, float clear, float kd); // defaults 90, 25, 0.5
uint8_t IMU_Spinning(void);          // 1 = turning too fast: IMU_Steer() is braking the spin

// Wall impact: 1 if the smoothed horizontal acceleration went over
// IMU_BUMP_G since the last call (reading clears it).
uint8_t IMU_Bumped(void);
float   IMU_BumpPeak(void);          // highest value (g) since the last call, then reset

// Why the last IMU_Calibrate() failed: 0 = OK, 1 = IMU not found,
// 2 = FIFO setup failed, 3 = I2C read failed, 4 = no gyro data (value = samples),
// 5 = moved (value = deg/s range), 6 = accel not ~1 g (value = g)
uint8_t IMU_CalError(void);
float   IMU_CalValue(void);

#endif
