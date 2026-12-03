#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include "Imu.h"

MPU6050 mpu;
KalmanFilter kalmanfilter;
int16_t ax, ay, az, gx, gy, gz;
float Q_angle = 0.001, Q_gyro = 0.005, R_angle = 0.5, C_0 = 1;

// Démarre le bus I2C et initialise le MPU6050.
void imuInit()
{
  Wire.begin();
  mpu.initialize();
}

// Lit les 6 axes du MPU6050 et met à jour l'angle avec le filtre de Kalman.
void imuUpdate(float dt)
{
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  kalmanfilter.Angle(ax, ay, az, gx, gy, gz, dt, Q_angle, Q_gyro, R_angle, C_0);
}
