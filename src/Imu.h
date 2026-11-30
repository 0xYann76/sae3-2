#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include "KalmanFilter.h"

extern KalmanFilter kalmanfilter;  // angle, Gyro_x (tangage), Gyro_z (lacet)

// Démarre le bus I2C et initialise le MPU6050.
void imuInit();

// Lit les 6 axes du MPU6050 et met à jour l'angle avec le filtre de Kalman.
void imuUpdate(float dt);

#endif
