#ifndef KalmanFilter_h
#define KalmanFilter_h

#if defined(ARDUINO) && (ARDUINO >= 100)
#include <Arduino.h>
#else
#include <WProgram.h>
#endif

// [RÔLE] Estimation de l'angle d'inclinaison à partir du MPU6050.
// Utilisée uniquement dans l'ISR 5 ms (balanceCar).
class KalmanFilter
{
public:
  void Yiorderfilter(float angle_m, float gyro_m,float dt,float K1);  // [AUDIT-INUTILE] filtre complémentaire jamais appelé
  void Kalman_Filter(double angle_m, double gyro_m,float dt,float Q_angle,float Q_gyro,float R_angle,float C_0);
  void Angle(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1);
  float Gyro_x, Gyro_y, Gyro_z;  // [AUDIT-INUTILE] Gyro_y jamais utilisé
  float accelz = 0;  // [AUDIT-INUTILE]
  float angle;
  float angle6;  // [AUDIT-INUTILE] sert seulement à Yiorderfilter
private:
  float angle_err, q_bias;
  float Pdot[4] = { 0, 0, 0, 0};
  float P[2][2] = {{ 1, 0 }, { 0, 1 }};
  float PCt_0, PCt_1, E, K_0, K_1, t_0, t_1;
  float angle_dot;  // [AUDIT-INUTILE] calculé mais jamais lu
};

#endif