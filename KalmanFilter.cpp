#include "KalmanFilter.h"

// [AUDIT-INUTILE] Yiorderfilter() : filtre complémentaire du 1er ordre, jamais appelé (garder si comparaison avec le Kalman)
void KalmanFilter::Yiorderfilter(float angle_m, float gyro_m,float dt,float K1) {
  angle6 = K1 * angle_m + (1 - K1) * (angle6 + gyro_m * dt);
}

// [RÔLE] Kalman_Filter() : fusionne le gyroscope (rapide mais dérive) et
// l'accéléromètre (stable mais bruité). Estime aussi le biais du gyroscope
// (q_bias). Appelée par Angle(), donc dans l'ISR 5 ms.
// Q_angle, Q_gyro : confiance dans le modèle ; R_angle : bruit de l'accéléromètre.
void KalmanFilter::Kalman_Filter(double angle_m, double gyro_m,float dt,float Q_angle,float Q_gyro,float R_angle,float C_0) {
  angle += (gyro_m - q_bias) * dt;
  angle_err = angle_m - angle;
  Pdot[0] = Q_angle - P[0][1] - P[1][0];
  Pdot[1] = - P[1][1];
  Pdot[2] = - P[1][1];
  Pdot[3] = Q_gyro;
  P[0][0] += Pdot[0] * dt;
  P[0][1] += Pdot[1] * dt;
  P[1][0] += Pdot[2] * dt;
  P[1][1] += Pdot[3] * dt;
  PCt_0 = C_0 * P[0][0];
  PCt_1 = C_0 * P[1][0];
  E = R_angle + C_0 * PCt_0;
  K_0 = PCt_0 / E;
  K_1 = PCt_1 / E;
  t_0 = PCt_0;
  t_1 = C_0 * P[0][1];
  P[0][0] -= K_0 * t_0;
  P[0][1] -= K_0 * t_1;
  P[1][0] -= K_1 * t_0;
  P[1][1] -= K_1 * t_1;
  angle += K_0 * angle_err;
  q_bias += K_1 * angle_err;
  angle_dot = gyro_m - q_bias;  // [AUDIT-INUTILE] angle_dot jamais lu (coûte du temps dans l'ISR)
}

// [RÔLE] Angle() : convertit les mesures brutes, puis appelle le Kalman.
// [ISR 5 ms] appelée à chaque passage de balanceCar().
// [AUDIT-INUTILE] ax, gy et K1 sont reçus mais pas utilisés.
void KalmanFilter::Angle(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1) {
  float Angle = atan2(ay , az) * 57.3;  // [AUDIT-VALEUR] 57.3 -> RAD_TO_DEG (déjà défini par Arduino)
  Gyro_x = (gx - 128.1) / 131;  // [AUDIT-VALEUR] 128.1 -> GYRO_X_OFFSET_RAW (mesuré sur UN capteur, le tien peut différer) ; 131 -> GYRO_LSB_PER_DPS (±250 °/s) ; [AUDIT-DUPLICATION] avec angular_velocity_zero
  Kalman_Filter(Angle, Gyro_x, dt, Q_angle, Q_gyro, R_angle, C_0);
  Gyro_z = -gz / 131;  // [BUG B4] division entière (int / int) : arrondi au °/s -> écrire 131.0
}
