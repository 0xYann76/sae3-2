/*
 * @Description: In User Settings Edit
 * @Author: your name
 * @Date: 2019-10-08 09:35:07
 * @LastEditTime: 2019-10-11 16:25:04
 * @LastEditors: Please set LastEditors
 */
// ==========================================================================
//  BalanceCar.h : ÉQUILIBRE + MOTEURS + ENCODEURS   [ISR 5 ms]
// ==========================================================================
//  Contient l'ISR d'équilibre balanceCar() (appelée toutes les 5 ms) et son
//  démarrage dans carInitialize().
// ==========================================================================
#include "MsTimer2.h"
#include "KalmanFilter.h"
#include "I2Cdev.h"
//#include "MPU6050_6Axis_MotionApps20.h"

#include "MPU6050.h"
#include "Wire.h"
MPU6050 mpu;
KalmanFilter kalmanfilter;

//Setting PID parameters

double kp_balance = 55, kd_balance = 0.75;  // équilibre PD (toutes les 5 ms) : P ramène vers la verticale, D amortit
double kp_speed = 10, ki_speed = 0.26;  // vitesse PI (toutes les 40 ms)
double kp_turn = 2.5, kd_turn = 0.5;  // [AUDIT-INUTILE] kp_turn n'est jamais utilisé : seul kd_turn agit sur la rotation

//Setting MPU6050 calibration parameters
double angle_zero = 0;            //x axle angle calibration  // [AUDIT-DUPLICATION] calibration prévue mais à 0 ; la vraie correction est codée en dur (128.1 dans KalmanFilter.cpp)
double angular_velocity_zero = 0; //x axle angular velocity calibration  // [AUDIT-DUPLICATION] idem : n'agit que sur le terme D, alors que 128.1 agit sur le Kalman

volatile unsigned long encoder_count_right_a = 0;  // compteur incrémenté par l'ISR encodeur ; [RISQUE] 32 bits lus sans couper les interruptions
volatile unsigned long encoder_count_left_a = 0;
int16_t ax, ay, az, gx, gy, gz;  // [AUDIT-INUTILE] ax et gy sont lus mais jamais utilisés par Angle()
float dt = 0.005, Q_angle = 0.001, Q_gyro = 0.005, R_angle = 0.5, C_0 = 1, K1 = 0.05;  // [ISR 5 ms] dt DOIT valoir la période du timer (5 ms, ligne MsTimer2::set plus bas) ; [AUDIT-VALEUR] dt -> CONTROL_PERIOD_MS / 1000.0 ; [AUDIT-INUTILE] K1 transmis mais inutilisé

int encoder_left_pulse_num_speed = 0;
int encoder_right_pulse_num_speed = 0;
double speed_control_output = 0;
double rotation_control_output = 0;
double speed_filter = 0;  // vitesse filtrée (passe-bas)
int speed_control_period_count = 0;  // compte les passages de l'ISR pour la boucle vitesse (1 sur 8)
double car_speed_integeral = 0;  // [RISQUE] écrite par l'ISR ET par loop() (Tumbller.ino, état START), non volatile
double speed_filter_old = 0;  // [AUDIT-DUPLICATION] contient toujours la même valeur que speed_filter
int setting_car_speed = 0;  // consigne écrite par loop(), lue par l'ISR ; [RISQUE] non volatile
int setting_turn_speed = 0;  // consigne écrite par loop(), lue par l'ISR ; [RISQUE] non volatile
double pwm_left = 0;
double pwm_right = 0;
float kalmanfilter_angle;  // angle écrit par l'ISR, lu par loop() ; [RISQUE] non volatile, float lu de façon non atomique
// char balance_angle_min = -27;
// char balance_angle_max = 27;
char balance_angle_min = -22;  // [AUDIT-VALEUR] angle de chute en degrés -> FALL_ANGLE_DEG ; préférer int8_t à char
char balance_angle_max = 22;

// [RÔLE] carStop() : PWM à 0 sur les deux moteurs.
// Appelée par l'ISR (toutes les 5 ms en STOP), par loop() et par la touche '4'.
void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);  // [BUG B2] remet le driver en marche : annule le STBY LOW de la coupure batterie (voltage.h)
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// [AUDIT-INUTILE] carForward() n'est jamais appelée
void carForward(unsigned char speed)
{
  digitalWrite(AIN1, 0);
  digitalWrite(BIN1, 0);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// [RÔLE] carBack() : deux moteurs en arrière. Utilisée seulement par la touche '4'.
void carBack(unsigned char speed)
{
  digitalWrite(AIN1, 1);
  digitalWrite(BIN1, 1);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// ##########################################################################
//  [ISR 5 ms] balanceCar() : L'INTERRUPTION D'ÉQUILIBRE
// ##########################################################################
//  Appelée toutes les 5 ms par MsTimer2 (voir carInitialize() plus bas et
//  MsTimer2.cpp). Interrompt loop() n'importe où.
// ##########################################################################
void balanceCar()
{
  sei();  // réautorise les interruptions DANS l'ISR : indispensable pour l'I2C (Wire) et pour que les encodeurs continuent à compter
  // --- 1. Encodeurs : impulsions depuis le dernier passage. Une seule voie câblée : le SENS est DEVINÉ d'après le signe du PWM précédent ---
  encoder_left_pulse_num_speed += pwm_left < 0 ? -encoder_count_left_a : encoder_count_left_a;
  encoder_right_pulse_num_speed += pwm_right < 0 ? -encoder_count_right_a : encoder_count_right_a;
  encoder_count_left_a = 0;  // [RISQUE] une impulsion arrivée entre la lecture et cette remise à 0 est perdue
  encoder_count_right_a = 0;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);  // --- 2. lecture I2C des 6 axes (~1,6 ms à 100 kHz)
  kalmanfilter.Angle(ax, ay, az, gx, gy, gz, dt, Q_angle, Q_gyro, R_angle, C_0, K1);  // --- 3. Kalman : angle (°), Gyro_x (tangage °/s), Gyro_z (lacet)
  kalmanfilter_angle = kalmanfilter.angle;
  // --- 4. Boucle d'ÉQUILIBRE (PD), à chaque passage = 200 Hz ---
  double balance_control_output = kp_balance * (kalmanfilter_angle - angle_zero) + kd_balance * (kalmanfilter.Gyro_x - angular_velocity_zero);

  // --- 5. Boucles VITESSE (PI) et ROTATION, 1 passage sur 8 = 40 ms ---
  speed_control_period_count++;
  if (speed_control_period_count >= 8)  // [AUDIT-VALEUR] 8 -> SPEED_LOOP_DIVIDER
  {
    speed_control_period_count = 0;
    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;  // vitesse moyenne des deux roues
    encoder_left_pulse_num_speed = 0;
    encoder_right_pulse_num_speed = 0;
    speed_filter = speed_filter_old * 0.7 + car_speed * 0.3;  // [AUDIT-VALEUR] filtre passe-bas 0.7 / 0.3 -> SPEED_FILTER_ALPHA = 0.3
    speed_filter_old = speed_filter;  // [AUDIT-DUPLICATION] variable inutile, speed_filter suffit
    car_speed_integeral += speed_filter;
    car_speed_integeral += -setting_car_speed;  // l'intégrale accumule l'écart à la consigne de loop()
    car_speed_integeral = constrain(car_speed_integeral, -3000, 3000);  // [AUDIT-VALEUR] 3000 -> SPEED_INTEGRAL_LIMIT (anti-emballement)
    speed_control_output = -kp_speed * speed_filter - ki_speed * car_speed_integeral;
    rotation_control_output = setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;  // consigne + amortissement ; pas de terme P (kp_turn inutilisé)
  }

  // --- 6. Mélange : la vitesse est SOUSTRAITE de l'équilibre : pour avancer, le
  // robot doit d'abord se pencher, c'est la boucle d'équilibre qui fait rouler ---
  pwm_left = balance_control_output - speed_control_output - rotation_control_output;
  pwm_right = balance_control_output - speed_control_output + rotation_control_output;

  pwm_left = constrain(pwm_left, -255, 255);  // [AUDIT-VALEUR] 255 -> PWM_MAX
  pwm_right = constrain(pwm_right, -255, 255);
  // --- 7. Chute : hors de ±22° (et hors START/STOP) -> STOP ---
  if (motion_mode != START && motion_mode != STOP && (kalmanfilter_angle < balance_angle_min || balance_angle_max < kalmanfilter_angle))  // [AUDIT-DUPLICATION] test « debout » -> isUpright()
  {
    motion_mode = STOP;
    carStop();
  }

  // --- 8. Application aux moteurs ---
  // [AUDIT-DUPLICATION] les deux branches STOP ne diffèrent que par carStop()
  // -> un seul bloc puis : if (key_flag != '4') carStop();  (zone sensible : tester robot tenu)
  if (motion_mode == STOP && key_flag != '4')
  {
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
    carStop();
  }
  else if (motion_mode == STOP)
  {
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
  }
  else
  {
    // [AUDIT-DUPLICATION] bloc gauche / bloc droit identiques -> setMotor(dirPin, pwmPin, valeur)
    if (pwm_left < 0)
    {
      digitalWrite(AIN1, 1);
      analogWrite(PWMA_LEFT, -pwm_left);
    }
    else
    {
      digitalWrite(AIN1, 0);
      analogWrite(PWMA_LEFT, pwm_left);
    }
    if (pwm_right < 0)
    {
      digitalWrite(BIN1, 1);
      analogWrite(PWMB_RIGHT, -pwm_right);
    }
    else
    {
      digitalWrite(BIN1, 0);
      analogWrite(PWMB_RIGHT, pwm_right);
    }
  }
}

// [RÔLE] ISR de l'encodeur droit (broche 4, via PinChangeInt) : +1 par front
void encoderCountRightA()
{
  encoder_count_right_a++;
}

// [RÔLE] ISR de l'encodeur gauche (broche 2, INT0) : +1 par front
void encoderCountLeftA()
{
  encoder_count_left_a++;
}

// [RÔLE] carInitialize() : broches moteur, MPU6050, interruptions encodeurs,
// puis démarrage de l'ISR 5 ms. Appelée une fois par setup().
void carInitialize()
{
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  carStop();
  Wire.begin();
  mpu.initialize();  // [RISQUE] pas de mpu.testConnection() : sans capteur, l'ISR attendra 1000 ms par lecture (timeout I2Cdev)
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderCountLeftA, CHANGE);
  attachPinChangeInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);
  // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
  //  [ISR 5 ms] LOCALISATION : ICI l'ISR d'équilibre est déclarée et démarrée.
  //  Timer2 déborde toutes les 1 ms ; MsTimer2 appelle balanceCar() 1 fois sur 5.
  //  [AUDIT-VALEUR] 5 -> CONTROL_PERIOD_MS, et dt (en haut du fichier) doit
  //  valoir CONTROL_PERIOD_MS / 1000.0 : NE JAMAIS changer l'un sans l'autre.
  // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
  MsTimer2::set(5, balanceCar);
  MsTimer2::start();
}
