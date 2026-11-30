#ifndef BALANCECAR_H
#define BALANCECAR_H

#include <Arduino.h>

// Partagées entre loop() et l'interruption d'équilibre
extern volatile int setting_car_speed;
extern volatile int setting_turn_speed;
extern volatile double car_speed_integeral;
extern volatile float kalmanfilter_angle;

const char balance_angle_min = -22;
const char balance_angle_max = 22;

// Arrête les deux moteurs (PWM à 0).
void carStop();

// Fait tourner les deux moteurs en arrière à la vitesse donnée.
void carBack(unsigned char speed);

// Configure les broches moteur, initialise le MPU6050, branche les interruptions
// des encodeurs et démarre l'interruption d'équilibre de 5 ms.
void carInitialize();

#endif
