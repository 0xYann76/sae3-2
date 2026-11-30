#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// Configure les broches du driver moteur puis arrête les moteurs.
void motorsInit();

// Arrête les deux moteurs (PWM à 0).
void carStop();

// Fait tourner les deux moteurs en arrière à la vitesse donnée.
void carBack(unsigned char speed);

// Applique les commandes PWM signées aux deux moteurs (le signe choisit le sens).
void setMotorsPwm(double pwm_left, double pwm_right);

#endif
