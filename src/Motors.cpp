#include "Motors.h"
#include "Pins.h"

// Configure les broches du driver moteur puis arrête les moteurs.
void motorsInit()
{
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  carStop();
}

// Arrête les deux moteurs (PWM à 0).
void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// Fait tourner les deux moteurs en arrière à la vitesse donnée.
void carBack(unsigned char speed)
{
  digitalWrite(AIN1, 1);
  digitalWrite(BIN1, 1);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// Applique les commandes PWM signées aux deux moteurs (le signe choisit le sens).
void setMotorsPwm(double pwm_left, double pwm_right)
{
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
