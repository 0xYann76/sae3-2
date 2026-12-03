// Tumbller (Elegoo) : version équilibre seul.
// Le robot tient en équilibre. Pour le relever quand il est incliné vers l'avant,
// on appuie sur le bouton MODE : il fait exactement ce que faisait la commande
// '5' du code d'origine.
#include <Arduino.h>
#include "PinChangeInt.h"  // inclus ici une seule fois sans LIBCALL_PINCHANGEINT : définit la bibliothèque
#include "Pins.h"
#include "mode.h"
#include "Imu.h"
#include "Balance.h"
#include "Motors.h"
#include "Sensors.h"
#include "Communication.h"
#include "Rgb.h"

volatile MOTION_MODE motion_mode = START;
RGB rgb;

static unsigned long start_prev_time = 0;  // début de l'état START ou STOP en cours
static bool start_request = false;         // démarrage automatique demandé (à 2 s)

// Relève le robot : code de la commande '5' d'origine, à l'identique. État START :
// pendant 2 s, l'interruption pousse les moteurs vers la verticale sans couper en
// cas de chute ; ensuite debout -> STANDBY, sinon STOP et LED rouges.
// Le délai de 2 s n'est relancé que si l'angle est au-dessus de -22° (côté où le
// robot se relève) et si 500 ms se sont écoulées depuis le dernier départ.
void startBalancing()
{
  if (millis() - start_prev_time > 500 && kalmanfilter_angle >= balance_angle_min)
  {
    start_prev_time = millis();
    motion_mode = START;
  }
  motion_mode = START;
}

// Appui sur le bouton MODE : relève le robot comme la commande '5' d'origine.
void handleButton()
{
  if (buttonPressed())
  {
    startBalancing();
  }
}

// Gère les états STANDBY, STOP (robot tombé) et START (démarrage ou redressement).
void setMotionState()
{
  switch (motion_mode)
  {
  case STANDBY:
    setting_car_speed = 0;
    setting_turn_speed = 0;
    break;
  case STOP:
    if (millis() - start_prev_time > 1000)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        motion_mode = STANDBY;
        rgb.lightOff();
      }
    }
    break;
  case START:
    if (millis() - start_prev_time > 2000)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        car_speed_integeral = 0;
        setting_car_speed = 0;
        motion_mode = STANDBY;
        rgb.lightOff();
      }
      else
      {
        motion_mode = STOP;
        carStop();
        rgb.brightRedColor();
      }
    }
    break;
  default:
    break;
  }
}

// Initialise le port série, le bouton, les LED et la mesure de batterie,
// puis démarre l'équilibre (en dernier).
void setup()
{
  Serial.begin(9600);
  keyInit();
  rgb.initialize();
  voltageInit();
  start_prev_time = millis();
  carInitialize();
}

// Boucle principale : bouton, batterie, états, LED, journal série. L'équilibre
// lui-même tourne dans l'interruption de 5 ms (balanceCar).
void loop()
{
  if (start_request)
  {
    start_request = false;
    startBalancing();
  }
  handleButton();
  voltageMeasure();
  setMotionState();
  rgb.blink(100);
  sendTelemetry();
  static unsigned long start_time;
  if (millis() - start_time < 10)
  {
    motion_mode = STOP;
    carStop();
  }
  if (millis() - start_time == 2000) // démarrage automatique (BUG B3 conservé : égalité stricte)
  {
    start_request = true;
  }
}
