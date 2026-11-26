/*
 * @Author: INGLIN Yann, DELAHAIS Elian
 */
// ==========================================================================
//  TUMBLLER (ELEGOO) - FICHIER PRINCIPAL - VERSION COMMENTÉE POUR L'AUDIT
// ==========================================================================
//
// 
//    [RÔLE]               ce que fait la fonction, qui l'appelle, à quelle fréquence
//    [ISR 5 ms]           tout ce qui concerne l'interruption d'équilibre
//    [AUDIT-INUTILE]      fonction / variable / branche jamais utilisée
//    [AUDIT-VALEUR]       nombre écrit en dur, avec le nom proposé
//    [AUDIT-DUPLICATION]  code répété, avec la factorisation proposée
//    [BUG Bx]             défaut de comportement (détail dans LISEZMOI_AUDIT.md)
//    [RISQUE]             fonctionne aujourd'hui mais fragile
//    [À VÉRIFIER]         comportement peut-être voulu, à confirmer
//
//  Deux « mondes » se partagent les variables globales :
//    - l'ISR de 5 ms : balanceCar() dans BalanceCar.h (tient le robot debout)
//    - loop()        : lit les commandes et capteurs, écrit des consignes
//  L'ISR est DÉCLARÉE dans BalanceCar.h ligne ~177 (MsTimer2::set(5, balanceCar))
//  et son vecteur matériel est dans MsTimer2.cpp : ISR(TIMER2_OVF_vect).
//
// ==========================================================================
#include <Arduino.h>
#include "PinChangeInt.h"
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "voltage.h"

unsigned long start_prev_time = 0;  // Instant de référence des délais START/STOP (mis à jour par les touches '4' et '5')
boolean carInitialize_en = true;  // [AUDIT-INUTILE] jamais lue ni écrite ailleurs

// [RÔLE] functionMode() : exécute le comportement autonome choisi
// (évitement, suivi, fuite). Appelée par loop() à chaque tour.
// Les modes IDLE et BLUETOOTH ne font rien ici : en BLUETOOTH, c'est
// keyEventHandle() + setMotionState() qui pilotent directement.
void functionMode()
{
  switch (function_mode)
  {
  case IDLE:
    break;
  case IRREMOTE:  // [AUDIT-INUTILE] aucune ligne ne met function_mode = IRREMOTE (télécommande IR non implémentée)
    break;
  case OBSTACLE:
    obstacleAvoidanceMode();
    break;
  case FOLLOW:
    followMode();
    break;
  case BLUETOOTH:
    break;  // [AUDIT-INUTILE] case vide, comme IDLE et default
  case FOLLOW2:
    followMode2();
    break;
  default:
    break;
  }
}

// [RÔLE] setMotionState() : traduit motion_mode (avancer, reculer, tourner...)
// en consignes setting_car_speed / setting_turn_speed, LUES PAR L'ISR 5 ms.
// Gère aussi les états STOP (robot tombé) et START (remise debout).
// Appelée par loop() à chaque tour.
// [AUDIT-DUPLICATION] 100 lignes pour un tableau 4 mouvements x 5 modes qui ne
// contient que 3 niveaux de vitesse ; FOLLOW et FOLLOW2 sont identiques.
// -> un petit tableau { vitesse, rotation } indexé par le mode suffirait
//    (en gardant le cas BLUETOOTH qui ne remet pas l'autre consigne à 0).
// [AUDIT-VALEUR] 20 = SPEED_FOLLOW, 40 = SPEED_DEFAULT, 80 = SPEED_REMOTE,
//                50 = TURN_DEFAULT, 80 = TURN_REMOTE
void setMotionState()
{
  switch (motion_mode)
  {
  case FORWARD:
    switch (function_mode)
    {
    case FOLLOW:
      setting_car_speed = 20;  // [AUDIT-VALEUR] 20 -> SPEED_FOLLOW
      setting_turn_speed = 0;
      break;
    case FOLLOW2:  // [AUDIT-DUPLICATION] identique à FOLLOW (idem dans les 4 mouvements)
      setting_car_speed = 20;
      setting_turn_speed = 0;
      break;
    case BLUETOOTH:
      setting_car_speed = 80;  // [AUDIT-VALEUR] 80 -> SPEED_REMOTE ; [À VÉRIFIER] ne remet pas setting_turn_speed à 0 : après 'l' puis 'f', le robot avance en courbe
      break;
    case IRREMOTE:
      setting_car_speed = 80;
      setting_turn_speed = 0;
      break;
    default:
      setting_car_speed = 40;  // [AUDIT-VALEUR] 40 -> SPEED_DEFAULT
      setting_turn_speed = 0;
      break;
    }
    break;
  case BACKWARD:
    switch (function_mode)
    {
    case FOLLOW:
      setting_car_speed = -20;
      setting_turn_speed = 0;
      break;
    case FOLLOW2:
      setting_car_speed = -20;
      setting_turn_speed = 0;
      break;
    case BLUETOOTH:
      setting_car_speed = -80;
      break;
    case IRREMOTE:
      setting_car_speed = -80;
      setting_turn_speed = 0;
      break;
    default:
      setting_car_speed = -40;
      setting_turn_speed = 0;
      break;
    }
    break;
  case TURNLEFT:
    switch (function_mode)
    {
    case FOLLOW:
      setting_car_speed = 0;
      setting_turn_speed = 50;  // [AUDIT-VALEUR] 50 -> TURN_DEFAULT
      break;
    case FOLLOW2:
      setting_car_speed = 0;
      setting_turn_speed = 50;
      break;
    case BLUETOOTH:
      setting_turn_speed = 80;  // [AUDIT-VALEUR] 80 -> TURN_REMOTE ; [À VÉRIFIER] ne remet pas setting_car_speed à 0
      break;
    case IRREMOTE:
      setting_car_speed = 0;
      setting_turn_speed = 80;
      break;
    default:
      setting_car_speed = 0;
      setting_turn_speed = 50;
      break;
    }
    break;
  case TURNRIGHT:
    switch (function_mode)
    {
    case FOLLOW:
      setting_car_speed = 0;
      setting_turn_speed = -50;
      break;
    case FOLLOW2:
      setting_car_speed = 0;
      setting_turn_speed = -50;
      break;
    case BLUETOOTH:
      setting_turn_speed = -80;
      break;
    case IRREMOTE:
      setting_car_speed = 0;
      setting_turn_speed = -80;
      break;
    default:
      setting_car_speed = 0;
      setting_turn_speed = -50;
      break;
    }
    break;
  case STANDBY:  // debout, immobile : l'ISR équilibre avec des consignes nulles
    setting_car_speed = 0;
    setting_turn_speed = 0;
    break;
  // STOP : l'ISR coupe les moteurs. Au bout de 1 s, si le robot a été relevé
  // (angle dans ±22°), retour automatique en STANDBY (l'équilibre reprend).
  // [BUG B2] ce retour automatique annule aussi l'arrêt « batterie faible »
  // décidé dans voltage.h : le robot repart puis s'arrête chaque seconde.
  case STOP:
    if (millis() - start_prev_time > 1000)  // [AUDIT-VALEUR] 1000 -> STOP_SETTLE_MS
    {
      function_mode = IDLE;
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)  // [AUDIT-DUPLICATION] test « debout » écrit 4 fois -> bool isUpright() ; [RISQUE] kalmanfilter_angle (float écrit par l'ISR) lu sans protection
      {
        motion_mode = STANDBY;
        rgb.lightOff();
      }
    }
    break;
  // START : on attend 2 s après la touche '5', puis : debout -> STANDBY
  // (l'équilibre démarre avec une intégrale de vitesse remise à 0), sinon -> STOP.
  case START:
    if (millis() - start_prev_time > 2000)  // [AUDIT-VALEUR] 2000 -> START_SETTLE_MS
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)  // [AUDIT-DUPLICATION] même test que plus haut -> isUpright()
      {
        car_speed_integeral = 0;  // [RISQUE] variable aussi écrite par l'ISR, non volatile, écriture non atomique (float 4 octets)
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

// [RÔLE] keyEventHandle() : exécute la commande reçue dans key_value
// (bouton MODE ou Bluetooth). Appelée par loop() à chaque tour.
//   's' standby   'f' avancer   'b' reculer   'l' gauche   'i' droite
//   '1' suivi     '2' évitement '0' fuite (FOLLOW2)        '3' animations LED
//   '4' coucher le robot        '5' relever / démarrer l'équilibre
//   '6' luminosité 50   '7' luminosité -25   '8' luminosité +25   '9' LED éteintes
//   '*' '#' : rien
void keyEventHandle()
{
  if (key_value != '\0')
  {
    key_flag = key_value;  // mémorise la dernière touche ; lue par l'ISR (cas '4') [RISQUE] non volatile

    switch (key_value)
    {
    case 's':
      rgb.lightOff();
      motion_mode = STANDBY;
      break;
    case 'f':
      rgb.flashBlueColorFront();
      motion_mode = FORWARD;
      break;
    case 'b':
      rgb.flashBlueColorback();
      motion_mode = BACKWARD;
      break;
    case 'l':
      rgb.flashBlueColorLeft();
      motion_mode = TURNLEFT;
      break;
    case 'i':
      rgb.flashBlueColorRight();
      motion_mode = TURNRIGHT;
      break;
    case '1':
      function_mode = FOLLOW;
      follow_flag = 0;
      follow_prev_time = millis();
      break;
    case '2':
      function_mode = OBSTACLE;
      obstacle_avoidance_flag = 0;
      obstacle_avoidance_prev_time = millis();
      break;
    case '3':  // animations BLOQUANTES (loop() figée dans rgbDelay ; l'équilibre continue car il est dans l'ISR). Le goto relance l'animation suivante si on rappuie sur '3'
    rgb_loop:
      key_value = '\0';
      rgb.flag++;
      if (rgb.flag > 6)  // [AUDIT-VALEUR] 6 -> RGB_ANIM_COUNT
      {
        rgb.flag = 1;
      }
      switch (rgb.flag)
      {
      case 0:  // [AUDIT-INUTILE] impossible : rgb.flag est ramené entre 1 et 6 juste au-dessus
        break;
      case 1:
        if (rgb.theaterChaseRainbow(50) && key_value == '3')
          goto rgb_loop;
        break;
      case 2:
        if (rgb.rainbowCycle(20) && key_value == '3')
          goto rgb_loop;
        break;
      case 3:
        if (rgb.theaterChase(127, 127, 127, 50) && key_value == '3')
          goto rgb_loop;
        break;
      case 4:
        if (rgb.rainbow(20) && key_value == '3')
          goto rgb_loop;
        break;
      case 5:
        if (rgb.whiteOverRainbow(20, 30, 4) && key_value == '3')
          goto rgb_loop;
        break;
      case 6:
        if (rgb.rainbowFade2White(3, 50, 50) && key_value == '3')
          goto rgb_loop;
        break;
        break;  // [AUDIT-INUTILE] second break jamais atteint
      default:
        break;
      }
      break;
    // '4' : couche le robot. Recule à PWM 110 pendant (angle - 30)² / 8 ms
    // (delay() BLOQUANT dans loop(), ~112 à 300 ms), puis passe en STOP.
    // L'ISR ne recoupe pas les moteurs pendant ce temps grâce au test key_flag != '4'.
    case '4':
      function_mode = IDLE;
      motion_mode = STOP;
      carBack(110);  // [AUDIT-VALEUR] 110 -> KICK_BACK_PWM
      delay((kalmanfilter_angle - 30) * (kalmanfilter_angle - 30) / 8);  // [AUDIT-VALEUR] 30 et 8 : formule de durée empirique, à nommer et commenter
      carStop();
      start_prev_time = millis();
      rgb.brightRedColor();
      break;
    // '5' : passe en START (relever / démarrer l'équilibre).
    // [BUG B5] le if ne protège rien : motion_mode = START est écrit après, sans
    // condition. Si le test échoue, start_prev_time garde une vieille valeur et
    // l'état START décide immédiatement au lieu d'attendre 2 s.
    // [AUDIT-VALEUR] 500 -> START_DEBOUNCE_MS
    case '5':
      if (millis() - start_prev_time > 500 && kalmanfilter_angle >= balance_angle_min)
      {
        start_prev_time = millis();
        motion_mode = START;
      }
      motion_mode = START;  // [BUG B5] écrit sans condition
      break;
    case '6':
      rgb.brightness = 50;  // [AUDIT-VALEUR] 50 -> BRIGHTNESS_DEFAULT
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    // [AUDIT-DUPLICATION] '7' et '8' identiques au signe près -> changeBrightness(±BRIGHTNESS_STEP)
    case '7':
      rgb.brightRedColor();
      rgb.brightness -= 25;  // [AUDIT-VALEUR] 25 -> BRIGHTNESS_STEP
      if (rgb.brightness <= 0)
      {
        rgb.brightness = 0;
      }
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '8':
      rgb.brightRedColor();
      rgb.brightness += 25;  // [AUDIT-VALEUR] 25 -> BRIGHTNESS_STEP
      if (rgb.brightness >= 255)
      {
        rgb.brightness = 255;
      }
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '9':
      rgb.brightness = 0;
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '0':
      function_mode = FOLLOW2;
      follow_flag = 0;
      follow_prev_time = millis();
      break;
    case '*':  // [AUDIT-INUTILE] case vide
      break;
    case '#':  // [AUDIT-INUTILE] case vide
      break;
    default:
      break;
    }
    if (key_flag == key_value)  // efface la touche, sauf si une nouvelle est arrivée entre-temps
    {
      key_value = '\0';
    }
  }
}

// [RÔLE] setup() : initialisation, une seule fois. L'ordre compte :
// carInitialize() est en dernier car c'est elle qui démarre l'ISR 5 ms.
void setup()
{

  Serial.begin(9600);  // [AUDIT-VALEUR] 9600 -> SERIAL_BAUD (imposé par le module Bluetooth, qui partage ce port)
  ultrasonicInit();
  keyInit();
  rgb.initialize();
  voltageInit();
  start_prev_time = millis();
  carInitialize();  // [ISR 5 ms] démarre le timer : l'équilibre tourne à partir d'ici
}
// [RÔLE] loop() : tourne en continu, interrompue toutes les 5 ms par l'ISR.
// Ne commande JAMAIS les moteurs directement (sauf touche '4') : elle écrit
// des consignes (motion_mode, setting_car_speed, setting_turn_speed) que
// l'ISR applique.
void loop()
{
  getKeyValue();  // bouton MODE -> key_value
  getBluetoothData();  // Bluetooth / port série -> key_value
  keyEventHandle();  // key_value -> motion_mode / function_mode
  getDistance();  // déclenche une mesure ultrason (toutes les 50 ms)
  voltageMeasure();  // batterie (toutes les 1 s)
  setMotionState();  // motion_mode -> consignes lues par l'ISR
  functionMode();  // comportement autonome actif
  checkObstacle();  // IR gauche/droite : salve toutes les 15 ms, décision toutes les 50 ms
  rgb.blink(100);  // LED [AUDIT-VALEUR] 100 -> BLINK_MS
  static unsigned long print_time;
  if (millis() - print_time > 100)  // [AUDIT-VALEUR] 100 -> TELEMETRY_PERIOD_MS
  {
    print_time = millis();
    Serial.println(kalmanfilter.angle);  // angle envoyé aussi au module Bluetooth (même port série)
  }
  // Démarrage : start_time vaut 0 et n'est JAMAIS mis à jour, donc ces tests
  // portent sur le temps écoulé depuis la mise sous tension.
  //   - pendant les 10 premières ms : arrêt forcé
  //   - à 2000 ms : simule la touche '5' (démarrage automatique)
  static unsigned long start_time;
  if (millis() - start_time < 10)  // [AUDIT-VALEUR] 10 -> BOOT_STOP_MS
  {
    function_mode = IDLE;
    motion_mode = STOP;
    carStop();
  }
  if (millis() - start_time == 2000) // Enter the pendulum, the car balances...  // [BUG B3] égalité stricte : si loop() ne passe pas pile à cette milliseconde, l'auto-start est raté -> utiliser >= + un booléen « déjà fait ». [AUDIT-VALEUR] 2000 -> AUTOSTART_MS
  {
    key_value = '5';
  }
}
