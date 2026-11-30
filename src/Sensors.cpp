#define LIBCALL_PINCHANGEINT
#include "PinChangeInt.h"
#include "Sensors.h"
#include "mode.h"
#include "Rgb.h"
#include "Pins.h"

// ---- Ultrason et infrarouge ----
bool left_flag[10] = {false};
unsigned char left_count_flag = 0;
unsigned char left_index = 0;
bool right_flag[10] = {false};
unsigned char right_count_flag = 0;
unsigned char right_index = 0;

volatile char measure_flag = 0;
volatile double distance_value = 0;
unsigned long measure_prev_time = 0;
unsigned long get_distance_prev_time = 0;

unsigned long ir_send_time = 0;
volatile unsigned char left_receive_flag = 0;
volatile unsigned int left_count = 0;
unsigned long left_count_time = 0;
bool left_is_obstacle = false;

volatile unsigned char right_receive_flag = 0;
volatile unsigned int right_count = 0;
unsigned long right_count_time = 0;
bool right_is_obstacle = false;

// Filtre la détection IR droite : vote glissant sur les 10 dernières mesures.
void rightFilter(bool value)
{
  if (right_flag[right_index])
    right_count_flag--;
  if (value)
    right_count_flag++;
  right_flag[right_index] = value;
  right_index++;
  if (right_index >= 10)
    right_index = 0;
}

// Filtre la détection IR gauche : vote glissant sur les 10 dernières mesures.
void leftFilter(bool value)
{
  if (left_flag[left_index])
    left_count_flag--;
  if (value)
    left_count_flag++;
  left_flag[left_index] = value;
  left_index++;
  if (left_index >= 10)
    left_index = 0;
}

// Émet une salve d'impulsions infrarouges (~38 kHz) sur la broche donnée.
void send38K(int pin)
{
  for (int i = 0; i < 39; i++)
  {
    digitalWrite(pin, LOW);
    delayMicroseconds(9);
    digitalWrite(pin, HIGH);
    delayMicroseconds(9);
  }
}

// Interruption du récepteur IR gauche : compte les impulsions infrarouges reçues.
void leftReceive()
{
  if (left_receive_flag == 0)
  {
    left_receive_flag = 1;
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, RISING);
  }
  else if (left_receive_flag == 1)
  {
    left_count++;
    left_receive_flag = 0;
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);
  }
}

// Interruption du récepteur IR droit : compte les impulsions infrarouges reçues.
void rightReceive()
{
  if (right_receive_flag == 0)
  {
    right_receive_flag = 1;
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, RISING);
  }
  else if (right_receive_flag == 1)
  {
    right_count++;
    right_receive_flag = 0;
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING);
  }
}

// Configure les broches de l'ultrason et de l'infrarouge, et les interruptions des récepteurs IR.
void ultrasonicInit()
{
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(IR_SEND_PIN, OUTPUT);
  pinMode(LEFT_RECEIVE_PIN, INPUT_PULLUP);
  pinMode(RIGHT_RECEIVE_PIN, INPUT_PULLUP);
  attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);
  attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING);
}

// Émet les salves IR et décide, toutes les 50 ms, s'il y a un obstacle à gauche et à droite.
void checkObstacle()
{
  if (millis() - ir_send_time > 15)
  {
    send38K(IR_SEND_PIN);
    ir_send_time = millis();
  }

  if (millis() - left_count_time > 50)
  {
    if (left_count >= 3)
    {
      leftFilter(true);
    }
    else
    {
      leftFilter(false);
    }
    if (left_count_flag >= 5)
    {
      left_is_obstacle = true;
    }
    else
    {
      left_is_obstacle = false;
    }
    left_count = 0;
    left_count_time = millis();
  }

  if (millis() - right_count_time > 50)
  {
    if (right_count >= 3)
    {
      rightFilter(true);
    }
    else
    {
      rightFilter(false);
    }
    if (right_count_flag >= 5)
    {
      right_is_obstacle = true;
    }
    else
    {
      right_is_obstacle = false;
    }

    right_count = 0;
    right_count_time = millis();
  }
}

// Interruption de l'écho ultrason : chronomètre l'aller-retour du son et calcule la distance en cm.
void measureDistance()
{
  if (measure_flag == 0)
  {
    measure_prev_time = micros();
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, FALLING);
    measure_flag = 1;
  }
  else if (measure_flag == 1)
  {
    distance_value = (micros() - measure_prev_time) * 0.017; //340.29 m/s / 2 -> (340.29*100 cm) /(1000*1000 us) / 2 = 0.0170145
    measure_flag = 2;
  }
}

// Déclenche une mesure ultrason toutes les 50 ms (impulsion sur TRIG).
void getDistance()
{
  if (millis() - get_distance_prev_time > 50)
  {
    get_distance_prev_time = millis();
    measure_flag = 0;
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, RISING);
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
  }
}

// ---- Batterie ----
int low_voltage_flag = 1;
unsigned long vol_measure_time = 0;

// Sélectionne la référence analogique interne de 1,1 V pour mesurer la batterie.
void voltageInit()
{
  analogReference(INTERNAL);
}

// Mesure la tension de la batterie toutes les secondes : fait clignoter les LED
// en rouge si elle est faible, et arrête le robot sous 7,0 V.
void voltageMeasure() //测量电压
{
  if (millis() - vol_measure_time > 1000) //每1000毫秒测量一次
  {
    vol_measure_time = millis();
    double voltage = (analogRead(VOL_MEASURE_PIN) * 1.1 / 1024) * ((10 + 1.5) / 1.5); //读取电压值
    if (voltage > 7.8)                                                                //电池供电
    {
      if (low_voltage_flag == 1)
      {
        rgb.lightOff();
        digitalWrite(STBY_PIN,HIGH);
      }
      low_voltage_flag = 0; //满电压标志
    }
    else
    {
      if (voltage < 7.0) //The battery is low in power and needs to be charged.
      {
        motion_mode = STOP;
        digitalWrite(STBY_PIN,LOW);
      }
      //待机,停止,自动启动, 启动模式
      if (motion_mode == STANDBY || motion_mode == STOP || motion_mode == START)
      {
        rgb.flashRedColor();
      }
      low_voltage_flag = 1; //低电压标志
    }
  }
}
