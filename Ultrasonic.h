/*
 * @Description: In User Settings Edit
 * @Author: your name
 * @Date: 2019-10-08 09:35:07
 * @LastEditTime: 2019-10-10 14:24:57
 * @LastEditors: Please set LastEditors
 */
// ==========================================================================
//  Ultrasonic.h : capteurs d'obstacles (2 IR + 1 ultrason) et modes autonomes
// ==========================================================================
//  [AUDIT-VALEUR] seuils de distance en cm, avec les MÊMES noms locaux dans
//  trois fonctions mais des valeurs différentes :
//    évitement : super_min 3, distance_min 10, distance_max 45, super_max 400
//    suivi     : distance_min 3, distance_max 35
//    fuite     : distance_min 5, distance_max 35
//  -> préfixer par mode : AVOID_*, FOLLOW_*, FLEE_*
// ==========================================================================
bool left_flag[10] = {false};
unsigned char left_count_flag = 0;
unsigned char left_index = 0;
bool right_flag[10] = {false};
unsigned char right_count_flag = 0;
unsigned char right_index = 0;

char measure_flag = 0;
double distance_value = 0;
unsigned long measure_prev_time = 0;
unsigned long get_distance_prev_time = 0;
char obstacle_avoidance_flag = 0;
unsigned long obstacle_avoidance_prev_time = 0;
int follow_flag = 0;
unsigned long follow_prev_time = 0;
long int turn_count = 0;

unsigned long ir_send_time = 0;
unsigned long left_receive_time = 0;
unsigned char left_receive_flag = 0;
unsigned int left_count = 0;
unsigned long left_count_time = 0;
unsigned long left_test_time = 0;
bool left_test_flag = false;
bool left_is_obstacle = false;

unsigned long right_receive_time = 0;
unsigned char right_receive_flag = 0;
unsigned int right_count = 0;
unsigned long right_count_time = 0;
unsigned long right_test_time = 0;
bool right_test_flag = false;
bool right_is_obstacle = false;

// [RÔLE] rightFilter() / leftFilter() : vote glissant sur les 10 dernières
// fenêtres de 50 ms (compte combien ont vu un obstacle).
// [AUDIT-DUPLICATION] gauche/droite identiques -> une struct IrSide + une fonction.
// [AUDIT-VALEUR] 10 -> IR_VOTE_SIZE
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
/**
 * @brief 发送40个38KHz的脉冲
 * 
 * @param pin 产生脉冲的引脚
 */
// [RÔLE] send38K() : salve infrarouge (bloque ~0,7 ms). Appelée par checkObstacle().
// [AUDIT-VALEUR] 39 -> IR_BURST_PULSES (le commentaire chinois dit 40),
// 9 -> IR_HALF_PERIOD_US. Avec 2 x 9 µs seuls on aurait 55 kHz ; c'est la
// lenteur de digitalWrite (~3-4 µs) qui ramène vers 38 kHz : ne pas remplacer
// digitalWrite par un accès direct au port sans recalculer.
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

/**
 * @brief 接收引脚中断服务函数
 * 
 */
// [RÔLE] leftReceive() / rightReceive() : ISR des récepteurs IR (front
// descendant puis montant) ; comptent les impulsions reçues.
// [AUDIT-DUPLICATION] gauche/droite identiques (les ISR doivent rester deux fonctions).
// [RISQUE] left_count / right_count écrits ici et remis à 0 dans loop() : non volatile.
void leftReceive()
{
  if (left_receive_flag == 0)
  {
    left_receive_time = micros();
    left_receive_flag = 1;
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, RISING);
  }
  else if (left_receive_flag == 1)
  {
    left_test_time = micros() - left_receive_time;
    left_count++;
    left_receive_flag = 0;
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);
  }
}
void rightReceive()
{
  if (right_receive_flag == 0)
  {
    right_receive_time = micros();
    right_receive_flag = 1;
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, RISING);
  }
  else if (right_receive_flag == 1)
  {
    right_test_time = micros() - right_receive_time;
    right_count++;
    right_receive_flag = 0;
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING);
  }
}

// [RÔLE] ultrasonicInit() : broches ultrason et IR + interruptions IR. Appelée par setup().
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

// [RÔLE] checkObstacle() : appelée par loop() à chaque tour.
// Toutes les 15 ms : salve IR. Toutes les 50 ms : obstacle si >= 3 impulsions
// reçues, puis vote (obstacle confirmé si >= 5 des 10 dernières fenêtres).
// [AUDIT-DUPLICATION] bloc gauche / bloc droit identiques.
void checkObstacle()
{
  if (millis() - ir_send_time > 15)  // [AUDIT-VALEUR] 15 -> IR_SEND_PERIOD_MS
  {
    send38K(IR_SEND_PIN);
    ir_send_time = millis();
  }

  if (millis() - left_count_time > 50)  // [AUDIT-VALEUR] 50 -> IR_WINDOW_MS
  {
    // Serial.print(left_count);
    if (left_count >= 3)  // [AUDIT-VALEUR] 3 -> IR_HIT_MIN
    {
      // Serial.print("\tLeft");
      left_is_obstacle = true;  // [AUDIT-INUTILE] écrasé plus bas (l. ~155) ; le côté droit ne le fait pas
      leftFilter(true);
    }
    else
    {
      left_is_obstacle = false;  // [AUDIT-INUTILE] écrasé plus bas
      leftFilter(false);
    }

    // Serial.print(left_count_flag);
    if (left_count_flag >= 5)  // [AUDIT-VALEUR] 5 -> IR_VOTE_MIN
    {
      // Serial.print("\tLeft");
      left_is_obstacle = true;
    }
    else
    {
      left_is_obstacle = false;
    }

    // Serial.println();
    left_count = 0;
    left_count_time = millis();
  }

  if (millis() - right_count_time > 50)
  {
    // Serial.print("\t\t\t");
    // Serial.print(right_count);
    if (right_count >= 3)
    {
      // Serial.print("\tRight");
      rightFilter(true);
    }
    else
    {
      rightFilter(false);
    }

    // Serial.print("\t\t\t");
    // Serial.print(right_count_flag);
    if (right_count_flag >= 5)
    {
      // Serial.print("\tRight");
      right_is_obstacle = true;
    }
    else
    {
      right_is_obstacle = false;
    }
    // Serial.println();

    right_count = 0;
    right_count_time = millis();
  }
}

// [RÔLE] obstacleAvoidanceMode() : mode évitement (touche '2'), appelé par
// functionMode(). Avance, tourne (toujours du même côté grâce à turn_count) ou recule.
void obstacleAvoidanceMode()
{
  unsigned int super_min = 3;
  unsigned int distance_min = 10;
  unsigned int distance_max = 45;
  unsigned int super_max = 400;

  if (left_is_obstacle && right_is_obstacle)
  {
    if (distance_value >= distance_min && distance_max <= distance_max)  // [BUG B1] distance_max <= distance_max est toujours vrai ; voulu : distance_value <= distance_max
    {
      if (turn_count >= 0)
      {
        motion_mode = TURNRIGHT;
        rgb.flashYellowColorRight();
        turn_count++;
      }
      else
      {
        motion_mode = TURNLEFT;
        rgb.flashYellowColorLeft();
        turn_count--;
      }
    }
    else
    {
      motion_mode = BACKWARD;
      rgb.flashYellowColorback();
    }
  }
  else if (left_is_obstacle && !right_is_obstacle)
  {
    motion_mode = TURNRIGHT;
    rgb.flashYellowColorRight();
    turn_count++;
  }
  else if (!left_is_obstacle && right_is_obstacle)
  {
    motion_mode = TURNLEFT;
    rgb.flashYellowColorLeft();
    turn_count--;
  }
  else
  {
    switch (obstacle_avoidance_flag)
    {
    case 0:
      if (distance_value < distance_max || distance_value > super_max)
      {
        obstacle_avoidance_flag = 1;
        motion_mode = STANDBY;
        rgb.brightYellowColor();
      }
      else
      {
        motion_mode = FORWARD;
        rgb.flashYellowColorFront();
      }
      break;
    case 1:
      if (distance_value >= distance_max && distance_value <= super_max)
      {
        obstacle_avoidance_flag = 0;
        motion_mode = FORWARD;
        rgb.flashYellowColorFront();
      }
      else if (distance_value >= super_min && distance_value <= distance_min)
      {
        motion_mode = BACKWARD;
        rgb.flashYellowColorback();
      }
      else
      {
        if (turn_count >= 0)
        {
          motion_mode = TURNRIGHT;
          rgb.flashYellowColorRight();
          turn_count++;
        }
        else
        {
          motion_mode = TURNLEFT;
          rgb.flashYellowColorLeft();
          turn_count--;
        }
      }
      break;
    default:
      break;
    }
  }
}

// [RÔLE] followMode() : mode suivi (touche '1'), appelé par functionMode().
// Attend 500 ms, puis avance vers la main vue par l'ultrason ou tourne vers l'IR.
// [AUDIT-DUPLICATION] quasi identique à followMode2() : seules diffèrent
// distance_min (3 contre 5) et 2 lignes FORWARD/BACKWARD
// -> followMode(minCm, mouvementApproche).
// [AUDIT-VALEUR] 500 -> FOLLOW_ARM_MS
void followMode()
{
  unsigned int distance_min = 3;
  unsigned int distance_max = 35;

  switch (follow_flag)
  {
  case 0:
    if (millis() - follow_prev_time < 500)
    {
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    else if (millis() - follow_prev_time >= 500)
    {
      if (left_is_obstacle || right_is_obstacle)
      {
        follow_flag = 1;
      }
      else
      {
        if (distance_value > distance_min && distance_value < distance_max)
        {
          follow_flag = 2;
        }
        else
        {
          follow_prev_time = millis();
        }
      }
    }
    break;
  case 1:
    if (left_is_obstacle && !right_is_obstacle)
    {
      rgb.flashGreenColorLeft();
      motion_mode = TURNLEFT;
    }
    else if (!left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorRight();
      motion_mode = TURNRIGHT;
    }
    else if (left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorFront();
      motion_mode = FORWARD;  // différence avec followMode2 : FORWARD ici
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  case 2:
    if (distance_value > distance_min && distance_value < distance_max)
    {
      rgb.flashGreenColorFront();
      motion_mode = FORWARD;  // différence avec followMode2 : FORWARD ici
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  default:
    break;
  }
}

// [RÔLE] followMode2() : mode fuite (touche '0') : recule devant la main.
// [AUDIT-DUPLICATION] copie de followMode(), voir ci-dessus.
void followMode2()
{
  unsigned int distance_min = 5;
  unsigned int distance_max = 35;

  switch (follow_flag)
  {
  case 0:
    if (millis() - follow_prev_time < 500)
    {
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    else if (millis() - follow_prev_time >= 500)
    {
      if (left_is_obstacle || right_is_obstacle)
      {
        follow_flag = 1;
      }
      else
      {
        if (distance_value > distance_min && distance_value < distance_max)
        {
          follow_flag = 2;
        }
        else
        {
          follow_prev_time = millis();
        }
      }
    }
    break;
  case 1:
    if (left_is_obstacle && !right_is_obstacle)
    {
      rgb.flashGreenColorLeft();
      motion_mode = TURNLEFT;
    }
    else if (!left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorRight();
      motion_mode = TURNRIGHT;
    }
    else if (left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorFront();
      motion_mode = BACKWARD;  // seule vraie différence avec followMode : BACKWARD
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  case 2:
    if (distance_value > distance_min && distance_value < distance_max)
    {
      rgb.flashGreenColorFront();
      motion_mode = BACKWARD;  // seule vraie différence avec followMode : BACKWARD
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  default:
    break;
  }
}

// [RÔLE] measureDistance() : ISR de l'écho ultrason. Front montant : démarre le
// chrono ; front descendant : calcule distance_value en cm.
// [RISQUE] distance_value (double, 4 octets) écrite ici et lue par loop() sans protection.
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
    distance_value = (micros() - measure_prev_time) * 0.017; //340.29 m/s / 2 -> (340.29*100 cm) /(1000*1000 us) / 2 = 0.0170145  // [AUDIT-VALEUR] 0.017 -> US_TO_CM
    measure_flag = 2;
  }
}

// [RÔLE] getDistance() : toutes les 50 ms, envoie l'impulsion TRIG de 10 µs. Appelée par loop().
void getDistance()
{
  if (millis() - get_distance_prev_time > 50)  // [AUDIT-VALEUR] 50 -> ULTRASONIC_PERIOD_MS
  {
    get_distance_prev_time = millis();
    measure_flag = 0;
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, RISING);
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);  // [AUDIT-VALEUR] 10 -> TRIG_PULSE_US
    digitalWrite(TRIG_PIN, LOW);
  }
}
