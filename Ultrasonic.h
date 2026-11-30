#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <Arduino.h>

// État des modes autonomes, réinitialisé par les touches '1', '2' et '0'
extern char obstacle_avoidance_flag;
extern int follow_flag;
extern unsigned long follow_prev_time;

// Configure les broches de l'ultrason et de l'infrarouge, et les interruptions des récepteurs IR.
void ultrasonicInit();

// Déclenche une mesure ultrason toutes les 50 ms (impulsion sur TRIG).
void getDistance();

// Émet les salves IR et décide, toutes les 50 ms, s'il y a un obstacle à gauche et à droite.
void checkObstacle();

// Mode évitement d'obstacles : avance, tourne ou recule selon les capteurs IR et la distance ultrason.
void obstacleAvoidanceMode();

// Mode suivi : avance vers la main détectée devant, ou tourne vers le côté où l'IR la détecte.
void followMode();

// Mode fuite : recule devant la main détectée devant, ou tourne vers le côté où l'IR la détecte.
void followMode2();

#endif
