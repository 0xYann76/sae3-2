#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

// Résultats des capteurs, lus par les modes autonomes
extern volatile double distance_value;  // distance ultrason (cm), écrite par interruption
extern bool left_is_obstacle;
extern bool right_is_obstacle;

// Configure les broches de l'ultrason et de l'infrarouge, et les interruptions des récepteurs IR.
void ultrasonicInit();

// Déclenche une mesure ultrason toutes les 50 ms (impulsion sur TRIG).
void getDistance();

// Émet les salves IR et décide, toutes les 50 ms, s'il y a un obstacle à gauche et à droite.
void checkObstacle();

// Sélectionne la référence analogique interne de 1,1 V pour mesurer la batterie.
void voltageInit();

// Mesure la tension de la batterie toutes les secondes : fait clignoter les LED
// en rouge si elle est faible, et arrête le robot sous 7,0 V.
void voltageMeasure();

#endif
