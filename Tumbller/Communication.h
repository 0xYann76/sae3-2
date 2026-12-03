#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>

// Configure le bouton MODE et son interruption.
void keyInit();

// Renvoie true une seule fois par appui sur le bouton MODE (anti-rebond de 500 ms).
bool buttonPressed();

// Envoie l'angle d'inclinaison sur le port série (module Bluetooth) toutes les 100 ms.
void sendTelemetry();

#endif
