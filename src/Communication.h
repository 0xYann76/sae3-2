#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>

extern char key_value;                  // commande en attente ('\0' = aucune)
extern volatile char key_flag;          // dernière commande traitée (lue par l'interruption d'équilibre)
extern unsigned long start_prev_time;   // début de l'état START ou STOP en cours

// Configure le bouton MODE et son interruption.
void keyInit();

// Si le bouton MODE a changé de mode, place la commande correspondante dans key_value.
bool getKeyValue();

// Lit un caractère reçu sur le port série (module Bluetooth) et le place dans key_value.
// Renvoie true si c'est une commande connue.
bool getBluetoothData();

// Exécute la commande reçue du bouton MODE ou du Bluetooth (key_value) :
// mouvement, choix du mode, LED, coucher ou relever le robot.
void keyEventHandle();

#endif
