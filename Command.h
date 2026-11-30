#ifndef COMMAND_H
#define COMMAND_H

#include <Arduino.h>

extern char key_value;          // commande en attente ('\0' = aucune)
extern volatile char key_flag;  // dernière commande traitée (lue par l'interruption d'équilibre)

// Configure le bouton MODE et son interruption.
void keyInit();

// Si le bouton MODE a changé de mode, place la commande correspondante dans key_value.
bool getKeyValue();

// Lit un caractère reçu sur le port série (module Bluetooth) et le place dans key_value.
// Renvoie true si c'est une commande connue.
bool getBluetoothData();

#endif
