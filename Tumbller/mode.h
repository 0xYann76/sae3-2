#ifndef MODE_H
#define MODE_H

enum MOTION_MODE
{
  STANDBY,    // debout, en équilibre
  STOP,       // moteurs coupés (tombé, batterie faible)
  START,      // démarrage / redressement : 2 s à pleine puissance, sans détection de chute
};

extern volatile MOTION_MODE motion_mode;  // écrit aussi par l'interruption d'équilibre

#endif
