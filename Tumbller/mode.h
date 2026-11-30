#ifndef MODE_H
#define MODE_H

enum FUNCTION_MODE
{
  IDLE,
  OBSTACLE,
  FOLLOW,
  BLUETOOTH,
  FOLLOW2,
};

enum MOTION_MODE
{
  STANDBY,
  FORWARD,
  BACKWARD,
  TURNLEFT,
  TURNRIGHT,
  STOP,
  START,
};

extern FUNCTION_MODE function_mode;
extern volatile MOTION_MODE motion_mode;  // écrit aussi par l'interruption d'équilibre

#endif
