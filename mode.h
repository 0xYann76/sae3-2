// [RÔLE] Les deux machines à états du robot : le comportement (function_mode) et le mouvement (motion_mode).
enum FUNCTION_MODE
{
  IDLE,  // aucun comportement autonome
  IRREMOTE,  // [AUDIT-INUTILE] jamais activé
  OBSTACLE,  // évitement d'obstacles (touche '2')
  FOLLOW,  // suivi de la main (touche '1')
  BLUETOOTH,  // pilotage par l'application
  FOLLOW2,  // fuite devant la main (touche '0')
} function_mode = IDLE;

enum MOTION_MODE
{
  STANDBY,  // debout immobile
  FORWARD,
  BACKWARD,
  TURNLEFT,
  TURNRIGHT,
  STOP,  // moteurs coupés (tombé, couché, batterie faible)
  START,  // relevage en cours (2 s)
} motion_mode = START;  // [RISQUE] écrite par loop() ET par l'ISR 5 ms : devrait être volatile
