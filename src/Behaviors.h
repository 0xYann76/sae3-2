#ifndef BEHAVIORS_H
#define BEHAVIORS_H

// État des modes autonomes, réinitialisé par les touches '1', '2' et '0'
extern char obstacle_avoidance_flag;
extern int follow_flag;
extern unsigned long follow_prev_time;

// Exécute le comportement autonome actif (évitement d'obstacles, suivi ou fuite)
// selon function_mode.
void functionMode();

// Mode évitement d'obstacles : avance, tourne ou recule selon les capteurs IR et la distance ultrason.
void obstacleAvoidanceMode();

// Mode suivi : avance vers la main détectée devant, ou tourne vers le côté où l'IR la détecte.
void followMode();

// Mode fuite : recule devant la main détectée devant, ou tourne vers le côté où l'IR la détecte.
void followMode2();

#endif
