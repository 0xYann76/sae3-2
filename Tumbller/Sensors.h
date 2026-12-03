#ifndef SENSORS_H
#define SENSORS_H

// Sélectionne la référence analogique interne de 1,1 V pour mesurer la batterie.
void voltageInit();

// Mesure la tension de la batterie toutes les secondes : fait clignoter les LED
// en rouge si elle est faible, et arrête le robot sous 7,0 V.
void voltageMeasure();

#endif
