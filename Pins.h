#ifndef Pins_h
#define Pins_h

// [RÔLE] Affectation des broches de la carte. Les broches 3 et 11 sont sur le Timer2, réservé à l'ISR 5 ms : ne pas y utiliser analogWrite().
#define VOL_MEASURE_PIN A2  // mesure batterie (pont diviseur)
#define ECHO_PIN A3  // écho ultrason (interruption PinChangeInt)
#define TRIG_PIN 11  // trigger ultrason ; broche du Timer2 : digitalWrite seulement
#define RECV_PIN 9  // [AUDIT-INUTILE] jamais utilisée, et même broche que IR_SEND_PIN
#define NUMPIXELS 4  // nombre de LED
#define RGB_PIN 3  // LED ; broche du Timer2 (pas d'analogWrite)
#define AIN1 7  // sens moteur gauche
#define PWMA_LEFT 5  // PWM moteur gauche (Timer0)
#define BIN1 12  // sens moteur droit
#define PWMB_RIGHT 6  // PWM moteur droit (Timer0)
#define STBY_PIN 8  // activation du driver moteur
#define ENCODER_LEFT_A_PIN 2  // encodeur gauche, voie A (INT0)
#define ENCODER_RIGHT_A_PIN 4  // encodeur droit, voie A (PinChangeInt)
#define IR_SEND_PIN 9  // émetteur IR 38 kHz
#define LEFT_RECEIVE_PIN A0  // récepteur IR gauche
#define RIGHT_RECEIVE_PIN A1  // récepteur IR droit
#define KEY_MODE 10  // bouton MODE
#endif
