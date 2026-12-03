#define LIBCALL_PINCHANGEINT
#include "PinChangeInt.h"
#include "Communication.h"
#include "Balance.h"
#include "Pins.h"

static volatile bool button_event = false;  // appui mémorisé par l'interruption
static unsigned long key_mode_time = 0;

// Interruption du bouton MODE : mémorise un appui, avec un anti-rebond de 500 ms.
void keyValue()
{
  if (millis() - key_mode_time > 500)
  {
    key_mode_time = millis();
    button_event = true;
  }
}

void keyInit()
{
  pinMode(KEY_MODE, INPUT_PULLUP);
  attachPinChangeInterrupt(KEY_MODE, keyValue, FALLING);
}

bool buttonPressed()
{
  noInterrupts();
  bool pressed = button_event;
  button_event = false;
  interrupts();
  return pressed;
}

void sendTelemetry()
{
  static unsigned long print_time;
  if (millis() - print_time > 100)
  {
    print_time = millis();
    Serial.println(kalmanfilter_angle);
  }
}
