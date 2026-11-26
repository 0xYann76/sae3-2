// [RÔLE] Command.h : lecture des commandes (bouton MODE et Bluetooth) dans key_value.
char key_value = '\0';  // dernière commande reçue, consommée par keyEventHandle()
char key_flag = '\0';  // [RISQUE] lue par l'ISR 5 ms (cas '4'), non volatile
char key_mode = 0;  // [RISQUE] écrite par l'ISR du bouton, non volatile
char prev_key_mode = 0;
unsigned long key_mode_time = 0;

// [RÔLE] keyValue() : ISR du bouton MODE (front descendant). Fait défiler key_mode de 0 à 4.
void keyValue()
{
  if (millis() - key_mode_time > 500)  // [AUDIT-VALEUR] 500 -> KEY_DEBOUNCE_MS (anti-rebond)
  {
    key_mode_time = millis();

    key_mode++;

    if (key_mode >= 5)  // [AUDIT-VALEUR] 5 -> KEY_MODE_COUNT
    {
      key_mode = 0;
    }
  }
}

// [RÔLE] getKeyValue() : si le bouton a changé key_mode, le convertit en commande.
// 0 -> 's'   1 -> '1' suivi   2 -> '2' évitement   3 -> '0' fuite   4 -> '3' LED
// Appelée par loop() et rgbDelay().
bool getKeyValue()
{
  if (prev_key_mode != key_mode)
  {
    prev_key_mode = key_mode;
    switch (key_mode)
    {
    case 0:
      key_value = 's';
      function_mode = IDLE;
      break;
    case 1:
      key_value = '1';
      break;
    case 2:
      key_value = '2';
      break;
    case 3:
      key_value = '0';
      break;
    case 4:
      key_value = '3';
      break;
    default:
      break;
    }
    return true;
  }
  return false;
}

// [RÔLE] keyInit() : bouton MODE en entrée + interruption. Appelée par setup().
void keyInit()
{
  pinMode(KEY_MODE, INPUT_PULLUP);
  attachPinChangeInterrupt(KEY_MODE, keyValue, FALLING);
}

// [RÔLE] getBluetoothData() : lit un caractère sur le port série (module Bluetooth)
// et le place dans key_value. Appelée par loop() et rgbDelay().
bool getBluetoothData()
{
  if (Serial.available())
  {
    char c = Serial.read();
    if (c != '\0' && c != '\n')
    {
      key_value = c;
      if (c == 'f' || c == 'b' || c == 'l' || c == 'i')
      {
        function_mode = BLUETOOTH;
      }
      if (c == 's')
      {
        function_mode = IDLE;
      }
      // [AUDIT-INUTILE] ce long test ne sert qu'à la valeur de retour, ignorée par loop()
      if (key_value == 'f' || key_value == 'b' || key_value == 'l' || key_value == 'i' || key_value == 's' ||
          key_value == '0' || key_value == '1' || key_value == '2' || key_value == '3' || key_value == '4' ||
          key_value == '5' || key_value == '6' || key_value == '7' || key_value == '8' || key_value == '9' ||
          key_value == '*' || key_value == '#')
      {
        return true;
      }
    }
  }
  return false;
}
