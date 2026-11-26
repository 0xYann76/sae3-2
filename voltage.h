int low_voltage_flag = 1;  // sert seulement à éteindre les LED au premier passage au-dessus de 7,8 V
unsigned long vol_measure_time = 0;
// [RÔLE] voltageInit() : référence analogique interne 1,1 V. Appelée par setup().
void voltageInit()
{
  analogReference(INTERNAL);
}
// [RÔLE] voltageMeasure() : mesure la batterie toutes les 1 s (appelée par loop()).
// < 7,8 V : LED rouge clignotante à l'arrêt ; < 7,0 V : STOP + driver coupé.
// [BUG B2] la coupure ne tient pas : carStop() (ISR) remet STBY à HIGH en 5 ms,
// et l'état STOP repasse en STANDBY si le robot est debout.
void voltageMeasure() //测量电压
{
  if (millis() - vol_measure_time > 1000) //每1000毫秒测量一次  // [AUDIT-VALEUR] 1000 -> BATTERY_PERIOD_MS
  {
    vol_measure_time = millis();
    double voltage = (analogRead(VOL_MEASURE_PIN) * 1.1 / 1024) * ((10 + 1.5) / 1.5); //读取电压值  // [AUDIT-VALEUR] 1.1 = ADC_VREF, 1024 = ADC_STEPS, 10 et 1.5 = pont diviseur 10 k / 1,5 k
    if (voltage > 7.8)                                                                //电池供电  // [AUDIT-VALEUR] 7.8 -> BATTERY_WARN_V
    {
      if (low_voltage_flag == 1)
      {
        rgb.lightOff();
        digitalWrite(STBY_PIN,HIGH);
      }
      low_voltage_flag = 0; //满电压标志
    }
    else
    {
      if (voltage < 7.0) //The battery is low in power and needs to be charged.  // [AUDIT-VALEUR] 7.0 -> BATTERY_CUTOFF_V
      {
        motion_mode = STOP;
        digitalWrite(STBY_PIN,LOW);  // [BUG B2] annulé par carStop()
      }
      //待机,停止,自动启动, 启动模式
      if (motion_mode == STANDBY || motion_mode == STOP || motion_mode == START)
      {
        rgb.flashRedColor();
      }
      low_voltage_flag = 1; //低电压标志
    }
  }
}
