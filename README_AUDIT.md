# Tumbller : version commentée pour l'audit

Ce dossier contient le code Elegoo d'origine, auquel on a **seulement ajouté des commentaires** (210 au total). Aucune ligne de code n'a été modifiée. On l'a vérifié en retirant les commentaires des deux versions : le code restant est identique, fichier par fichier. Le dossier s'ouvre et se compile comme l'original, avec la même condition : la bibliothèque Adafruit NeoPixel doit être installée, car `Adafruit_NeoPixel.cpp` ne fait pas partie du zip d'origine.

## Où est l'ISR de 5 ms

1. **Déclaration et démarrage** : `BalanceCar.h`, dans `carInitialize()`, sur la ligne `MsTimer2::set(5, balanceCar);`. Elle est repérée par un bandeau `>>>>`.
2. **Le code exécuté** : `balanceCar()` dans `BalanceCar.h`. Elle est repérée par un bandeau `####`, et ses 8 étapes sont numérotées dans le code.
3. **Le vecteur matériel** : `MsTimer2.cpp`, `ISR(TIMER2_OVF_vect)`. Le Timer2 déborde toutes les 1 ms, et `balanceCar()` est appelée une fois sur 5.

**Règle d'or :** le `5` de `MsTimer2::set` et `dt = 0.005` doivent toujours changer ensemble.

## Bugs relevés

| Bug | Où | Effet |
| --- | --- | --- |
| B1 | Ultrasonic.h, `obstacleAvoidanceMode()` | `distance_max <= distance_max` est toujours vrai |
| B2 | voltage.h + `carStop()` + état STOP | La coupure en cas de batterie faible ne tient pas |
| B3 | Tumbller.ino, fin de `loop()` | Auto-start sur `== 2000` : il peut être raté |
| B4 | KalmanFilter.cpp, `Gyro_z` | Division entière : la vitesse de rotation est arrondie au °/s |
| B5 | Tumbller.ino, touche '5' | Le `if` ne protège rien |
| B6 | Rgb.h, `red()` / `green()` | Octets inversés : couleurs fausses (cosmétique) |
