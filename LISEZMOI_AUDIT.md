# Tumbller : version commentée pour l'audit

Ce dossier contient le code Elegoo d'origine, auquel on a **seulement ajouté des commentaires** (210 au total). Aucune ligne de code n'a été modifiée. On l'a vérifié en retirant les commentaires des deux versions : le code restant est identique, fichier par fichier. Le dossier s'ouvre et se compile comme l'original, avec la même condition : la bibliothèque Adafruit NeoPixel doit être installée, car `Adafruit_NeoPixel.cpp` ne fait pas partie du zip d'origine.

## Étiquettes à rechercher (Ctrl+F)

| Étiquette | Signification |
| --- | --- |
| `[RÔLE]` | Ce que fait la fonction, qui l'appelle et à quelle fréquence |
| `[ISR 5 ms]` | Tout ce qui concerne l'interruption d'équilibre |
| `[AUDIT-INUTILE]` | Fonction, variable ou branche jamais utilisée |
| `[AUDIT-VALEUR]` | Nombre écrit en dur, avec le nom proposé |
| `[AUDIT-DUPLICATION]` | Code répété, avec la factorisation proposée |
| `[BUG Bx]` | Défaut de comportement (liste ci-dessous) |
| `[RISQUE]` | Fonctionne aujourd'hui, mais fragile (concurrence entre l'ISR et loop()) |
| `[À VÉRIFIER]` | Comportement peut-être voulu, à confirmer |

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

## Ordre conseillé pour modifier

1. Compile l'original et mesure la durée de l'ISR (une broche passée à HIGH puis à LOW, observée à l'oscilloscope).
2. Supprime le code `[AUDIT-INUTILE]` et nomme les `[AUDIT-VALEUR]` qui ne concernent pas l'équilibre.
3. Corrige B1, B3, B5 et B6 : ils sont hors de l'ISR.
4. Factorise les `[AUDIT-DUPLICATION]` qui sont hors de l'ISR.
5. Traite les `[RISQUE]` : ajoute `volatile` et protège les lectures par `noInterrupts()`.
6. Passe ensuite à l'ISR elle-même (constantes, duplications, B4, B2), en tenant le robot pendant les tests.
7. Termine par la calibration du gyroscope et les gains PID, en changeant un seul paramètre à la fois.
