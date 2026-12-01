# Tumbller : robot auto-équilibré Elegoo (code épuré et réorganisé)
 
Version épurée et réorganisée en modules du programme du robot Elegoo Tumbller. Le comportement d'équilibre est identique au programme d'origine.

## Matériel et logiciels nécessaires
 
- Le robot Elegoo Tumbller (carte compatible Arduino Nano, ATmega328P).
- Un câble USB **de données** (certains câbles ne servent qu'à la charge).
- L'IDE Arduino, version 1.8 ou 2.x : <https://www.arduino.cc/en/software>.

## Installation
 
### 1. Récupérer le code
 
Avec Git :
 
```
git clone [[https://github.com/<utilisateur>/<depot>.git]](https://github.com/0xYann76/sae3-2.git)
 
Ou sur la page GitHub du dépôt : bouton vert **Code** → **Download ZIP**, puis décompresser.
 
**Important :** l'IDE Arduino exige que le fichier `Tumbller.ino` soit dans un dossier qui s'appelle exactement `Tumbller`. Le zip de GitHub se décompresse dans un dossier nommé par exemple `<depot>-main` : si `Tumbller.ino` se trouve directement dans ce dossier, renomme-le en `Tumbller`.
 
### 2. Installer la bibliothèque Adafruit NeoPixel
 
Dans l'IDE : **Outils** → **Gérer les bibliothèques**, rechercher `Adafruit NeoPixel`, puis installer celle publiée par **Adafruit**.
 
C'est la seule bibliothèque à installer :
- les autres (MsTimer2, I2Cdev, MPU6050, PinChangeInt) sont déjà dans le dossier `Tumbller` ;
- `Wire` est fournie avec l'IDE.
### 3. Ouvrir le projet
 
**Fichier** → **Ouvrir**, puis choisir `Tumbller/Tumbller.ino`. Tous les fichiers du projet s'ouvrent en onglets.
 
### 4. Choisir la carte et le port
 
1. Brancher le robot à l'ordinateur avec le câble USB.
2. **Outils** → **Type de carte** → **Arduino AVR Boards** → **Arduino Nano**.
3. **Outils** → **Processeur** → **ATmega328P**.
4. **Outils** → **Port** : choisir le port du robot (`COMx` sous Windows, `/dev/ttyUSB0` ou `/dev/ttyACM0` sous Linux, `/dev/cu.usbserial…` sous macOS).
### 5. Compiler
 
Cliquer sur **Vérifier** (✓).
 
Des avertissements (`warning`) venant de `I2Cdev.cpp` s'affichent. **Ils sont normaux** et n'empêchent pas la compilation. La compilation a réussi quand l'IDE affiche « Le croquis utilise … octets ».
 
### 6. Téléverser
 
Cliquer sur **Téléverser** (→). L'IDE affiche « Téléversement terminé » à la fin.
 
### 7. Premier essai
 
1. Débrancher le câble USB.
2. Poser le robot debout et le tenir légèrement.
3. Allumer le robot. Au bout de 4 secondes environ, il tient seul en équilibre.
Commandes :
- **Bouton MODE :** chaque appui passe au mode suivant (suivi de la main, évitement d'obstacles, fuite, animations LED, arrêt).
- **Application Bluetooth Elegoo :** pilotage du robot.


## AJOUTS
- Code commenté du fichier Tumbller.ino pour identifier le rôle de chaque fonction.
- Localisation de l'ISR de 5 ms dans le fichier Balance.cpp anciennement BalanceCar.h
- Epuration et refonte : code modulaire, dépouillé des fonctions inutiles, comportement d'équilibre strictement conservé.
- Réorganisation en modules (IMU, équilibre, moteurs, capteurs, communication).

## FUTURS AJOUTS
- Le robot, couché sur le dos, doit se mettre debout tout seul après un simple ordre, puis repasser en mode équilibre, sans intervention mécanique.
