# ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial
ELEGOO TumbllerV1.1 Self-Balancing Car Tutorial

Fork de [elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial](https://github.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial).
Le dossier `Tumbller/` contient le programme ELEGOO du 2024-03-01, avec les corrections ci-dessous.

> Le programme compile pour Arduino Uno, mais ces modifications n'ont pas encore été testées sur le robot.
> Pour le premier essai, tenez le robot et soyez prêt à couper l'alimentation.

## Corrections

- **Batterie faible** : la coupure des moteurs tient réellement. Avant, `carStop()` réactivait le pilote moteur 5 ms plus tard. Elle demande maintenant 3 mesures sous 7,0 V (environ 3 s) et se lève au-dessus de 7,8 V. La tension est aussi surveillée pendant les effets lumineux.
- **Capteur MPU6050** : les moteurs s'arrêtent après 5 lectures ratées de suite, et un bus I2C bloqué ne fige plus le programme.
- **Gyroscope** : le décalage est mesuré à l'allumage au lieu d'être fixé à 128,1. Si le robot bouge pendant la mesure, les valeurs d'origine sont conservées.
- **Rotation** : la vitesse n'est plus arrondie au degré par seconde.
- **Encodeurs, angle, distance, infrarouge** : les valeurs partagées avec les interruptions sont lues sans risque de corruption ni d'impulsion perdue.
- **Démarrage automatique** : il ne dépend plus d'un test à la milliseconde exacte.
- **LED** : les effets blancs s'affichent (ces LED n'ont pas de canal blanc), et rouge et vert ne sont plus inversés dans le fondu arc-en-ciel.
- **RAM** : environ 500 octets libérés.

Les réglages PID sont inchangés.

## Installation

1. Ouvrir `Tumbller/Tumbller.ino` dans l'IDE Arduino. Les bibliothèques sont incluses.
2. Choisir la carte **Arduino Uno** et le bon port.
3. Débrancher le module Bluetooth si le téléversement échoue : il partage le port série.
4. Téléverser, puis laisser le robot immobile une seconde à l'allumage.
