# ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial
ELEGOO TumbllerV1.1 Self-Balancing Car Tutorial

Fork de [elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial](https://github.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial).
Le dossier `Tumbller/` contient le programme ELEGOO du 2024-03-01, avec les corrections ci-dessous.

> Programme testé sur un Tumbller V1.1 (Arduino Uno).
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

### Équilibre et sécurité (pas encore testé sur le robot)

- **Angle de départ** : il est mesuré à l'allumage au lieu de partir de 0°.
- **Vibrations** : le filtre interne du MPU6050 est activé (98 Hz) et le bus I2C passe à 400 kHz.
- **Redémarrage** : après une chute, le robot doit être tenu à moins de 15° de la verticale pendant 0,3 s. Il repart sans garder les anciennes valeurs de vitesse.
- **Arrêt de sécurité** : les modes suivi et obstacle ne peuvent plus l'annuler.
- **Robot soulevé ou bloqué** : les moteurs se coupent après 1 s à pleine puissance, avec 3 s de pause.
- **USB seul** : les moteurs restent coupés quand la batterie est absente ou éteinte (moins de 5,5 V), dès l'allumage. Sur cette carte, le 5 V de l'USB remonte sinon jusqu'aux moteurs.
- **Modes** : le robot s'arrête sur place pendant les effets lumineux, et un nouveau mode ne garde plus la vitesse du précédent.
- **Commandes 4 (se coucher) et 5 (se relever)** : elles sont ignorées si le robot est déjà couché ou déjà en équilibre.
- **Chien de garde** : la carte redémarre si la boucle d'équilibre s'arrête plus de 250 ms.

Les réglages PID sont inchangés.

## Installation

1. Ouvrir `Tumbller/Tumbller.ino` dans l'IDE Arduino. Les bibliothèques sont incluses.
2. Choisir la carte **Arduino Uno** et le bon port.
3. Débrancher le module Bluetooth si le téléversement échoue : il partage le port série.
4. Téléverser, puis laisser le robot immobile une seconde à l'allumage.
