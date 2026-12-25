# ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial
ELEGOO TumbllerV1.1 Self-Balancing Car Tutorial

Fork de [elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial](https://github.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial).
Le dossier `Tumbller/` contient le programme ELEGOO du 2024-03-01, avec les corrections ci-dessous.

> Programme testé sur un Tumbller V1.1 (carte de type Arduino Nano, ATmega328P).
> Pour le premier essai, tenez le robot et soyez prêt à couper l'alimentation.

## Corrections

- **Batterie faible** : la coupure des moteurs tient réellement. Avant, `carStop()` réactivait le pilote moteur 5 ms plus tard. Elle demande maintenant 3 mesures sous 7,0 V (environ 3 s) et se lève au-dessus de 7,8 V.
- **Capteur MPU6050** : les moteurs s'arrêtent après 5 lectures ratées de suite, et un bus I2C bloqué ne fige plus le programme.
- **Gyroscope** : le décalage est mesuré à l'allumage au lieu d'être fixé à 128,1. Si le robot bouge pendant la mesure, les valeurs d'origine sont conservées.
- **Rotation** : la vitesse n'est plus arrondie au degré par seconde.
- **Encodeurs, angle, distance, infrarouge** : les valeurs partagées avec les interruptions sont lues sans risque de corruption ni d'impulsion perdue.
- **Démarrage automatique** : il ne dépend plus d'un test à la milliseconde exacte.
- **RAM** : environ 500 octets libérés.

### Équilibre et sécurité

- **Angle de départ** : il est mesuré à l'allumage au lieu de partir de 0°.
- **Vibrations** : le filtre interne du MPU6050 est activé (98 Hz) et le bus I2C passe à 400 kHz.
- **Redémarrage** : après une chute, le robot doit être tenu à moins de 15° de la verticale pendant 0,3 s. Il repart sans garder les anciennes valeurs de vitesse.
- **Arrêt de sécurité** : les modes automatiques ne peuvent plus l'annuler.
- **Robot soulevé ou bloqué** : les moteurs se coupent après 1 s à pleine puissance, avec 3 s de pause.
- **USB seul** : les moteurs restent coupés quand la batterie est absente ou éteinte (moins de 5,5 V), dès l'allumage. Sur cette carte, le 5 V de l'USB remonte sinon jusqu'aux moteurs.
- **Modes** : un nouveau mode ne garde plus la vitesse du précédent.
- **Commandes 4 (se coucher) et 5 (se relever)** : elles sont ignorées si le robot est déjà couché ou déjà en équilibre.
- **Chien de garde** : la carte redémarre si la boucle d'équilibre s'arrête plus de 250 ms.

- **Poussée contre un obstacle** : la régulation de vitesse ne peut plus demander qu'environ 8° d'inclinaison, et l'équilibre passe avant la rotation quand les moteurs sont presque au maximum.
- **Commandes Bluetooth** : le robot arrête d'avancer ou de tourner 3 s après le dernier caractère reçu, par exemple si la liaison est coupée. Ce délai n'a pas encore été vérifié avec l'application du téléphone.
- **Cap à l'arrêt** : en équilibre sur place, le robot garde sa direction. Si on le tourne à la main, il garde la nouvelle.
- **Mémoire de chute** : après un arrêt de sécurité, il renvoie ses 3 dernières secondes et la raison de l'arrêt sur la console.

Les réglages PID sont inchangés.

## Modes

Les modes « Suivi » et « Lumières » d'ELEGOO ont été retirés, et « Distance constante » remplace le suivi inversé. « Exploration » remplace l'évitement d'obstacles.
Ses réglages (distance, vitesse maximale, douceur) sont les constantes `HOLD_...` de `KeepDistance.h`, ceux de l'exploration sont dans `Explore.h` et ceux du gardien dans `Guard.h`.

> En exploration, le robot ne voit ni le bord d'une table, ni un escalier, ni ce qui est derrière lui. Utilisez-le au sol.
> Il peut encore tomber, par exemple si une roue accroche un obstacle : restez à proximité. Un essai de 21 minutes s'est terminé sans chute. Pendant la mise au point, le robot est tombé deux fois ; la cause de l'une de ces chutes reste inconnue.
> Le code a été nettoyé depuis cet essai, sans changer les réglages. Exploration et gardien ont été réessayés brièvement ; la distance constante n'a pas encore été réessayée en entier.

| Appuis sur le bouton | Touche Bluetooth | Mode |
|---|---|---|
| 1 | `2` | Exploration : se promène, contourne les obstacles en roulant et préfère les endroits peu visités |
| 2 | `0` | Distance constante : reste à environ 20 cm de la main et se tourne vers elle |
| 3 | `3` | Gardien : reste sur place, apprend ce qui l'entoure et donne l'alerte en rouge si quelque chose approche |
| 4 | `s` | Équilibre sur place |
| – | `f` `b` `l` `i` | Avancer, reculer, gauche, droite |

### Mode gardien

1. **Avant bleu clignotant** : il apprend ce qui l'entoure. Restez hors de sa vue pendant 7 s.
2. **Bleu fixe** : il surveille devant lui jusqu'à environ 1,25 m, et à environ 30 cm à l'avant gauche et droit.
3. **Rouge clignotant** : quelque chose approche. Il se tourne vers l'intrus si les infrarouges le voient, puis reprend sa direction et réapprend.

Il ne voit ni derrière lui ni sur les côtés, et ne remplace pas une alarme.

### Capteurs utilisés par l'exploration

- **Ultrason** : distance devant, et vitesse d'approche pour freiner à l'avance.
- **Infrarouges** : côté bloqué, et centrage dans un passage étroit.
- **Gyroscope** : lignes droites, angle des pivots et pivot bloqué.
- **Encodeurs** : robot coincé, et carte de 16 x 16 cases des endroits visités.
- **Batterie** : vitesse réduite sous 7,4 V.
- **Angle et vitesse des roues** : choc ou appui contre un obstacle que les autres capteurs ne voient pas. Le robot recule alors lentement et s'arrête avant de tourner.

Si l'ultrason et les infrarouges ne voient rien, il insiste jusqu'à 1,2 s avant de reculer, pour pouvoir monter sur un tapis. Un tapis épais peut rester infranchissable.

## Console de diagnostic

Le robot envoie son état 10 fois par seconde à 9600 bauds, par l'USB et par le Bluetooth (BLE, service `FFE0`, notifications sur `FFE1`). Le format des lignes est décrit en tête de `Tumbller/Telemetry.h`.

## Installation

1. Ouvrir `Tumbller/Tumbller.ino` dans l'IDE Arduino. Les bibliothèques sont incluses.
2. Choisir la carte **Arduino Nano**, processeur **ATmega328P**, et le bon port. Ne pas choisir « Arduino Uno », même si le téléversement fonctionne.
3. Débrancher le module Bluetooth si le téléversement échoue : il partage le port série.
4. Le programme doit rester **sous 30 720 octets**, la limite du Nano. Compilé pour un Uno, il peut dépasser cette taille : la carte ne démarre alors plus et refuse les téléversements par l'USB. Il faut un programmateur ISP pour la réparer, avec la carte sortie de son support.
5. Téléverser, puis laisser le robot immobile une seconde à l'allumage.
