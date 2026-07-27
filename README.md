# controler-arm-3-axis 
## Contrôleur de Bras Manipulateur 3 Axes (STM32)

Ce projet implémente l'unité de commande principale du bras robotisé. Il calcule la trajectoire, génère les signaux PWM de commande et gère la sécurité du système via une superloop déterministe.

## Fonctionnalités principales
* **Génération PWM :** Pilote les servomoteurs des 3 axes via `TIM3` (Canaux 1, 2 et 3).
* **Cinématique Inverse :** Convertit les coordonnées cartésiennes $(X, Y, Z)$ reçues en consignes d'angles pour les servomoteurs.
* **Machine à États (Superloop ~20 ms) :**
  1. `ETAT_LECTURE` : Réception SPI des positions réelles mesurées par le simulateur.
  2. `ETAT_DEPLACEMENT` : Calcul et envoi des consignes PWM jusqu'à l'atteinte de la cible.
  3. `ETAT_ATTENTE_PREHENSION` : Validation de la saisie via la lecture ADC du capteur de force.
  4. `ETAT_RETOUR` : Repli du bras à la position initiale de sécurité.
* **Gestion des Erreurs :** Modes `FAIL_SAFE` (mise en sécurité immédiate au centre), `MODE_ERROR` et `FAIL_OPERATIONNEL`.

## Connexions Matérielles
* **Sorties PWM :** Broches de commande `TIM3_CH1`, `TIM3_CH2`, `TIM3_CH3`.
* **Bus SPI :** Communication avec le simulateur (`SPI1`).
* **Entrée ADC :** Lecture analogique du niveau de force (`ADC1`).
