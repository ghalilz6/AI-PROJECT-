# 🤖 Robot E.T – Ramasseur de palets

Robot LEGO Mindstorms EV3 programmé en Java avec leJOS, réalisé dans le cadre du projet d'intelligence artificielle. Ce dépôt contient le code utilisé en compétition.

## 🎯 Objectif

Programmer un robot autonome qui trouve les palets sur le terrain, les saisit avec sa pince et les dépose dans l'en-but adverse, le plus vite possible.

## 👥 Équipe

- Denis Orhan
- Marin Gaspard
- Ghali Lazraq
- Hugo Benzi-Jon

## ✨ Ce que fait le robot

- Marque le premier palet en quelques secondes dès le départ
- Repère les palets avec le capteur à ultrasons
- Saisit les palets avec sa pince (capteur tactile)
- Reconnaît les lignes du terrain avec le capteur de couleur
- Revient vers le but grâce à l'odométrie des roues

## 📁 Organisation du code

```
src/                      code du robot
├── Match.java            programme de compétition (main)
├── Fonctionnalite.java   actions de jeu : chercher, saisir, déposer, se recaler
├── Moteur.java           déplacements, cap et pinces
└── Capteur.java          ultrason, couleur et tactile
test/                     programmes de test
├── TestET.java           menu de tests sur la brique
├── OuvrirPinces.java     réglage des pinces
└── FermerPinces.java
docs/                     documents du projet
├── cahier des charges IA.pdf
├── Plan_de_developpement.pdf
├── Plan_de_tests_final.pdf
└── Rapport_final.pdf
```
## 🔌 Branchements

| Moteurs | Port | Capteurs | Port |
|---|---|---|---|
| Roue droite | A | Tactile | S2 |
| Roue gauche | B | Couleur | S3 |
| Pinces | D | Ultrason | S4 |

## 🚀 Lancement

1. Installer Eclipse avec le plugin leJOS EV3, créer un projet leJOS EV3 et y copier `src` et `test`.
2. Une fois par table : lancer `TestET` → « Calibrer couleur ».
3. Placer le robot sur la ligne blanche de notre camp, face au but adverse, pinces fermées.
4. Lancer `Match` : **Run As > LeJOS EV3 Program**.

## 📄 Documents

La stratégie, les choix techniques et les tests sont détaillés dans le dossier [`docs`](docs) :

- [Cahier des charges](<docs/cahier des charges IA.pdf>)
- [Plan de développement](docs/Plan_de_developpement.pdf)
- [Plan de tests](docs/Plan_de_tests_final.pdf)
- [Rapport final](docs/Rapport_final.pdf)
