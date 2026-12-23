# MecaSim

Une application Python pour assembler des pièces STEP avec des liaisons mécaniques normalisées, analyser le mécanisme (mobilité et hyperstatisme), animer le mouvement et calculer la cinématique, la statique et la dynamique.

## Installation (Windows)

1. Installez **Python 3.12** depuis python.org (les versions 3.10 à 3.13 fonctionnent aussi). Pendant l'installation, cochez *Add python.exe to PATH*.
2. Décompressez le dossier `mecasim`, puis double-cliquez sur **`installer.bat`**. Le script crée un environnement `.venv` et installe les dépendances. Comptez quelques minutes : le paquet OpenCASCADE pèse environ 200 Mo.
3. Double-cliquez sur **`lancer.bat`**.

Pour tester rapidement : **Fichier ▸ Ouvrir un projet ▸ `exemples/bielle_manivelle.mecasim`**, puis appuyez sur F6 (analyse) et F9 (calcul). Le second exemple, `bielle_manivelle_dynamique.mecasim`, illustre la dynamique directe.

Le fichier principal est **`lancer_mecasim.py`**. Pour lancer MecaSim depuis le Bureau, double-cliquez une fois sur **`creer_raccourci_bureau.bat`** : il crée un raccourci MecaSim avec l'icône de l'application.

## Exemple : barrière de passage à niveau

Le projet `exemples/barriere.mecasim` modélise une barrière de passage à niveau. Les pièces existent sous forme d'assemblage (`barriere.step`) et de fichiers séparés (`barriere_support.step`, `barriere_lisse.step`, `barriere_contrepoids.step`). L'axe de rotation est horizontal, selon y, à 1 m du sol.

| Pièce | Caractéristiques |
|---|---|
| Support (bâti) | semelle, fût, tête de palier avec l'axe, repose-lisse |
| Lisse | barre homogène de 5 m ; masse volumique 800 kg/m³, soit m = 24 kg ; CdG à 2,5 m de l'axe ; J/axe = 200,0 kg·m² |
| Contrepoids | bras et bloc ; m = 60 kg ; CdG exactement à 1 m de l'axe, de l'autre côté ; inertie propre J_G = 3,04 kg·m², soit J/axe = 63,04 kg·m² au lieu de 60 pour une masse ponctuelle |

Le projet contient un pivot support/lisse motorisé et un encastrement lisse/contrepoids. Le moteur suit un trapèze : 0,5 s d'accélération, 2,5 s à 30 °/s, 0,5 s de décélération, soit une ouverture de 90°.

Résultats attendus :
- **Statique :** la barrière est équilibrée (24 × 2,5 = 60 × 1), donc le couple quasi-statique est nul.
- **Dynamique :** le couple vaut ±(200 + 63,04) × 60 π/180 = ±275,5 N·m pendant les phases d'accélération et de décélération, et 0 pendant le palier.
- **Pivot :** l'effort transmis vaut 84 × 9,81 = 824 N.

Pour installer à la main : `pip install -r requirements.txt` puis `python -m mecasim`.

## Créer un exécutable Windows (MecaSim.exe)

1. Installez MecaSim normalement avec `installer.bat`.
2. Double-cliquez sur **`compiler_exe.bat`**. La compilation dure 5 à 15 minutes.
3. Le résultat se trouve dans **`dist\MecaSim\`** : `MecaSim.exe`, ses bibliothèques et le dossier `exemples`. Pour distribuer l'application, zippez ce dossier. Les postes élèves n'ont alors besoin ni de Python ni d'aucune installation.
4. Pour vérifier un poste, lancez `MecaSim.exe --autotest`. Le fichier `mecasim_autotest.txt` doit se terminer par « RÉSULTAT : OK ».

Le dossier pèse environ 1 Go, car l'application embarque OpenCASCADE, VTK et Qt. La version dossier démarre en quelques secondes. Un exécutable unique est possible avec `python build_exe.py --onefile`, mais il se décompresse à chaque lancement, ce qui prend 30 s à 1 min. Pour utiliser auto-py-to-exe, `python build_exe.py --config` crée la configuration à importer. En cas d'erreur au démarrage de l'exécutable, le message s'affiche et il est copié dans `mecasim_erreur.txt`.

## Utilisation

| Étape | Action |
|---|---|
| Import | **Fichier ▸ Importer STEP** : importe un assemblage (une pièce par composant, avec noms et couleurs) ou plusieurs fichiers. La première pièce devient le bâti. |
| Bâti | Pour changer le bâti, faites un clic droit sur une pièce dans l'arbre, puis **Déclarer fixe**. Un double-clic ouvre les propriétés (masse volumique, couleur, masse, inertie). |
| Déplacer | **Ctrl+D** (ou clic droit ▸ Déplacer) : cliquez-glissez une pièce pour la translater dans le plan de l'écran, Maj + glisser pour la tourner, Ctrl + glisser pour la tourner autour de l'axe de visée. Des boutons permettent aussi des pas réglables selon X, Y, Z. |
| Liaison | **Ctrl+L** : choisissez le type de liaison, puis cliquez une face ou une arête sur chaque pièce (l'entité 1 s'affiche en rouge, l'entité 2 en bleu). Une arête circulaire donne un axe et un centre, une arête droite donne une direction. |
| Moteur | Dans le panneau de la liaison, cochez **Motoriser**, puis choisissez un mouvement imposé ou un effort imposé et une loi : vitesse constante, sinusoïde, expression f(t), **trapèze** ou **profil dessiné**. Le bouton **Aperçu de la loi** trace la position, la vitesse et l'accélération. |
| Trapèze | Deux modes de saisie équivalents. **Vitesse de palier et durées** : durée d'accélération, vitesse de palier, durée du palier, durée de décélération. **Déplacement et durée totale** : déplacement, durée totale, durées d'accélération et de décélération. On peut passer d'un mode à l'autre sans changer le trapèze. Options : instant de début, pause, aller-retour, répétition en cycle. Les grandeurs déduites (déplacement ou vitesse, accélérations) sont affichées. |
| Profil dessiné | **Dessiner le profil…** ouvre un éditeur : un clic ajoute un point, on le glisse pour le déplacer, un clic droit le supprime. Les points peuvent aussi être saisis dans un tableau, avec un magnétisme sur une grille. En mouvement imposé, le profil est celui de la vitesse et la position correspondante s'affiche en dessous. En effort imposé, le profil est celui de l'effort. |
| Analyse | **F6** affiche Ic, Ec, Is, Es, γ, la mobilité m et l'hyperstatisme h (calculé à partir du rang réel des équations). |
| Assembler | **F5** résout les équations de liaison. Utile avec l'option *Aligner les entités*. |
| Position de départ | Trois façons de choisir d'où part le mécanisme, toutes liaisons respectées. (1) **Calcul ▸ Positionner une liaison** (Ctrl+K) : saisissez par exemple 45° pour un pivot ; le mécanisme s'assemble autour de cette valeur. Si la valeur est inaccessible (fin de course, point mort), il s'arrête à la limite et l'indique. (2) Pendant une animation, placez le curseur à l'instant voulu et cliquez sur **Définir comme départ**, dans la barre du bas. (3) **Pièces ▸ Déplacer**, puis **Assembler**, puis **Calcul ▸ Définir la position affichée comme position de départ**. Dans les trois cas, la position devient la position initiale ; enregistrez le projet pour la conserver. |
| Loi relative | Option **Loi relative à la position de départ** d'un moteur en mouvement imposé, cochée par défaut pour les nouveaux moteurs. La loi (constante, trapèze, profil…) part de la position du mécanisme au début du calcul. Décochée, elle est comptée depuis la position où la liaison a été créée. Lors d'un changement de position de départ, MecaSim propose de passer les anciens moteurs en loi relative. |
| Motoréducteur | Dans le panneau d'une liaison motorisée en rotation, cochez **Motoréducteur**. Saisissez le rapport N = ω_moteur / ω_sortie, le rendement η et l'inertie du rotor Jm. La loi de mouvement peut être exprimée côté moteur (par exemple 1 500 tr/min) ou côté sortie. Les courbes donnent alors la vitesse, le couple et la puissance du moteur, ainsi que les pertes du réducteur. En effort imposé, on saisit le couple du moteur : MecaSim applique N·η en sortie et ramène l'inertie du rotor (η·Jm·N²) sur la liaison. |
| Engrenage / couplage | **Liaisons ▸ Engrenage / couplage entre deux liaisons** (Ctrl+G) lie le mouvement de deux liaisons existantes : q_sortie = k · q_entrée. Exemples : train d'engrenages (k = ±Z_entrée/Z_sortie, signe négatif pour un contact extérieur), poulies-courroie, pignon-crémaillère (k = π·m·Z en mm/tr), vis-écrou (k = pas). Le couplage est idéal, sans pertes ; l'effort transmis est disponible dans les courbes. |
| Frottement | Groupe **Frottement dans la liaison** des liaisons pivot, glissière, pivot glissant et hélicoïdale. En rotation : C = C0 + μ·r·N + f·ω (frottement sec constant, sec proportionnel à la charge radiale N calculée, visqueux). En translation : F = F0 + μ·N + f·v. Les courbes donnent le couple ou l'effort de frottement, la puissance dissipée et l'énergie dissipée cumulée. |
| Repère général | **Pièces ▸ Repère général** change l'ordre et le sens des axes, par exemple pour un STEP dont l'axe vertical est Y. Des cas courants sont proposés, et un repère indirect est refusé. Tout le modèle est tourné ; la pesanteur reste définie dans le nouveau repère. |
| Chargements | **Chargements ▸ Pesanteur** règle le vecteur g ou la désactive. **Effort extérieur** applique une force et un moment en un point cliqué, en composantes globales ou liées à la pièce, avec un facteur f(t) éventuel. **Ressort – amortisseur** relie deux points : k, longueur libre L0, amortissement c. |
| Points suivis | **Résultats ▸ Ajouter un point suivi** (Ctrl+P) : la trajectoire et le vecteur vitesse s'affichent en 3D. |
| Calcul | Choisissez le type de calcul (voir ci-dessous), puis **F9**. La barre du bas sert à l'animation. |
| Courbes | **F7** : cochez les grandeurs à tracer. Au survol, le point le plus proche de la courbe est repéré et ses valeurs x et y s'affichent. Un clic épingle ces valeurs sur le graphe ; le bouton « Effacer les valeurs épinglées » les retire. L'abscisse peut être le temps ou une autre grandeur (loi entrée-sortie). Un clic sur un graphe place l'animation à cet instant. Export CSV avec séparateur « ; » et virgule décimale, lisible directement par Excel. |
| Efforts | Le panneau **Résultats** donne, à l'instant affiché, l'effort et la puissance de chaque moteur, les torseurs des liaisons {X Y Z ; L M N} (action de la pièce 1 sur la pièce 2, au centre de la liaison, dans son repère) et les énergies. |

## Types de calcul

| Calcul | Données | Résultats |
|---|---|---|
| Cinématique + efforts quasi-statiques | mouvement imposé par les moteurs | positions, vitesses, accélérations ; efforts de liaison et couple moteur sans inertie (statique à chaque instant) |
| Cinématique + dynamique inverse | idem | idem, avec les effets d'inertie (masses et inerties issues du STEP et de la masse volumique) |
| Dynamique directe | efforts : pesanteur, efforts extérieurs, ressorts, moteurs en effort (un moteur en mouvement imposé reste possible) | mouvement, vitesses, accélérations, efforts de liaison, énergies |

Les vitesses et accélérations sont calculées exactement à partir des équations de liaison, sans dérivation numérique des positions. Les efforts résultent des équations de Newton-Euler écrites au centre de gravité de chaque pièce. En dynamique directe, l'intégration utilise Runge-Kutta d'ordre 4 avec projection sur les liaisons.

**Mécanisme hyperstatique.** Certaines composantes des efforts de liaison sont alors indéterminées. L'application le signale et affiche la solution de norme minimale. Pour obtenir des efforts uniques, utilisez un modèle isostatique, par exemple en remplaçant un pivot par une rotule ou une linéaire annulaire.

Les **11 liaisons normalisées** sont disponibles : pivot, glissière, pivot glissant, hélicoïdale, rotule, rotule à doigt, appui plan, linéaire annulaire, linéaire rectiligne, ponctuelle et encastrement.

**Repère de liaison.** Par défaut, il est construit sur la face 1 : axe d'un cylindre, normale d'un plan, centre d'une sphère. Pour une glissière, deux faces planes sécantes donnent l'axe à leur intersection. Les pièces gardent leur position, ce qui suppose un STEP déjà assemblé. Avec *Aligner les entités*, chaque pièce utilise sa propre face, et **Assembler** met la pièce 2 en position.

**Vue 3D.**
- Clic gauche glissé : rotation.
- Molette : zoom.
- Maj + glisser : translation.
- Clic simple : sélection d'une face.
- Touche T : pièces transparentes.
- Touches 0, 1, 3, 7 : vues prédéfinies.

## Organisation du code

```
mecasim/cad.py        import STEP (OCP/OpenCASCADE), maillage, entités des faces, masses
mecasim/model.py      pièces, liaisons (catalogue des équations), moteurs, projet .mecasim (JSON)
mecasim/joints.py     construction des repères de liaison à partir des faces cliquées
mecasim/solver.py     solveur multicorps (Newton-Raphson, rang, mobilité/hyperstatisme, animation)
mecasim/dynamics.py   vitesses, accélérations, statique, dynamique inverse et directe
mecasim/laws.py       lois de pilotage (trapèze, profil dessiné)
mecasim/results.py    post-traitement (grandeurs, torseurs, énergies), export CSV
mecasim/gui/          interface PySide6 + vue 3D PyVista
mecasim/resources/    icône de l'application (PNG, ICO)
tests/                tests sans interface, par comparaison avec des solutions analytiques
exemples/             assemblage STEP de démonstration et projet associé
```

## Validation

Les fichiers `tests/test_bielle_manivelle.py`, `tests/test_lots23.py`, `tests/test_reducteur_frottement.py` et `tests/test_position_depart.py` comparent les résultats à des solutions analytiques :

| Grandeur testée | Écart obtenu |
|---|---|
| Vitesse du piston (bielle-manivelle) | 10⁻¹² m/s |
| Accélération du piston | 4·10⁻⁹ m/s² |
| Couple moteur quasi-statique (théorème des travaux virtuels) | 10⁻¹³ N·m |
| Bilan de puissance P = dEc/dt | 0,1 % |
| Période d'un pendule pesant | 0,05 %, soit la correction d'amplitude attendue à 5° |
| Énergie mécanique du pendule | conservée à 10⁻¹³ J |
| Oscillateur masse-ressort | amplitude exacte |
| Motoréducteur (N = 100, η = 0,8, Jm = 10⁻³ kg·m²) : couple moteur | 3,548 N·m en accélération et −2,308 N·m en décélération, valeurs exactes |
| Frottement sec, proportionnel et visqueux : couple au palier | 27,296 N·m, valeur exacte |
| Pignon-crémaillère 40 mm/tr : course et couple | valeurs exactes |
| Barrière positionnée à 45° puis ouverture relative de 90° : 45° → 135°, couple inchangé | valeurs exactes |
| Course du piston du compresseur (limites détectées) | 6,6 mm vers le PMH et 73,2 mm vers le PMB, pour 6,7 et 73,3 mm attendus |
| Dynamique directe avec réducteur, inertie ramenée et frottement sec | 0,1 % |

## Limites

- Les contacts et les chocs ne sont pas modélisés. Le frottement sec est régularisé (tanh(ω/ε), ε = 10⁻³ rad/s) : une liaison « collée » glisse donc très lentement au lieu de rester parfaitement immobile.
- Les collisions entre pièces ne sont pas détectées.
- La dynamique directe est écrite en Python pur. Comptez de 5 à 20 s pour quelques centaines de pas sur un mécanisme de quelques pièces.

---
Application développée par Frédéric BOUDIE.
