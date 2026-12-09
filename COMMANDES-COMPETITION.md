# Commandes de lancement — compétition (9-10 décembre 2026)

Version : tag `pret-competition-2026-12-08-2219` (numérique, S doux, REJOIN 0.65, virages 0.6)
IP du Pi : **192.168.137.213** (à vérifier, elle peut changer)

## 0. Vérifier l'IP du Pi (si la connexion échoue)
Sur le Pi (écran ou clavier) :
```bash
hostname -I
```
Remplacer `192.168.137.213` partout ci-dessous par la nouvelle adresse.

## 1. PC — Godot : exporter
Projet → Exporter → « Linux » → « Exporter le projet… »

## 2. PC — Git Bash : vérifier et envoyer
```bash
cd ~/Desktop/Git/udes
unzip -p Test_S5e_Projet.zip | grep -a -c "S moins sec"
scp Test_S5e_Projet.zip Projet-S5/hardware/config_params.py Projet-S5/hardware/bridge.py pi@192.168.137.213:~/Downloads/Projet-S5/hardware/
```
Le `grep` doit afficher **1**.

## 3. Pi — terminal 1 : le pont
```bash
ssh pi@192.168.137.213
pkill -9 -f Test_S5e_Projet; pkill -9 -f bridge.py
cd ~/Downloads/Projet-S5/hardware
rm -f run_*.csv
unzip -o Test_S5e_Projet.zip && chmod +x Test_S5e_Projet
python bridge.py
```

## 4. Pi — terminal 2 : paramètres et lancement
```bash
ssh pi@192.168.137.213
cd ~/Downloads/Projet-S5/hardware
python config_params.py fast
grep -E "LINE_ANALOG|CURVE_SPEED_FACTOR|REJOIN_SPEED|S_LENGTH|LINE_STEER_RATE|CURVE_SLOW_TIME|STOP_HOLD_TIME|ACCEL_FACTOR" parameters.txt
python config_params.py -e
```
Attendu : CURVE_SPEED_FACTOR=0.6, REJOIN_SPEED_FACTOR=0.65, S_LENGTH=0.50, LINE_STEER_RATE=180, CURVE_SLOW_TIME=3, STOP_HOLD_TIME=0.5, ACCEL_FACTOR=0.30, et **aucune ligne LINE_ANALOG**.

**Essai facultatif plus rapide** (virages 0.65 ; à garder seulement si 5 essais de suite sans chute) :
```bash
sed -i 's/--CURVE_SPEED_FACTOR=0.6$/--CURVE_SPEED_FACTOR=0.65/' parameters.txt
grep CURVE_SPEED_FACTOR parameters.txt
python config_params.py -e
```

Relancer un essai : `python config_params.py -e` (terminal 2), le pont reste ouvert.

## 5. Changer la distance d'arrêt ou de recul (si le prof le demande)
```bash
sed -i 's/--STOP_DISTANCE=.*/--STOP_DISTANCE=0.10/' parameters.txt
sed -i 's/--REVERSE_DISTANCE=.*/--REVERSE_DISTANCE=0.20/' parameters.txt
grep -E "STOP_DISTANCE|REVERSE_DISTANCE" parameters.txt
python config_params.py -e
```
Revenir au réglage de base : `python config_params.py fast`

## 6. PC — récupérer les logs
```bash
cd ~/Desktop/Git/udes/Projet-S5
scp "pi@192.168.137.213:~/Downloads/Projet-S5/hardware/run_*.csv" logs/
```

## En cas de problème
- Terminal bloqué : `Ctrl+C`, sinon fermer et `pkill -9 -f bridge.py` / `pkill -9 -f Test_S5e_Projet`.
- Version de secours (tag du 8 déc. 18h49, contournement 0.6, virages 0.7) :
```bash
cd ~/Desktop/Git/udes/Projet-S5
git checkout pret-competition-2026-12-08-1849
```
puis réexporter et refaire les étapes 2 à 4 (revenir ensuite avec `git checkout retour-jo-2h05`).
