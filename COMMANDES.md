# Commandes rapides — Projet S5 robot

Pi : `pi@192.168.137.213` — dossier du projet sur le Pi : `~/Downloads/Projet-S5/hardware`
(Ne PAS utiliser `~/hardware`.)

## 1. PC — Godot
Fermer/rouvrir le projet, puis Projet → Exporter → « Linux » → « Exporter le projet… »
→ sort dans `Desktop\Git\udes\Test_S5e_Projet.zip`

## 2. PC — Git Bash : envoyer
```bash
cd ~/Desktop/Git/udes
scp Test_S5e_Projet.zip pi@192.168.137.213:~/Downloads/Projet-S5/hardware/
scp Projet-S5/hardware/config_params.py pi@192.168.137.213:~/Downloads/Projet-S5/hardware/
```

## 3. Pi : décompresser
```bash
pkill -9 -f Test_S5e_Projet; pkill -9 -f bridge.py
cd ~/Downloads/Projet-S5/hardware
unzip -o Test_S5e_Projet.zip
chmod +x Test_S5e_Projet
ls -la Test_S5e_Projet
```

## 4. Pi : lancer (deux terminaux SSH)
Terminal 1 :
```bash
cd ~/Downloads/Projet-S5/hardware && python bridge.py
```
Terminal 2 :
```bash
cd ~/Downloads/Projet-S5/hardware && python config_params.py fast && cat parameters.txt
python config_params.py -e
```

## Git (PC)
```bash
cd ~/Desktop/Git/udes/Projet-S5
git status
git branch --show-current
git diff --stat
git checkout -b essai-$(date +%H%M) code-qui-marche-jo-2h05   # repartir du tag validé
```
