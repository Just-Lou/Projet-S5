import json
import os
import time

from SunFounder_Line_Follower import Line_Follower

LEVELS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "line_levels.json")
SAMPLE_DURATION = 5.0
SAMPLE_INTERVAL = 0.02


def sample(line_follower, duration):
    """Retourne les mesures analogiques des 5 capteurs prises pendant duration secondes."""
    samples = []
    end = time.time() + duration
    while time.time() < end:
        samples.append(line_follower.read_analog())
        time.sleep(SAMPLE_INTERVAL)
    return samples


def main():
    """Mesure le niveau analogique moyen du sol et de la bande pour chaque capteur (suivi analogique) ; ne touche pas aux seuils numériques."""
    line_follower = Line_Follower.Line_Follower()
    input("SOL : place le robot sur le sol de la piste (hors bande), Entrée, puis déplace-le lentement pendant 5 s.")
    floor = sample(line_follower, SAMPLE_DURATION)
    input("BANDE : place les 5 capteurs sur la barre de départ, Entrée, puis déplace-le lentement le long de la barre pendant 5 s.")
    tape = sample(line_follower, SAMPLE_DURATION)

    floor_levels = [sum(s[i] for s in floor) / len(floor) for i in range(5)]
    line_levels = [sum(s[i] for s in tape) / len(tape) for i in range(5)]
    for i in range(5):
        print(f"Capteur {i} : sol={floor_levels[i]:.1f} (min {min(s[i] for s in floor)})  bande={line_levels[i]:.1f} (max {max(s[i] for s in tape)})  écart={floor_levels[i] - line_levels[i]:.1f}")
    with open(LEVELS_FILE, "w", encoding="utf-8") as f:
        json.dump({"floor": floor_levels, "line": line_levels}, f)
    print(f"Niveaux enregistrés dans {LEVELS_FILE}")


if __name__ == "__main__":
    main()
