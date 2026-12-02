import json
import os
import time

from SunFounder_Line_Follower import Line_Follower

REFERENCES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "line_references.json")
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
    """Mesure le sol puis la bande et enregistre un seuil par capteur au milieu des deux."""
    line_follower = Line_Follower.Line_Follower()

    input("SOL : place le robot sur le sol (avec les traces noires), Entrée, puis déplace-le lentement pendant 5 s.")
    floor = sample(line_follower, SAMPLE_DURATION)
    input("BANDE : place les 5 capteurs sur la barre de départ, Entrée, puis déplace-le lentement le long de la barre pendant 5 s.")
    tape = sample(line_follower, SAMPLE_DURATION)

    references = []
    for i in range(5):
        floor_min = min(s[i] for s in floor)
        tape_max = max(s[i] for s in tape)
        gap = floor_min - tape_max
        references.append((floor_min + tape_max) // 2)
        status = "OK" if gap > 0 else "ATTENTION : sol et bande se chevauchent"
        print(f"Capteur {i} : sol min={floor_min}  bande max={tape_max}  écart={gap}  seuil={references[i]}  {status}")

    with open(REFERENCES_FILE, "w", encoding="utf-8") as f:
        json.dump(references, f)
    print(f"Seuils enregistrés dans {REFERENCES_FILE} : {references}")


if __name__ == "__main__":
    main()
