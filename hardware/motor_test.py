import csv
import math
import statistics
import sys
import time

import picar
from picar import back_wheels, front_wheels
from SunFounder_Ultrasonic_Avoidance import Ultrasonic_Avoidance

MPS_PER_PERCENT = 0.00717
DEADBAND_PERCENT = 10.5
MODEL_DECEL = 0.2935
SAFETY_DISTANCE = 0.15
STEERING_STRAIGHT = 98


def predicted_speed(percent):
    """Retourne la vitesse en m/s prévue par la calibration actuelle pour un pourcentage moteur."""
    if percent == 0:
        return 0.0
    return MPS_PER_PERCENT * (abs(percent) - DEADBAND_PERCENT)


def setup():
    """Initialise les moteurs, la direction et le capteur ultrason."""
    picar.setup()
    motors = back_wheels.Back_Wheels(db="config")
    steering = front_wheels.Front_Wheels(db="config")
    steering.turning_max = 180
    motors.ready()
    steering.ready()
    steering.turn(STEERING_STRAIGHT)
    sensor = Ultrasonic_Avoidance.Ultrasonic_Avoidance(20)
    return motors, sensor


def drive(motors, percent):
    """Applique un pourcentage moteur signé (négatif = recul, 0 = arrêt)."""
    if percent == 0:
        motors.stop()
        return
    motors.speed = abs(percent)
    if percent > 0:
        motors.forward()
    else:
        motors.backward()


def read_distance(sensor):
    """Retourne la distance en m, ou None si la mesure est invalide."""
    value = sensor.get_distance()
    if value is None or value < 0:
        return None
    return value / 100.0


def record(motors, sensor, phases, name):
    """Exécute les phases (pourcentage, durée) en mesurant la distance en continu ; retourne les mesures."""
    samples = []
    start = time.perf_counter()
    phase_start = start
    stopped_for_safety = False
    try:
        for index, (percent, duration) in enumerate(phases):
            drive(motors, percent)
            print(f"--- phase {index + 1} : commande {percent}% pendant {duration} s")
            phase_start = time.perf_counter()
            while time.perf_counter() - phase_start < duration:
                distance = read_distance(sensor)
                t = time.perf_counter() - start
                samples.append((t, index, percent, distance))
                shown = f"{distance:.2f} m" if distance is not None else "invalide"
                print(f"t={t:6.3f} s  cmd={percent:4d}%  d={shown}")
                if percent > 0 and distance is not None and distance < SAFETY_DISTANCE:
                    print("!!! ARRÊT DE SÉCURITÉ : obstacle trop proche")
                    stopped_for_safety = True
                    break
            if stopped_for_safety:
                break
    finally:
        motors.stop()
    filename = f"motor_{name}_{time.strftime('%H%M%S')}.csv"
    with open(filename, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["t", "phase", "percent", "distance"])
        for t, index, percent, distance in samples:
            writer.writerow([f"{t:.4f}", index, percent, "" if distance is None else f"{distance:.3f}"])
    print(f"Mesures enregistrées dans {filename}")
    if stopped_for_safety:
        print("Test interrompu : résultats non fiables, recommencer plus loin du mur.")
        return None
    return samples


def clean(samples, t_from, t_to):
    """Retourne les couples (t, d) valides entre t_from et t_to, sans les sauts aberrants."""
    points = [(t, d) for t, _, _, d in samples if d is not None and t_from <= t <= t_to]
    if len(points) < 3:
        return points
    result = []
    for i, (t, d) in enumerate(points):
        neighbours = [p[1] for p in points[max(0, i - 2):i + 3]]
        if abs(d - statistics.median(neighbours)) <= 0.05:
            result.append((t, d))
    return result


def fit_line(points):
    """Retourne (pente, ordonnée) de la droite des moindres carrés d = pente * t + ordonnée."""
    n = len(points)
    mean_t = sum(p[0] for p in points) / n
    mean_d = sum(p[1] for p in points) / n
    num = sum((t - mean_t) * (d - mean_d) for t, d in points)
    den = sum((t - mean_t) ** 2 for t, _ in points)
    slope = num / den
    return slope, mean_d - slope * mean_t


def start_distance(sensor):
    """Retourne la médiane de quelques mesures au repos."""
    values = [d for d in (read_distance(sensor) for _ in range(7)) if d is not None]
    return statistics.median(values) if values else None


def test_speed(percent, duration):
    """Mesure la vitesse en régime établi pour un pourcentage (négatif = recul)."""
    motors, sensor = setup()
    d0 = start_distance(sensor)
    print(f"Distance de départ : {d0:.2f} m" if d0 else "Distance de départ : invalide")
    needed = SAFETY_DISTANCE + predicted_speed(percent) * duration + 0.10
    if percent > 0 and (d0 is None or d0 < needed):
        print(f"Trop près du mur : placer le robot à au moins {needed:.2f} m.")
        motors.stop()
        return
    samples = record(motors, sensor, [(percent, duration)], f"vitesse_{percent}")
    if samples is None:
        return
    points = clean(samples, 0.7, duration)
    if len(points) < 5:
        print("Pas assez de mesures valides.")
        return
    slope, _ = fit_line(points)
    measured = -slope if percent > 0 else slope
    expected = predicted_speed(percent)
    print()
    print("========== RÉSULTAT ==========")
    print(f"Commande          : {percent}%")
    print(f"Vitesse mesurée   : {measured:.3f} m/s (sur {len(points)} mesures, après 0,7 s)")
    print(f"Vitesse prévue    : {expected:.3f} m/s (calibration actuelle)")
    if expected > 0:
        print(f"Rapport mesuré/prévu : {measured / expected:.2f}")
    print("==============================")


def test_brake(first_percent, second_percent):
    """Mesure la réponse du robot quand la commande passe de first_percent à second_percent."""
    first_duration = 1.5
    second_duration = 2.0
    motors, sensor = setup()
    d0 = start_distance(sensor)
    print(f"Distance de départ : {d0:.2f} m" if d0 else "Distance de départ : invalide")
    needed = SAFETY_DISTANCE + predicted_speed(first_percent) * first_duration + predicted_speed(second_percent) * second_duration + 0.20
    reverse = first_percent < 0
    if not reverse and (d0 is None or d0 < needed):
        print(f"Trop près du mur : placer le robot à au moins {needed:.2f} m.")
        motors.stop()
        return
    phases = [(first_percent, first_duration), (second_percent, second_duration)]
    samples = record(motors, sensor, phases, f"frein_{first_percent}_{second_percent}")
    if samples is None:
        return
    before = clean(samples, 0.6, first_duration)
    after = clean(samples, first_duration, first_duration + second_duration)
    if len(before) < 5 or len(after) < 5:
        print("Pas assez de mesures valides.")
        return
    slope, intercept = fit_line(before)
    sign = 1.0 if reverse else -1.0
    v0 = sign * slope
    d_step = slope * first_duration + intercept
    print()
    print("========== RÉSULTAT ==========")
    print(f"Vitesse avant le changement : {v0:.3f} m/s (prévue {predicted_speed(first_percent):.3f})")
    if second_percent == 0:
        final = statistics.median(d for t, d in after if t >= first_duration + second_duration - 0.6)
        travel = sign * (final - d_step)
        stop_time = None
        for t, d in after:
            if all(abs(d2 - final) <= 0.01 for t2, d2 in after if t2 >= t):
                stop_time = t - first_duration
                break
        print(f"Distance parcourue après la commande d'arrêt : {travel * 100:.1f} cm")
        print(f"Si arrêt instantané : 0 cm ; si décélération du modèle ({MODEL_DECEL} m/s²) : {v0 * v0 / (2 * MODEL_DECEL) * 100:.1f} cm")
        if stop_time is not None and stop_time > 0:
            print(f"Temps avant immobilisation : {stop_time:.2f} s")
            u = 2.0 * (v0 * stop_time - travel) / v0 if v0 > 0 else 0.0
            if 0.0 < u <= stop_time:
                print(f"Modèle retard + décélération : retard ≈ {stop_time - u:.2f} s, décélération ≈ {v0 / u:.2f} m/s²")
            else:
                print("Modèle retard + décélération : ne s'ajuste pas (mesures trop bruitées)")
    else:
        late = clean(samples, first_duration + 0.8, first_duration + second_duration)
        if len(late) >= 5:
            slope2, _ = fit_line(late)
            print(f"Vitesse après le changement : {sign * slope2:.3f} m/s (prévue {predicted_speed(second_percent):.3f})")
    print("==============================")


def test_circle(angle, percent):
    """Roule avec un braquage fixe jusqu'à Ctrl+C pour mesurer le rayon de virage réel."""
    picar.setup()
    motors = back_wheels.Back_Wheels(db="config")
    steering = front_wheels.Front_Wheels(db="config")
    steering.turning_max = 180
    motors.ready()
    steering.ready()
    steering.turn(STEERING_STRAIGHT + angle)
    wheelbase = 0.15
    model_radius = wheelbase / math.tan(math.radians(abs(angle))) if angle != 0 else float("inf")
    print(f"Braquage commandé : {angle}°  vitesse : {percent}%")
    print(f"Rayon prévu par le modèle : {model_radius * 100:.1f} cm (diamètre {model_radius * 200:.1f} cm)")
    print("Faites Ctrl+C quand le robot a fait un DEMI-TOUR (il regarde dans le sens opposé).")
    time.sleep(1.0)
    start = time.perf_counter()
    try:
        drive(motors, percent)
        while time.perf_counter() - start < 30.0:
            time.sleep(0.1)
            print(f"t={time.perf_counter() - start:5.1f} s")
    except KeyboardInterrupt:
        pass
    finally:
        motors.stop()
        steering.turn(STEERING_STRAIGHT)
    print("Mesurez l'écart entre la position de départ et la position d'arrivée du centre du robot : c'est le diamètre.")


def bump(x):
    """Retourne la fonction bump utilisée par le S de Godot."""
    if abs(x) >= 1.0:
        return 0.0
    return math.exp(-1.0 / (1.0 - x * x))


def dbump(x):
    """Retourne la dérivée exacte de bump."""
    if abs(x) >= 1.0:
        return 0.0
    return (-2.0 * x / ((1.0 - x * x) ** 2)) * bump(x)


def test_s(height, length, ratio=1.0):
    """Reproduit le S de sortie de Godot (même braquage, même vitesse) pour mesurer son écart réel."""
    picar.setup()
    motors = back_wheels.Back_Wheels(db="config")
    steering = front_wheels.Front_Wheels(db="config")
    steering.turning_max = 180
    motors.ready()
    steering.ready()
    steering.turn(STEERING_STRAIGHT)
    max_steer = 52.0
    max_dbump = 0.7983516030491412
    rate = 60.0 / 0.14
    accel = 0.2935
    target_speed = 0.6 * MPS_PER_PERCENT * (40 - DEADBAND_PERCENT)
    print(f"S : hauteur={height} longueur={length} m, facteur batterie={ratio}, vitesse visée {target_speed:.3f} m/s commandée")
    print("Robot centré sur une ligne droite. Départ dans 1 s.")
    time.sleep(1.0)
    x = -1.0
    v = 0.0
    angle = 0.0
    last = time.perf_counter()
    try:
        while x < 1.0:
            time.sleep(0.016)
            now = time.perf_counter()
            dt = now - last
            last = now
            v = min(target_speed, v + accel * dt)
            percent = round(v / MPS_PER_PERCENT + DEADBAND_PERCENT) if v >= 0.005 else 0
            real_v = max(percent - 13.6, 0.0) * 0.0076 * ratio
            drive(motors, percent)
            if v < 0.95 * target_speed:
                continue
            wanted = max(-max_steer, min(max_steer, height * dbump(x) / max_dbump * max_steer))
            angle += max(-rate * dt, min(rate * dt, wanted - angle))
            steering.turn(STEERING_STRAIGHT + angle)
            x += real_v * dt * 2.0 / length
        steering.turn(STEERING_STRAIGHT)
        time.sleep(0.4)
    except KeyboardInterrupt:
        pass
    finally:
        motors.stop()
        steering.turn(STEERING_STRAIGHT)
    print("Mesurez l'écart entre la ligne et le centre du robot, et s'il est parallèle à la ligne.")


def usage():
    """Affiche les commandes disponibles."""
    print("Usage :")
    print("  python3 motor_test.py vitesse <pourcent>        avance 2,5 s face au mur")
    print("  python3 motor_test.py recul <pourcent>          recule 2 s (dégager 60 cm derrière)")
    print("  python3 motor_test.py frein <pourcent1> <pourcent2>   pourcent1 pendant 1,5 s puis pourcent2")
    print("  python3 motor_test.py cercle <angle> <pourcent>   braquage fixe jusqu'à Ctrl+C (demi-tour)")
    print("  python3 motor_test.py freinrecul <pourcent1> <pourcent2>   idem en marche arrière (dégager 60 cm derrière)")
    print("  python3 motor_test.py cercle <angle> [pourcent]   tourne en rond avec un braquage fixe (défaut 30 %)")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        usage()
        sys.exit(1)
    try:
        match sys.argv[1]:
            case "vitesse":
                test_speed(int(sys.argv[2]), 2.5)
            case "recul":
                test_speed(-int(sys.argv[2]), 2.0)
            case "frein":
                test_brake(int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 0)
            case "s":
                test_s(float(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 0.48, float(sys.argv[4]) if len(sys.argv) > 4 else 1.0)
            case "cercle":
                test_circle(int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 25)
            case "freinrecul":
                test_brake(-int(sys.argv[2]), -int(sys.argv[3]) if len(sys.argv) > 3 else 0)
            case _:
                usage()
    except KeyboardInterrupt:
        print("Interrompu.")
