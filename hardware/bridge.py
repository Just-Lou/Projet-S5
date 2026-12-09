import asyncio
import json
import logging
import math
import os
import time

try:
    from websockets.asyncio.server import serve
except ImportError:
    from websockets.server import serve

import picar
from picar import back_wheels, front_wheels
from SunFounder_Line_Follower import Line_Follower
from SunFounder_Ultrasonic_Avoidance import Ultrasonic_Avoidance

PORT = 8765

MAX_MOTOR_SPEED_PERCENT = 50
ULTRASONIC_POLL_INTERVAL = 0.02

MAX_STEERING_ANGLE_DEG = 180
STEERING_ANGLE_OFFSET = 8

SENSOR_REFERENCES = 67
REFERENCES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "line_references.json")
LEVELS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "line_levels.json")

logger = logging.getLogger("picar_wheel_bridge")

picar.setup()
motors = back_wheels.Back_Wheels(db="config")
steering = front_wheels.Front_Wheels(db="config")
line_follower = Line_Follower.Line_Follower()
ultrasonic_sensor = Ultrasonic_Avoidance.Ultrasonic_Avoidance(20) # JE SAIS PAS A QUOI SERT LE (20)
latest_ultrasonic_distance = 1000
ultrasonic_seq = 0
steering.turning_max = MAX_STEERING_ANGLE_DEG


def load_references():
    """Retourne les seuils calibrés par calibrate_line.py, sinon SENSOR_REFERENCES pour chaque capteur."""
    if os.path.exists(REFERENCES_FILE):
        with open(REFERENCES_FILE, encoding="utf-8") as f:
            return json.load(f)
    return [SENSOR_REFERENCES] * 5


line_follower.references = load_references()


def load_levels():
    """Retourne les niveaux analogiques (sol, bande) de chaque capteur mesurés par calibrate_levels.py, sinon (None, None)."""
    if os.path.exists(LEVELS_FILE):
        with open(LEVELS_FILE, encoding="utf-8") as f:
            data = json.load(f)
        return data["floor"], data["line"]
    return None, None


floor_levels, line_levels = load_levels()
print("Niveaux analogiques :", "sol", floor_levels, "bande", line_levels)


def line_darkness():
    """Retourne pour chaque capteur sa noirceur entre 0 (sol) et 1 (bande), ou None sans calibration."""
    if floor_levels is None:
        return None
    darkness = []
    for value, floor_value, line_value in zip(line_follower.read_analog(), floor_levels, line_levels):
        span = floor_value - line_value
        darkness.append(round(min(1.0, max(0.0, (floor_value - value) / span)), 3) if span != 0 else 0.0)
    return darkness


def apply_wheel_speed(wheel_speed):
    speed = max(-MAX_MOTOR_SPEED_PERCENT, min(MAX_MOTOR_SPEED_PERCENT, wheel_speed))
    if speed == 0:
        motors.stop()
        return
    motors.speed = abs(speed)
    if speed > 0:
        motors.forward()
    else:
        motors.backward()


def apply_steering(steering_deg):
    angle = max(-MAX_STEERING_ANGLE_DEG, min(MAX_STEERING_ANGLE_DEG, steering_deg)) + STEERING_ANGLE_OFFSET
    steering.turn(90 + angle)


async def update_ultrasonic_distance():
    global latest_ultrasonic_distance, ultrasonic_seq
    while True:
        latest_ultrasonic_distance = await asyncio.to_thread(ultrasonic_sensor.get_distance)
        ultrasonic_seq += 1
        await asyncio.sleep(ULTRASONIC_POLL_INTERVAL)


async def handler(ws):
    async for message in ws:
        start = time.perf_counter()
        data = json.loads(message)
        apply_wheel_speed(data.get("wheel_speed", 0))
        apply_steering(data.get("steering_deg", 0))
        line_values = [1 if value == 1 else 0 for value in line_follower.read_digital()]
        reply = {
            "line_follower": line_values,
            "ultrasonic_distance": latest_ultrasonic_distance/100,
            "us_seq": ultrasonic_seq,
            "echo": data.get("t", -1),
        }
        darkness = line_darkness()
        if darkness is not None:
            reply["line_darkness"] = darkness
        reply["proc_ms"] = (time.perf_counter() - start) * 1000.0
        await ws.send(json.dumps(reply))


async def main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s")

    motors.ready()
    steering.ready()

    sensor_task = asyncio.create_task(update_ultrasonic_distance())
    try:
        async with serve(handler, "0.0.0.0", PORT):
            logger.info("Listening for Godot commands on port %s", PORT)
            await asyncio.Future()
    finally:
        sensor_task.cancel()
        try:
            await sensor_task
        except asyncio.CancelledError:
            pass


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        logger.info("Shutting down")
    finally:
        motors.stop()
        steering.turn_straight()