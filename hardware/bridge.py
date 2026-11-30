import asyncio
import json
import logging
import math
from websockets.asyncio.server import serve

import picar
from picar import back_wheels, front_wheels
# from SunFounder_Line_Follower import Line_Follower

PORT = 8765

MAX_MOTOR_SPEED_PERCENT = 30

MAX_STEERING_ANGLE_DEG = 45
STEERING_ANGLE_OFFSET = 5

LINE_SENSOR_REFERENCES = None
LINE_SENSOR_BLACK_LIMIT = 100


logger = logging.getLogger("picar_wheel_bridge")

picar.setup()
motors = back_wheels.Back_Wheels(db="config")
steering = front_wheels.Front_Wheels(db="config")
# line_follower = Line_Follower.Line_Follower()
steering.turning_max = MAX_STEERING_ANGLE_DEG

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



async def handler(ws):
    async for message in ws:
        print("Received:", message)

        data = json.loads(message)
        apply_wheel_speed(data.get("wheel_speed", 0))
        apply_steering(data.get("steering_deg", 0))

        # readings = line_follower.read_digital()
        # await ws.send(json.dumps({"line_follower": readings}))


async def main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s")

    motors.ready()
    steering.ready()

    async with serve(handler, "0.0.0.0", PORT):
        logger.info("Listening for Godot commands on port %s", PORT)
        await asyncio.Future()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        logger.info("Shutting down")
    finally:
        motors.stop()
        steering.turn_straight()
