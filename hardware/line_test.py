import time
from SunFounder_Line_Follower import Line_Follower

sensor = Line_Follower.Line_Follower()
print("References:", sensor.references)

for _ in range(20):
    print("Analog:", sensor.read_analog(), "Digital:", sensor.read_digital())
    time.sleep(0.5)