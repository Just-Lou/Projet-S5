import subprocess
import sys

def preset_normal():
    with open("parameters.txt", "w", encoding="utf-8") as f:
        f.write("--\n")
        f.write("--PRESET=normal\n")
        f.write("--MAX_STEERING_DEGREES=40\n")
        f.write("--STOP_DISTANCE=0.3\n")
        f.write("--DETECTION_FACTOR=2.0\n")
        f.write("--DISTANCE_THRESHOLD=0.3\n")
        f.write("--REVERSE_DISTANCE=0.2\n")
        f.write("--BUMP_SCALING=1.0\n")
        f.write("--AUTO_BUMP_SCALING=false\n")
        f.write("--SENSOR_OFFSET=0.12\n")
        f.write("--ACCEL_FACTOR=1.0\n")
        f.write("--PID_WEIGHT_FACTOR=1.0\n")
        f.write("--BUMP_START_OFFSET=1.0\n")
        f.write("--FILTER_TYPE=median\n")
        f.write("--FILTER_WINDOW=7\n")
        f.write("--SENSOR_LATENCY=0.8\n")
        f.write("--REVERSE_LATENCY=0.25\n")
        f.write("--STOP_HOLD_TIME=0.5\n")
        f.write("--MARBLE_ARM=0.08\n")
        f.write("--MOTOR_MPS_PER_PERCENT=0.00717\n")
        f.write("--MOTOR_DEADBAND_PERCENT=10.5\n")
        f.write("--MAX_MOTOR_PERCENT=30\n")
    print("Normal preset parameters written to parameters.txt")


def preset_safe():
    with open("parameters.txt", "w", encoding="utf-8") as f:
        f.write("--\n")
        f.write("--PRESET=safe\n")
        f.write("--MAX_STEERING_DEGREES=35\n")
        f.write("--STOP_DISTANCE=0.3\n")
        f.write("--DETECTION_FACTOR=3.0\n")
        f.write("--DISTANCE_THRESHOLD=0.3\n")
        f.write("--REVERSE_DISTANCE=0.2\n")
        f.write("--BUMP_SCALING=1.0\n")
        f.write("--AUTO_BUMP_SCALING=false\n")
        f.write("--SENSOR_OFFSET=0.12\n")
        f.write("--ACCEL_FACTOR=0.9\n")
        f.write("--PID_WEIGHT_FACTOR=0.8\n")
        f.write("--BUMP_START_OFFSET=1.0\n")
        f.write("--FILTER_TYPE=median\n")
        f.write("--FILTER_WINDOW=10\n")
        f.write("--SENSOR_LATENCY=0.8\n")
        f.write("--REVERSE_LATENCY=0.25\n")
        f.write("--STOP_HOLD_TIME=0.5\n")
        f.write("--MARBLE_ARM=0.08\n")
        f.write("--MOTOR_MPS_PER_PERCENT=0.00717\n")
        f.write("--MOTOR_DEADBAND_PERCENT=10.5\n")
        f.write("--MAX_MOTOR_PERCENT=30\n")
    print("Safe preset parameters written to parameters.txt")


def preset_fast():
    with open("parameters.txt", "w", encoding="utf-8") as f:
        f.write("--\n")
        f.write("--PRESET=fast\n")
        f.write("--MAX_STEERING_DEGREES=45\n")
        f.write("--STOP_DISTANCE=0.3\n")
        f.write("--DETECTION_FACTOR=2.0\n")
        f.write("--DISTANCE_THRESHOLD=0.3\n")
        f.write("--REVERSE_DISTANCE=0.2\n")
        f.write("--BUMP_SCALING=1.0\n")
        f.write("--AUTO_BUMP_SCALING=false\n")
        f.write("--SENSOR_OFFSET=0.12\n")
        f.write("--ACCEL_FACTOR=1.0\n")
        f.write("--PID_WEIGHT_FACTOR=1.3\n")
        f.write("--BUMP_START_OFFSET=1.0\n")
        f.write("--FILTER_TYPE=median\n")
        f.write("--FILTER_WINDOW=5\n")
        f.write("--SENSOR_LATENCY=0.8\n")
        f.write("--REVERSE_LATENCY=0.25\n")
        f.write("--STOP_HOLD_TIME=0.5\n")
        f.write("--MARBLE_ARM=0.08\n")
        f.write("--MOTOR_MPS_PER_PERCENT=0.00717\n")
        f.write("--MOTOR_DEADBAND_PERCENT=10.5\n")
        f.write("--MAX_MOTOR_PERCENT=30\n")
    print("Fast preset parameters written to parameters.txt")

def execute():
    print("Launching Godot executable with parameters")
    command = ["./Test_S5e_Projet", "--headless"]
    with open("parameters.txt", "r", encoding="utf-8") as f:
        for line in f:
            command.append(line.strip())
    print(command)
    subprocess.run(command)

if __name__ == "__main__":
    preset = ["normal", "safe", "fast"]
    options = ["-e", "-h"]

    if (len(sys.argv) < 2):
        print("No preset provided. Please choose from: ", end=" ")
        for i in preset: print(i, end=" ")
        print()
        sys.exit(1)

    match sys.argv[1]:
        case "normal":
            preset_normal()
        case "safe":
            preset_safe()
        case "fast":
            preset_fast()
        case "-h" | "--help":
            print("Usage : python update_params.py <preset> <option>")
            print("Available presets: ", end =" ")
            for i in preset: print(i, end=" ")
            print()
            print("Available options: ", end =" ")
            for i in options: print(i, end=" ")
            print()
            sys.exit(0)
        case "-e":
            execute()
        case _:
            print("Invalid preset. Please choose from: ", end=" ")
            for i in preset: print(i, end=" ")
            print()
            sys.exit(1)
    
    if (len(sys.argv) > 2 and sys.argv[2] == "-e"):
        execute()

    sys.exit(0)