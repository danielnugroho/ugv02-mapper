#!/usr/bin/env python3
from gpiozero import DistanceSensor
from time import sleep

# --- PIN CONFIGURATION (BCM Numbers) ---
# Front Sensor (Physical Pins 13/11)
FRONT_TRIG = 27
FRONT_ECHO = 17

# Rear Sensor (Physical Pins 36/38)
REAR_TRIG = 16
REAR_ECHO = 20

print("Initializing RCWL-1601 Sensors...")
print(f"Front: GPIO {FRONT_TRIG}/{FRONT_ECHO}")
print(f"Rear : GPIO {REAR_TRIG}/{REAR_ECHO}")

try:
    # Initialize the sensors
    # max_distance=2.0 sets the timeout. If nothing is found, it returns 2.0 (or 1.0 depending on version)
    front_sensor = DistanceSensor(echo=FRONT_ECHO, trigger=FRONT_TRIG, max_distance=2.0)
    rear_sensor  = DistanceSensor(echo=REAR_ECHO, trigger=REAR_TRIG, max_distance=2.0)
    
    print("\n--- STARTING TEST (Press CTRL+C to quit) ---")
    
    while True:
        # Read distances (value is in Meters)
        d_front_cm = front_sensor.distance * 100
        d_rear_cm  = rear_sensor.distance * 100
        
        # Print side-by-side
        print(f"Front: {d_front_cm:6.1f} cm  |  Rear: {d_rear_cm:6.1f} cm")
        
        sleep(0.5)

except KeyboardInterrupt:
    print("\nTest stopped by user.")
except Exception as e:
    print(f"\nError: {e}")
