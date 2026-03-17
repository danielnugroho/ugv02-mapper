#!/usr/bin/env python3
import serial
import time
import json

# Candidates to check
PORTS = ['/dev/serial0', '/dev/ttyAMA0', '/dev/ttyS0', '/dev/ttyUSB0']
BAUDS = [115200, 1000000] # Waveshare often uses 1M baud

def try_connection(port, baud):
    print(f"[-] Testing {port} @ {baud}...", end='', flush=True)
    try:
        # Timeout 1s to capture data
        ser = serial.Serial(port, baud, timeout=1.0)
        
        # Clear buffer
        ser.reset_input_buffer()
        
        # Wait a moment for data
        time.sleep(1.5)
        
        if ser.in_waiting > 0:
            raw = ser.read(ser.in_waiting)
            try:
                decoded = raw.decode('utf-8', errors='ignore').strip()
                if len(decoded) > 5:
                    print(f" DATA RECEIVED!")
                    print(f"    Raw Sample: {decoded[:100]}...")
                    
                    # Try to parse JSON to confirm
                    if '{' in decoded and '}' in decoded:
                        print("    [SUCCESS] Valid JSON detected.")
                        return True
            except:
                pass
            print(" (Data received but not clear text)")
        else:
            print(" No Data.")
            
        ser.close()
    except serial.SerialException:
        print(" Failed to open (Permission/No Device)")
    except Exception as e:
        print(f" Error: {e}")
    return False

print("--- UGV02 SERIAL DIAGNOSTIC ---")
found = False
for p in PORTS:
    for b in BAUDS:
        if try_connection(p, b):
            print(f"\n[!] MATCH FOUND: Port={p}, Baud={b}")
            found = True
            break
    if found: break

if not found:
    print("\n[?] No valid data found. Checklist:")
    print("1. Did you enable Serial in raspi-config? (Interface Options -> Serial Port)")
    print("   - Login shell: NO")
    print("   - Hardware enabled: YES")
    print("2. Is the battery turned on?")
    print("3. Are wires TX/RX swapped? (Pi TX -> ESP32 RX)")
