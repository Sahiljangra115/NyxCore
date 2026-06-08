#!/usr/bin/env python3
import serial
import time
import sys
import subprocess

def main():
    print("Opening /dev/ttyUSB0...")
    ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)
    
    print("Resetting ESP32...")
    ser.setDTR(False)
    ser.setRTS(True)
    time.sleep(0.1)
    ser.setRTS(False)
    
    print("Reading serial output for 22 seconds...")
    start_time = time.time()
    triggered = False
    try:
        while True:
            line = ser.readline()
            if line:
                decoded = line.decode('utf-8', errors='ignore')
                print(decoded, end='')
                sys.stdout.flush()
            
            elapsed = time.time() - start_time
            if elapsed > 8 and not triggered:
                print("\n\n>>> TRIGGERING LIFECYCLE TRANSITIONS <<<")
                sys.stdout.flush()
                # Run configure
                subprocess.run([
                    'ros2', 'service', 'call', '/wraith/change_state', 
                    'lifecycle_msgs/srv/ChangeState', '{transition: {id: 1}}'
                ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                
                # Run activate
                subprocess.run([
                    'ros2', 'service', 'call', '/wraith/change_state', 
                    'lifecycle_msgs/srv/ChangeState', '{transition: {id: 3}}'
                ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                print(">>> TRANSITIONS SENT <<<\n\n")
                sys.stdout.flush()
                triggered = True
                
            if elapsed > 22:
                break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print("\nDone reading.")

if __name__ == '__main__':
    main()
