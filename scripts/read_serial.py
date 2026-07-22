#!/usr/bin/env python3
import argparse
import serial
import time
import sys
import subprocess


def main():
    parser = argparse.ArgumentParser(description="Reset ESP32, stream serial, trigger lifecycle transitions")
    parser.add_argument("--port", default="/dev/ttyUSB0",
                        help="serial port (S3 native USB usually enumerates as /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=22.0, help="total read time in seconds")
    parser.add_argument("--trigger-at", type=float, default=8.0,
                        help="seconds after reset to send configure+activate")
    args = parser.parse_args()

    print(f"Opening {args.port}...")
    ser = serial.Serial(args.port, args.baud, timeout=0.1)

    print("Resetting ESP32...")
    ser.setDTR(False)
    ser.setRTS(True)
    time.sleep(0.1)
    ser.setRTS(False)

    print(f"Reading serial output for {args.duration:.0f} seconds...")
    start_time = time.time()
    triggered = False
    try:
        while True:
            line = ser.readline()
            if line:
                print(line.decode('utf-8', errors='ignore'), end='')
                sys.stdout.flush()

            elapsed = time.time() - start_time
            if elapsed > args.trigger_at and not triggered:
                print("\n\n>>> TRIGGERING LIFECYCLE TRANSITIONS <<<")
                sys.stdout.flush()
                try:
                    # configure (id 1), then activate (id 3)
                    for transition_id in (1, 3):
                        subprocess.run([
                            'ros2', 'service', 'call', '/wraith/change_state',
                            'lifecycle_msgs/srv/ChangeState', f'{{transition: {{id: {transition_id}}}}}'
                        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    print(">>> TRANSITIONS SENT <<<\n\n")
                except FileNotFoundError:
                    print(">>> 'ros2' CLI not found; skipping lifecycle transitions "
                          "(trigger them manually from a ROS 2 machine) <<<\n\n")
                sys.stdout.flush()
                triggered = True

            if elapsed > args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print("\nDone reading.")


if __name__ == '__main__':
    main()
