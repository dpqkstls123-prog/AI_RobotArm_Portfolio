#!/usr/bin/env python3
import argparse
import time
import serial

WRITE = 0x03

ADDR_MODE = 0x1D
ADDR_ACC = 0x29


def checksum(data):
    return (~sum(data)) & 0xFF


def send_packet(ser, sid, instruction, params):
    length = len(params) + 2
    packet = bytearray([0xFF, 0xFF, sid, length, instruction])
    packet += bytearray(params)
    packet.append(checksum(packet[2:]))
    ser.write(packet)
    ser.flush()
    time.sleep(0.002)


def set_mode(ser, sid, mode):
    send_packet(ser, sid, WRITE, [ADDR_MODE, mode])
    print(f"[ID {sid}] Mode {mode} Set Done")
    time.sleep(0.05)


def deg_to_pos(degrees):
    degrees = max(0.0, min(360.0, float(degrees)))
    pos = int(degrees / 360.0 * 4095)
    return max(0, min(4095, pos)), degrees


def move_to(ser, sid, degrees, speed=350, acc=10):
    pos, degrees = deg_to_pos(degrees)

    speed = int(max(0, min(4095, speed)))
    acc = int(max(0, min(254, acc)))

    params = [
        ADDR_ACC,
        acc,
        pos & 0xFF,
        (pos >> 8) & 0xFF,
        0x00,
        0x00,
        speed & 0xFF,
        (speed >> 8) & 0xFF,
    ]

    send_packet(ser, sid, WRITE, params)

    print(
        f" -> [ID {sid}] Move to {degrees:.1f} deg "
        f"(pos={pos}, speed={speed}, acc={acc})"
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--id", type=int, required=True)
    parser.add_argument("--deg", type=float, required=True)
    parser.add_argument("--mode", type=int, default=0)
    parser.add_argument("--speed", type=int, default=350)
    parser.add_argument("--acc", type=int, default=10)
    parser.add_argument("--skip-mode", action="store_true")
    args = parser.parse_args()

    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            print(f"Port Open Success: {args.port} (@{args.baud} bps)")

            if not args.skip_mode:
                set_mode(ser, args.id, args.mode)

            move_to(
                ser,
                args.id,
                args.deg,
                speed=args.speed,
                acc=args.acc,
            )

    except serial.SerialException as e:
        print(f"Serial Port Error: {e}")
    except KeyboardInterrupt:
        print("\nExit by User")


if __name__ == "__main__":
    main()
