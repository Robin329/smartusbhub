#!/usr/bin/python3
"""Control one SmartUSBHub power channel at a time over its USB serial port."""

import argparse
import sys
from time import monotonic

import serial
from serial.tools import list_ports


HEADER = b"\x55\x5a"
GET_POWER = 0x00
SET_POWER = 0x01
GET_MODE = 0x07
CHANNELS = range(1, 5)
USB_ID = (0x1A86, 0xFE0C)


def find_device():
    devices = [
        port.device for port in list_ports.comports()
        if (port.vid, port.pid) == USB_ID
    ]
    if not devices:
        raise RuntimeError("No SmartUSBHub found (USB 1a86:fe0c).")
    if len(devices) > 1:
        raise RuntimeError("Multiple SmartUSBHubs found. Use --port: " + ", ".join(devices))
    return devices[0]


def exchange(port, command, mask, value=0):
    payload = bytes((command, mask, value))
    port.reset_input_buffer()
    port.write(HEADER + payload + bytes((sum(payload) & 0xFF,)))

    buffer = bytearray()
    deadline = monotonic() + 1
    while monotonic() < deadline:
        buffer.extend(port.read(port.in_waiting or 1))
        while len(buffer) >= 6:
            if not buffer.startswith(HEADER):
                del buffer[0]
                continue
            # Voltage and current replies have a two-byte data field.
            length = 7 if buffer[2] in (0x03, 0x04) else 6
            if len(buffer) < length:
                break
            frame = buffer[:length]
            if (sum(frame[2:-1]) & 0xFF) != frame[-1]:
                del buffer[0]
                continue
            del buffer[:length]
            if frame[2] == command and frame[3] == mask:
                return frame[4]

    raise RuntimeError(f"No valid reply for command 0x{command:02x}, mask 0x{mask:02x}.")


def power_state(port, channel):
    state = exchange(port, GET_POWER, 1 << (channel - 1))
    if state not in (0, 1):
        raise RuntimeError(f"Channel {channel} returned an invalid power state ({state}).")
    return state


def main():
    parser = argparse.ArgumentParser(
        prog="smartusb", description="Control power on a SmartUSBHub.",
        epilog="Examples: smartusb status | smartusb on 1 | smartusb off 4",
    )
    parser.add_argument("--port", help="serial device, e.g. /dev/ttyACM0")
    parser.add_argument("action", choices=("status", "on", "off"))
    parser.add_argument("channel", type=int, choices=CHANNELS, nargs="?")
    args = parser.parse_args()
    if args.action != "status" and args.channel is None:
        parser.error("on and off require a channel (1-4)")

    try:
        device = args.port or find_device()
        with serial.Serial(device, baudrate=115200, timeout=0.05,
                           write_timeout=1, exclusive=True) as port:
            if args.action == "status":
                channels = CHANNELS if args.channel is None else (args.channel,)
                for channel in channels:
                    state = power_state(port, channel)
                    print(f"CH{channel} {'ON' if state else 'OFF'}")
                return 0

            mode = exchange(port, GET_MODE, 0)
            if mode != 0:
                raise RuntimeError(
                    f"Hub is not in normal mode (mode={mode}). "
                    "Use normal mode for independent channel control."
                )
            channel = args.channel
            desired = int(args.action == "on")
            mask = 1 << (channel - 1)
            if exchange(port, SET_POWER, mask, desired) != desired:
                raise RuntimeError(f"Channel {channel} acknowledged a different state.")
            if power_state(port, channel) != desired:
                raise RuntimeError(f"Channel {channel} did not reach the requested state.")
            print(f"CH{channel} {args.action.upper()}")
    except (OSError, RuntimeError) as exc:
        print(f"smartusb: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
