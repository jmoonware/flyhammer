#!/usr/bin/env python3
"""Command-line ESP32 BME logger client, based on the anemometer pclient."""
import argparse
import sys

from esp32xface import (
    ACK, DEFAULT_DEST, DEFAULT_PORT, MAX_UPDATE_S,
    DeviceError, ESP32Client, ProtocolError, esp32_commands, pack16, pcn,
)


def command_by_name(name):
    name = name.upper()
    if name in esp32_commands:
        return esp32_commands[name]
    short = "PCOMMAND_" + name
    if short in esp32_commands:
        return esp32_commands[short]
    matches = [v for k, v in esp32_commands.items() if name in k]
    if len(matches) == 1:
        return matches[0]
    raise ValueError(f"Unknown or ambiguous command name: {name}")


def show_result(command, result):
    try:
        name = pcn(command).name
    except ValueError:
        name = str(command)
    print(f"{name} ({command}): {result}")
    if "last_err" in result:
        value = result["last_err"]
        flags = DeviceError(value)
        known_mask = sum(int(flag) for flag in DeviceError)
        names = [flag.name for flag in DeviceError if flag & flags]
        if value & ~known_mask:
            names.append(f"UNKNOWN_BITS=0x{value & ~known_mask:04X}")
        print(f"  Error register 0x{value:04X}: {', '.join(names) or 'NONE'}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("-d", "--dest", default=DEFAULT_DEST)
    ap.add_argument("-p", "--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("-t", "--timeout", type=float, default=5.0)
    ap.add_argument("-e", "--echo", action="store_true")
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("-n", "--name", help="Command name (e.g. STATUS or READ_BME_VALS)")
    mode.add_argument("-c", "--command", type=lambda x: int(x, 0),
                      help="Raw numeric command ID (decimal or 0x hex)")
    mode.add_argument("-a", "--all", action="store_true",
                      help="Send all implemented read-only commands; never reboot or set")
    ap.add_argument("-nv", "--value", type=int, help="16-bit value for a named command")
    ap.add_argument("-cv", "--command_values", default=None,
                    help="Comma-separated raw byte values for -c")
    ap.add_argument("-b", "--base", type=int, choices=(10, 16), default=16)
    ap.add_argument("-ack", "--ackbyte", type=lambda x: int(x, 0), default=ACK,
                    help="Override first byte for protocol testing")
    args = ap.parse_args(argv)

    try:
        client = ESP32Client(args.dest, args.port, args.timeout, args.echo)
        if args.all:
            if args.value is not None or args.command_values is not None:
                raise ValueError("--all does not take a payload")
            failed = False
            for entry in esp32_commands.values():
                if entry["read_only"]:
                    try:
                        result = client.request(entry["val"], ackbyte=args.ackbyte)
                        show_result(entry["val"], result)
                    except (OSError, ProtocolError) as exc:
                        print(f"{pcn(entry['val']).name}: {exc}", file=sys.stderr)
                        failed = True
            return int(failed)

        if args.command is not None:
            if args.value is not None:
                raise ValueError("Use --command_values with --command")
            command = args.command
            payload = bytes(int(x, args.base) for x in args.command_values.split(",")) \
                if args.command_values else b""
        else:
            if args.command_values is not None:
                raise ValueError("Use --value with --name")
            entry = command_by_name(args.name)
            command = entry["val"]
            if entry["read_only"]:
                if args.value is not None:
                    raise ValueError("Read commands do not take a value")
                payload = b""
            elif command == pcn.PCOMMAND_SET_THP_UPDATE_TIME:
                if args.value is None or not 1 <= args.value <= MAX_UPDATE_S:
                    raise ValueError(f"Specify --value from 1 to {MAX_UPDATE_S} seconds")
                payload = pack16(args.value)
            else:
                # Require an explicit nonzero value for reboot on the CLI.
                if args.value is None or not 1 <= args.value <= 65535:
                    raise ValueError("Reboot requires explicit --value 1 (or other nonzero uint16)")
                payload = pack16(args.value)

        show_result(command, client.request(command, payload, args.ackbyte))
        return 0
    except (OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
