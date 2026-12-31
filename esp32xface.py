"""ESP32 BME logger UDP packet definitions, adapted from picoxface.py."""
from dataclasses import dataclass
from enum import IntEnum, IntFlag
import socket
import struct
import time


ACK = 0x06
NACK = 0x15
DEFAULT_DEST = "192.168.1.9"
DEFAULT_PORT = 8225
MAX_UPDATE_S = 3600


class pcn(IntEnum):
    PCOMMAND_RESERVED = 0
    PCOMMAND_STATUS = 1
    PCOMMAND_UPTIME = 2
    PCOMMAND_READ_BME_VALS = 3
    PCOMMAND_READ_LAST_ERR = 4
    PCOMMAND_NUM_READ_COMMANDS = 5
    PCOMMAND_SET_THP_UPDATE_TIME = 6
    PCOMMAND_REBOOT = 7


class PacketError(IntEnum):
    PERR_UNK_COMMAND = 1
    PERR_CHECKSUM = 2
    PERR_NO_ACK = 3
    PERR_COUNT_RANGE = 4
    PERR_REBOOT_ZERO = 5
    PERR_LENGTH = 6
    PERR_NO_SAMPLE = 7


class DeviceError(IntFlag):
    ERR_BME_INIT = 0x0001
    ERR_BME_READ = 0x0002
    ERR_WIFI_CONFIG = 0x0004
    ERR_WIFI_OFFLINE = 0x0008
    ERR_UDP = 0x0010
    ERR_BAD_PACKET = 0x0020
    ERR_WATCHDOG_RESET = 0x0040
    ERR_I2C_INIT = 0x0080


class ProtocolError(ValueError):
    pass


class NackError(ProtocolError):
    def __init__(self, code):
        self.code = code
        try:
            name = PacketError(code).name
        except ValueError:
            name = "UNKNOWN_ERROR"
        super().__init__(f"Device NACK: {name} ({code})")


@dataclass(frozen=True)
class ResponseElement:
    name: str
    byte_number: int
    scale: int = 1
    element_type: type = int
    signed: bool = False

    def parse(self, raw_bytes, offset=0):
        data = raw_bytes[offset:offset + self.byte_number]
        if len(data) != self.byte_number:
            raise ProtocolError(f"Truncated response field {self.name}")
        if self.element_type is str:
            return data.rstrip(b"\x00 ").decode("ascii")
        if self.element_type is float:
            value, = struct.unpack("<f", data)
        else:
            value = int.from_bytes(data, "little", signed=self.signed)
        return value if self.scale == 1 else value / self.scale


def _entry(command, responses, default_payload=b"", read_only=True):
    return dict(val=command.value, responses=responses,
                default_payload=default_payload, read_only=read_only)


esp32_commands = {
    pcn.PCOMMAND_STATUS.name: _entry(pcn.PCOMMAND_STATUS, [
        ResponseElement("uptime_s", 4),
        ResponseElement("packet_count", 4),
        ResponseElement("version", 9, element_type=str),
    ]),
    pcn.PCOMMAND_UPTIME.name: _entry(pcn.PCOMMAND_UPTIME, [
        ResponseElement("uptime_s", 4),
    ]),
    pcn.PCOMMAND_READ_BME_VALS.name: _entry(pcn.PCOMMAND_READ_BME_VALS, [
        ResponseElement("bme_T_C", 2, scale=10, signed=True),
        ResponseElement("bme_H_perc", 2, scale=10),
        ResponseElement("bme_P_mmHg", 2, scale=10),
    ]),
    pcn.PCOMMAND_READ_LAST_ERR.name: _entry(pcn.PCOMMAND_READ_LAST_ERR, [
        ResponseElement("last_err", 2),
    ]),
    pcn.PCOMMAND_SET_THP_UPDATE_TIME.name: _entry(
        pcn.PCOMMAND_SET_THP_UPDATE_TIME, [
            ResponseElement("sent_thp_update_time_s", 2),
        ], struct.pack("<H", 60), read_only=False),
    pcn.PCOMMAND_REBOOT.name: _entry(pcn.PCOMMAND_REBOOT, [
        ResponseElement("reboot_response", 2),
    ], struct.pack("<H", 1), read_only=False),
}
BY_ID = {entry["val"]: entry for entry in esp32_commands.values()}


def pack16(value):
    """Pack an unsigned 16-bit integer, rejecting fractional/out-of-range values."""
    n = int(value)
    if isinstance(value, float) and value != n:
        raise ValueError("Expected an integer")
    if not 0 <= n <= 65535:
        raise ValueError("Expected a value from 0 through 65535")
    return struct.pack("<H", n)


def checksum(data):
    return sum(data) & 0xFFFF


def build_packet(command, payload=b"", ackbyte=ACK):
    body = bytes((int(ackbyte), int(command))) + bytes(payload or b"")
    if len(body) + 2 > 64:
        raise ValueError("Packet exceeds 64 bytes")
    return body + pack16(checksum(body))


def validate_response(raw, expected_command):
    """Validate a complete UDP reply and return the ACK body (without checksum)."""
    if len(raw) < 4:
        raise ProtocolError("Truncated UDP reply")
    if raw[0] == NACK:
        # The original RP2040 protocol uses a special unchecksummed NACK.
        if len(raw) != 4 or raw[2:] != b"\x00\x00":
            raise ProtocolError("Invalid NACK frame")
        raise NackError(raw[1])
    if raw[0] != ACK:
        raise ProtocolError("Invalid ACK byte")
    if raw[1] != int(expected_command):
        raise ProtocolError(f"Unexpected command in reply: {raw[1]}")
    if int.from_bytes(raw[-2:], "little") != checksum(raw[:-2]):
        raise ProtocolError("Invalid response checksum")
    return raw[:-2]


def parse_received(rec):
    """Decode a validated ACK body into a dictionary of response values."""
    if len(rec) < 2 or rec[0] != ACK:
        raise ProtocolError("Expected an ACK body")
    entry = BY_ID.get(rec[1])
    if entry is None:
        raise ProtocolError(f"Unknown reply command {rec[1]}")
    fields = entry["responses"]
    expected = 2 + sum(field.byte_number for field in fields)
    if len(rec) != expected:
        raise ProtocolError(f"Reply has {len(rec)} body bytes; expected {expected}")
    parsed = {}
    offset = 2
    for field in fields:
        parsed[field.name] = field.parse(rec, offset)
        offset += field.byte_number
    return parsed


def send_packet(sock, dest, port, timeout, command, command_payload_bytes=None,
                echo=False, ackbyte=ACK):
    """Send one UDP request; validate sender, ACK, command, checksum and length.

    Use only one outstanding request per socket. The legacy protocol does not
    have a transaction ID. There is deliberately no automatic retry.
    """
    timeout = float(timeout)
    if not 0 < timeout < float("inf"):
        raise ValueError("Timeout must be a positive finite number")
    destination = (socket.gethostbyname(dest), int(port))
    packet = build_packet(command, command_payload_bytes, ackbyte)
    if echo:
        print("Sent:    " + packet.hex(" "))
    sock.sendto(packet, destination)
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"No response from {destination} after {timeout:g} s")
        sock.settimeout(remaining)
        try:
            reply, sender = sock.recvfrom(4096)
        except socket.timeout as exc:
            raise TimeoutError(
                f"No response from {destination} after {timeout:g} s") from exc
        if sender != destination:
            continue
        if echo:
            print("Received: " + reply.hex(" "))
        body = validate_response(reply, command)
        parse_received(body)  # Reject malformed payloads before returning.
        return body


class ESP32Client:
    """Convenient importable interface. Each request uses a fresh UDP socket."""
    def __init__(self, dest=DEFAULT_DEST, port=DEFAULT_PORT, timeout=5.0, echo=False):
        self.dest = dest
        self.port = port
        self.timeout = timeout
        self.echo = echo

    def request(self, command, payload=b"", ackbyte=ACK):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            response = send_packet(sock, self.dest, self.port, self.timeout,
                                   command, payload, self.echo, ackbyte)
        return parse_received(response)

    def status(self):
        return self.request(pcn.PCOMMAND_STATUS)

    def uptime(self):
        return self.request(pcn.PCOMMAND_UPTIME)["uptime_s"]

    def read_bme_vals(self):
        return self.request(pcn.PCOMMAND_READ_BME_VALS)

    def read_last_err(self):
        return DeviceError(self.request(pcn.PCOMMAND_READ_LAST_ERR)["last_err"])

    def set_thp_update_time(self, seconds):
        payload = pack16(seconds)
        if not 1 <= int(seconds) <= MAX_UPDATE_S:
            raise ValueError(f"Update interval must be 1–{MAX_UPDATE_S} seconds")
        return self.request(pcn.PCOMMAND_SET_THP_UPDATE_TIME, payload)

    def reboot(self):
        return self.request(pcn.PCOMMAND_REBOOT, pack16(1))
