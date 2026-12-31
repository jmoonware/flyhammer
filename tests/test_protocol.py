"""Run with python3 -m unittest discover -s tests -v."""
import socket
import struct
import threading
import unittest
from esp32xface import (
    ACK, NACK, DeviceError, ESP32Client, NackError, ProtocolError,
    build_packet, checksum, pack16, parse_received, pcn, validate_response,
)
from pclient import command_by_name


class ProtocolTests(unittest.TestCase):
    def test_golden_requests(self):
        self.assertEqual(build_packet(pcn.PCOMMAND_STATUS), bytes.fromhex("06010700"))
        self.assertEqual(build_packet(pcn.PCOMMAND_SET_THP_UPDATE_TIME, pack16(60)),
                         bytes.fromhex("06063c004800"))
        self.assertEqual(build_packet(pcn.PCOMMAND_REBOOT, pack16(1)),
                         bytes.fromhex("060701000e00"))

    def test_golden_bme_response(self):
        body = bytes.fromhex("0603c9ff e701 b11d")
        raw = body + pack16(checksum(body))
        decoded = parse_received(validate_response(raw, pcn.PCOMMAND_READ_BME_VALS))
        self.assertEqual(decoded, {"bme_T_C": -5.5, "bme_H_perc": 48.7,
                                   "bme_P_mmHg": 760.1})

    def test_status(self):
        body = bytes((ACK, 1)) + struct.pack("<II9s", 123456, 42, b"1.0.0")
        self.assertEqual(parse_received(body), {
            "uptime_s": 123456, "packet_count": 42, "version": "1.0.0"})

    def test_bad_checksum(self):
        with self.assertRaises(ProtocolError):
            validate_response(bytes.fromhex("06010701"), 1)

    def test_bad_length(self):
        with self.assertRaises(ProtocolError):
            parse_received(bytes((ACK, 2, 1)))

    def test_bad_command(self):
        with self.assertRaises(ProtocolError):
            validate_response(build_packet(3), 2)

    def test_nack(self):
        with self.assertRaises(NackError) as ctx:
            validate_response(bytes((NACK, 7, 0, 0)), 3)
        self.assertEqual(ctx.exception.code, 7)

    def test_range(self):
        client = ESP32Client()
        for value in (0, -1, 3601, 65536, 1.5):
            with self.assertRaises(ValueError):
                client.set_thp_update_time(value)

    def test_name_resolution(self):
        self.assertEqual(command_by_name("status")["val"], 1)
        with self.assertRaises(ValueError):
            command_by_name("read")


class LoopbackTests(unittest.TestCase):
    def test_all_commands(self):
        responses = {
            1: struct.pack("<II9s", 500, 1, b"1.0.0"),
            2: struct.pack("<I", 501),
            3: struct.pack("<hHH", -55, 487, 7601),
            4: struct.pack("<H", 0x0042),
            6: struct.pack("<H", 120),
            7: struct.pack("<H", 1),
        }
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
            server.bind(("127.0.0.1", 0))
            server.settimeout(3)
            captured = []
            failures = []

            def serve():
                try:
                    for _ in responses:
                        request, sender = server.recvfrom(64)
                        command = request[1]
                        captured.append(request)
                        self.assertEqual(request, build_packet(command, request[2:-2]))
                        server.sendto(build_packet(command, responses[command]), sender)
                except Exception as exc:
                    failures.append(exc)

            worker = threading.Thread(target=serve, daemon=True)
            worker.start()
            client = ESP32Client("127.0.0.1", server.getsockname()[1], timeout=1)
            self.assertEqual(client.status()["packet_count"], 1)
            self.assertEqual(client.uptime(), 501)
            self.assertEqual(client.read_bme_vals()["bme_P_mmHg"], 760.1)
            self.assertEqual(client.read_last_err(),
                             DeviceError.ERR_BME_READ | DeviceError.ERR_WATCHDOG_RESET)
            self.assertEqual(client.set_thp_update_time(120)["sent_thp_update_time_s"], 120)
            self.assertEqual(client.reboot()["reboot_response"], 1)
            worker.join(timeout=3)
            self.assertFalse(worker.is_alive())
            self.assertFalse(failures, failures)
            self.assertEqual(captured[-2], build_packet(6, pack16(120)))
            self.assertEqual(captured[-1], build_packet(7, pack16(1)))

    def test_timeout(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
            server.bind(("127.0.0.1", 0))
            client = ESP32Client("127.0.0.1", server.getsockname()[1], timeout=0.02)
            with self.assertRaises(TimeoutError):
                client.uptime()


if __name__ == "__main__":
    unittest.main()
