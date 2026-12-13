import argparse
import asyncio
import base64
import math
import socket
import struct
import time
from urllib.parse import parse_qs, urlparse

# Global CLI configuration
STREAM_MODE = "bulk"
BYTE_DELAY = 0.005
HEADER_DELAY = 0.200
FRAME_INTERVAL = 1.0
EXPECTED_TOKEN = None

start_time = time.time()
base_energy_wh = 1250000


def crc16_x25(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc ^ 0xFFFF


def wrap_sml_message(body_no_crc: bytes) -> bytes:
    crc = crc16_x25(body_no_crc)
    # Inner message CRC uses big-endian (>H)
    return body_no_crc + b"\x63" + struct.pack(">H", crc) + b"\x00"


def build_sml_frame(power_watts: int, total_import_wh: int) -> bytes:
    header = bytes.fromhex("1B1B1B1B01010101")

    # 1. SML_PublicOpen.Res
    msg_open_raw = bytes.fromhex(
        "7605000000016200620072630101760101070000000000000B06454D480102030405060101"
    )
    msg_open = wrap_sml_message(msg_open_raw)

    # 2. SML_GetList.Res
    import_hex = struct.pack(">q", total_import_wh * 10).hex()
    power_hex = struct.pack(">i", power_watts).hex()

    msg_list_raw = bytes.fromhex(
        "76050000000262006200726307017701"
        "0B06454D48010203040506"  # Server ID
        "070100620AFFFF"  # List Name
        "7262016500000001"  # ActSensorTime
        "72"  # ValList (2 entries)
        # Entry 1: OBIS 1-0:1.8.0*255 (Total Import)
        "77070100010800FF"
        "6500000182"
        "01"
        "621E"  # Unit: Wh
        "52FF"  # Scaler: -1
        "59" + import_hex + "01"
        # Entry 2: OBIS 1-0:16.7.0*255 (Active Power)
        "77070100100700FF"
        "01"
        "01"
        "621B"  # Unit: W
        "5200"  # Scaler: 0
        "55" + power_hex + "01"
        "0101"
    )
    msg_list = wrap_sml_message(msg_list_raw)

    # 3. SML_PublicClose.Res
    msg_close_raw = bytes.fromhex("76050000000362006200726302017101")
    msg_close = wrap_sml_message(msg_close_raw)

    body = msg_open + msg_list + msg_close

    padding_len = (4 - (len(body) % 4)) % 4
    padding = b"\x00" * padding_len

    end_marker = bytes.fromhex("1B1B1B1B1A") + bytes([padding_len])
    frame_no_crc = header + body + padding + end_marker

    # Outer SML transport frame CRC uses little-endian (<H)
    frame_crc = crc16_x25(frame_no_crc)
    # Add 4 leading 0x00 sync bytes
    return b"\x00\x00\x00\x00" + frame_no_crc + struct.pack("<H", frame_crc)


def generate_next_payload() -> tuple[bytes, int, int]:
    elapsed = time.time() - start_time
    current_watts = int(1200 + 1000 * math.sin(elapsed / 10.0))
    current_energy_wh = base_energy_wh + int((elapsed / 3600.0) * 1200)

    sml_payload = build_sml_frame(current_watts, current_energy_wh)

    unexpected_header = b""
    unexpected_tail = b""
    sync_bytes = b"\x00\x00\x00\x00"

    pure_sml = sml_payload[4:] if sml_payload.startswith(b"\x00\x00\x00\x00") else sml_payload
    full_payload = sync_bytes + unexpected_header + pure_sml + unexpected_tail

    return full_payload, current_watts, current_energy_wh


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
    addr = writer.get_extra_info("peername")

    sock = writer.get_extra_info("socket")
    if sock is not None:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    try:
        request_data = await reader.readuntil(b"\r\n\r\n")
        header_lines = request_data.decode(errors="ignore").splitlines()
        request_line = header_lines[0]
        parts = request_line.split(" ")
        raw_url = parts[1] if len(parts) > 1 else "/"

        # Parse HTTP headers (case-insensitive)
        headers = {}
        for line in header_lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        auth_header = headers.get("authorization", "")
        print(f"[REQUEST] {addr} -> {request_line} | Auth: {auth_header or '<none>'}")

        # Verify Bearer token if EXPECTED_TOKEN is configured
        if EXPECTED_TOKEN:
            expected_bearer = f"Bearer {EXPECTED_TOKEN}"
            basic_b64 = base64.b64encode(f":{EXPECTED_TOKEN}".encode()).decode()
            expected_basic = f"Basic {basic_b64}"            
            if auth_header not in (expected_bearer, expected_basic):
                print(f"[401 UNAUTHORIZED] Got '{auth_header}'")
                writer.write(b"HTTP/1.1 401 Unauthorized\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                await writer.drain()
                return

        parsed_url = urlparse(raw_url)
        path = parsed_url.path
        query_params = parse_qs(parsed_url.query)
        node_id = query_params.get("node_id", ["1"])[0]

        #if path not in ("/data.json", "/node_data.json"):
        if path not in ("/node_data.json",):
            writer.write(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
            await writer.drain()
            return

        response_headers = (
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: application/octet-stream\r\n"
            "Connection: keep-alive\r\n"
            "Cache-Control: no-cache\r\n"
            "\r\n"
        )
        writer.write(response_headers.encode("ascii"))
        await writer.drain()

        await asyncio.sleep(HEADER_DELAY)

        frame_count = 0
        while True:
            frame_count += 1
            full_payload, current_watts, current_energy_wh = generate_next_payload()

            print(
                f"[200 OK | Frame #{frame_count}] {path}?node_id={node_id} -> "
                f"{len(full_payload)}B | {current_watts}W | {current_energy_wh/1000:.3f}kWh"
            )

            if STREAM_MODE == "byte":
                for i in range(len(full_payload)):
                    writer.write(full_payload[i : i + 1])
                    await writer.drain()
                    if BYTE_DELAY > 0:
                        await asyncio.sleep(BYTE_DELAY)
            else:
                writer.write(full_payload)
                await writer.drain()

            await asyncio.sleep(FRAME_INTERVAL)

    except (asyncio.IncompleteReadError, ConnectionResetError, BrokenPipeError):
        print(f"[DISCONNECT] Client {addr} hat die Verbindung getrennt.")
    finally:
        writer.close()
        try:
            await writer.wait_closed()
        except Exception:
            pass


async def main(port: int):
    server = await asyncio.start_server(handle_client, "0.0.0.0", port)
    print(
        f"Starting Tibber Emulator in '{STREAM_MODE}' mode "
        f"(byte-delay: {BYTE_DELAY}s, header-delay: {HEADER_DELAY}s) on port {port}..."
    )
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Tibber Pulse SML Emulator")
    parser.add_argument(
        "--mode",
        choices=["bulk", "byte"],
        default="bulk",
        help="Transmission mode: 'bulk' (all at once) or 'byte' (byte by byte)",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=0.005,
        help="Delay in seconds between bytes in 'byte' mode (default: 0.005s)",
    )
    parser.add_argument(
        "--port", type=int, default=80, help="HTTP port (default: 80)"
    )

    parser.add_argument(
        "--token",
        type=str,
        default=None,
        help="Optional Bearer token for Authorization header (default: None)",
    )

    args = parser.parse_args()
    STREAM_MODE = args.mode
    BYTE_DELAY = args.delay
    EXPECTED_TOKEN = args.token

    try:
        asyncio.run(main(args.port))
    except KeyboardInterrupt:
        print("\nServer stopped.")
