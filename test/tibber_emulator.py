import argparse
import math
import struct
import time
from flask import Flask, Response, request

app = Flask(__name__)

# Global CLI configuration
STREAM_MODE = "bulk"
BYTE_DELAY = 0.005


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
    # Add 4 leading 0x00 sync bytes to help the state machine reset cleanly between HTTP polls
    return b"\x00\x00\x00\x00" + frame_no_crc + struct.pack("<H", frame_crc)


start_time = time.time()
base_energy_wh = 1250000


def generate_byte_stream(payload: bytes, delay: float):
    """Generator that yields the payload one byte at a time."""
    for i in range(len(payload)):
        yield payload[i : i + 1]
        if delay > 0:
            time.sleep(delay)


#@app.route("/node_data.json")
@app.route("/data.json")
def serve_tibber_sml():
    node_id = request.args.get("node_id", "1")
    elapsed = time.time() - start_time
    current_watts = int(1200 + 1000 * math.sin(elapsed / 10.0))
    current_energy_wh = base_energy_wh + int((elapsed / 3600.0) * 1200)

    sml_payload = build_sml_frame(current_watts, current_energy_wh)
    
    unexpected_header = b"\x66\x38\x0d\x0a"
    
    unexpected_tail = b"\x0d\x0a\x30\x0d\x0a\x0d\x0a"
    
    sync_bytes = b"\x00\x00\x00\x00"
    
    pure_sml = sml_payload[4:] if sml_payload.startswith(b"\x00\x00\x00\x00") else sml_payload
    
    full_payload = sync_bytes + unexpected_header + pure_sml + unexpected_tail

    print(
        f"[200 OK] {request.path}?node_id={node_id} -> {len(full_payload)}B (inkl. Fake-HTTP-Bytes) | {current_watts}W | {current_energy_wh/1000:.3f}kWh"
    )

    headers = {"Content-Length": str(len(full_payload))}

    if STREAM_MODE == "byte":
        return Response(
            generate_byte_stream(full_payload, BYTE_DELAY),
            status=200,
            mimetype="application/octet-stream",
            headers=headers
        )

    return Response(
        full_payload, status=200, mimetype="application/octet-stream", headers=headers
    )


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

    args = parser.parse_args()
    STREAM_MODE = args.mode
    BYTE_DELAY = args.delay

    print(
        f"Starting Tibber Emulator in '{STREAM_MODE}' mode (delay: {BYTE_DELAY}s) on port {args.port}..."
    )
    # threaded=True prevents slow byte streams from blocking concurrent requests
    app.run(host="0.0.0.0", port=args.port, debug=False, threaded=True)

