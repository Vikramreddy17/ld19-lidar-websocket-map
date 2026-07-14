"""
LD19 LiDAR -> WebSocket bridge with a persistent angle-binned map.

Reads raw UART packets from the LD19 (230400 baud), validates them with the
real CRC8 table from the LDROBOT datasheet, converts each of the 12
measurements per packet into a (angle, distance, intensity) triple using
linear interpolation between start_angle and end_angle, and folds them into
a persistent 720-bin (0.5 deg resolution) map. That map is what gets
streamed to the browser 20x/sec -- not a raw scattershot of whatever came in
last -- so the picture on screen is a stable, continuously refreshed floor
plan instead of a flickering point cloud.

Install deps:
    pip install pyserial websockets

Run:
    python server.py
Then open index.html in a browser.
"""

import asyncio
import json
import math
import threading
import time

import serial
import websockets

# ---------------------------------------------------------------------------
# Config -- tweak these for your setup
# ---------------------------------------------------------------------------
PORT = "COM7"          # e.g. "COM7" on Windows, "/dev/ttyUSB0" on Linux
BAUD_RATE = 230400
WS_HOST = "localhost"
WS_PORT = 8765

NUM_BINS = 720                 # 0.5 degree resolution around the full circle
BIN_STALE_SECONDS = 0.6        # drop a bin if it hasn't been refreshed in this long
MIN_INTENSITY = 10             # drop low-confidence returns (datasheet: ~200 typical for white target at 6m)
MIN_DISTANCE_MM = 120          # LD19 has a dead zone close to the housing -- points closer
                                # than this are almost always reflections off the sensor's
                                # own mount/bracket, not real objects. Raise further if you
                                # still see junk points hugging the center.
MAX_DISTANCE_MM = 12000        # datasheet max range

PACKET_LEN = 47                # 1 header + 1 verlen + 2 speed + 2 start_angle + 12*3 points + 2 end_angle + 2 ts + 1 crc

# ---------------------------------------------------------------------------
# CRC8 table (from the LDROBOT LD19/LD06 datasheet). Poly 0x4D, init 0x00.
# ---------------------------------------------------------------------------
CRC_TABLE = (
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25,
    0x8b, 0xc6, 0x11, 0x5c, 0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07,
    0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5, 0x1f, 0x52, 0x85, 0xc8,
    0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93,
    0x3d, 0x70, 0xa7, 0xea, 0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90,
    0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62, 0x97, 0xda, 0x0d, 0x40,
    0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04,
    0xaa, 0xe7, 0x30, 0x7d, 0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26,
    0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4, 0x7c, 0x31, 0xe6, 0xab,
    0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0,
    0x5e, 0x13, 0xc4, 0x89, 0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd,
    0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f, 0xca, 0x87, 0x50, 0x1d,
    0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67,
    0xc9, 0x84, 0x53, 0x1e, 0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45,
    0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7, 0x5d, 0x10, 0xc7, 0x8a,
    0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a, 0x06, 0x4b, 0x9c, 0xd1,
    0x7f, 0x32, 0xe5, 0xa8,
)


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


# ---------------------------------------------------------------------------
# Shared state (written by the serial thread, read by the asyncio broadcaster)
# ---------------------------------------------------------------------------
class LidarMap:
    def __init__(self, num_bins: int):
        self.num_bins = num_bins
        self.deg_per_bin = 360.0 / num_bins
        self.distance = [0] * num_bins       # mm, 0 = empty
        self.intensity = [0] * num_bins
        self.last_seen = [0.0] * num_bins     # time.time() of last update
        self.lock = threading.Lock()

        self.scan_speed_dps = 0.0             # degrees/sec, from the packet
        self.packets_ok = 0
        self.packets_bad = 0
        self.points_total = 0
        self.last_angle = 0.0                 # most recent start_angle seen (for sweep indicator)
        self.start_time = time.time()

    def bin_index(self, angle_deg: float) -> int:
        return int((angle_deg % 360.0) / self.deg_per_bin) % self.num_bins

    def update_point(self, angle_deg: float, dist_mm: int, inten: int):
        if inten < MIN_INTENSITY:
            return
        if dist_mm < MIN_DISTANCE_MM or dist_mm > MAX_DISTANCE_MM:
            return
        idx = self.bin_index(angle_deg)
        with self.lock:
            self.distance[idx] = dist_mm
            self.intensity[idx] = inten
            self.last_seen[idx] = time.time()
            self.points_total += 1

    def snapshot(self):
        """Return a compact list of [angle_deg, distance_mm, intensity] for
        bins that are still 'fresh', plus current stats."""
        now = time.time()
        out = []
        with self.lock:
            for i in range(self.num_bins):
                if self.distance[i] and (now - self.last_seen[i]) <= BIN_STALE_SECONDS:
                    angle = round(i * self.deg_per_bin, 1)
                    out.append([angle, self.distance[i], self.intensity[i]])
            stats = {
                "scan_speed_dps": round(self.scan_speed_dps, 1),
                "packets_ok": self.packets_ok,
                "packets_bad": self.packets_bad,
                "points_total": self.points_total,
                "uptime_s": round(now - self.start_time, 1),
                "sweep_angle": round(self.last_angle, 1),
            }
        return out, stats


lidar_map = LidarMap(NUM_BINS)


def angle_diff_forward(start_hd, end_hd):
    """Both args in hundredths of a degree (0..35999). Returns the forward
    (clockwise) difference, handling the 359.99 -> 0 wraparound."""
    if end_hd >= start_hd:
        return end_hd - start_hd
    return (36000 + end_hd) - start_hd


def parse_packet(packet: bytes):
    """Returns a list of (angle_deg, distance_mm, intensity) or [] if invalid."""
    if len(packet) != PACKET_LEN or packet[0] != 0x54 or packet[1] != 0x2C:
        return []

    received_crc = packet[46]
    if crc8(packet[:46]) != received_crc:
        lidar_map.packets_bad += 1
        return []

    speed = packet[2] | (packet[3] << 8)               # deg/sec
    start_angle_hd = packet[4] | (packet[5] << 8)      # hundredths of a degree
    end_angle_hd = packet[42] | (packet[43] << 8)

    step_hd = angle_diff_forward(start_angle_hd, end_angle_hd) / 11.0  # 12 points -> 11 gaps

    points = []
    offset = 6
    for i in range(12):
        dist = packet[offset] | (packet[offset + 1] << 8)
        inten = packet[offset + 2]
        angle_hd = (start_angle_hd + step_hd * i) % 36000
        points.append((angle_hd / 100.0, dist, inten))
        offset += 3

    lidar_map.packets_ok += 1
    lidar_map.scan_speed_dps = speed
    lidar_map.last_angle = start_angle_hd / 100.0
    return points


def read_serial_loop():
    """Runs in a background thread: syncs to the 0x54 0x2C header, reads
    fixed-length packets, validates + parses them, and folds the points
    into the shared LidarMap."""
    try:
        ser = serial.Serial(PORT, BAUD_RATE, timeout=1)
        print(f"Serial port {PORT} opened at {BAUD_RATE} baud.")
    except Exception as e:
        print(f"Could not open serial port {PORT}: {e}")
        print("Check the PORT constant at the top of server.py and that no other program has it open.")
        return

    buf = bytearray()
    while True:
        chunk = ser.read(256)
        if not chunk:
            continue
        buf.extend(chunk)

        # Scan the buffer for a valid header and try to pull out full packets.
        while True:
            idx = buf.find(b"\x54\x2c")
            if idx == -1:
                # No header found; keep only the last byte in case it's a
                # partial header split across reads.
                if len(buf) > 1:
                    del buf[:-1]
                break

            if idx > 0:
                del buf[:idx]

            if len(buf) < PACKET_LEN:
                break  # wait for more data

            packet = bytes(buf[:PACKET_LEN])
            del buf[:PACKET_LEN]

            for angle, dist, inten in parse_packet(packet):
                lidar_map.update_point(angle, dist, inten)


async def broadcast_lidar(websocket):
    print("Browser connected to LiDAR stream.")
    try:
        while True:
            bins, stats = lidar_map.snapshot()
            payload = json.dumps({"type": "scan", "bins": bins, "stats": stats})
            await websocket.send(payload)
            await asyncio.sleep(1 / 20)  # 20 Hz to the browser
    except websockets.exceptions.ConnectionClosed:
        print("Browser disconnected.")


async def main():
    threading.Thread(target=read_serial_loop, daemon=True).start()
    print(f"WebSocket server running on ws://{WS_HOST}:{WS_PORT}")
    print("Open index.html in your browser now.")
    async with websockets.serve(broadcast_lidar, WS_HOST, WS_PORT):
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
