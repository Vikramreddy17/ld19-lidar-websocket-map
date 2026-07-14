# LD19 LiDAR WebSocket Bridge & Radar Map

A high-performance, real-time bridge and radar visualizer for the **LDROBOT LD19 LiDAR** sensor. This project reads raw UART telemetry from the LiDAR, validates packets with hardware-accurate CRC8 verification, processes and interpolates measurements into a persistent 720-bin map, and streams the data over WebSockets to a futuristic HTML5 canvas radar interface.

By mapping raw distance values into persistent angular bins, the visualizer projects a stable, flicker-free floorplan instead of a volatile point cloud.

---

## 🖥️ User Interface & Visualizer

Here is the system in action, demonstrating the clean layout, dynamic rendering, and active states:

<p align="center">
  <img src="assets/live_scan.png" alt="LD19 Live Scan Map Interface" width="800"/><br/>
  <b>Figure 1: Live Radar Scanning Dashboard</b>
</p>

> [!NOTE]
> **About this View**: The image above shows an active live-scan session. The green laser sweeping beam is synchronized with the physical LiDAR sensor. Raw measurements are clustered, and closest objects are outlined with orange proximity circles numbered 1–6 (visible on the top-left). Real-time telemetry (6358 Points/Second, 3571°/s rotation speed, packet statistics, and uptime) is projected onto the HUD.

<br/>

<p align="center">
  <img src="assets/connecting.png" alt="LD19 LiDAR Connection State" width="800"/><br/>
  <b>Figure 2: Visualizer Standby / Connection Setup State</b>
</p>

> [!NOTE]
> **About this View**: This interface is shown when the HTML5 Canvas client is launched but has not yet connected to the Python WebSocket backend (`server.py`). The status indicator glows red (`CONNECTING...`), and the UI displays default parameters (e.g. 10m range, 100 min intensity) while waiting for the telemetry stream to begin.

---

## ⚡ Key Features

* **Real-time UART Parsing**: Reads raw serial telemetry at `230400` baud in a high-priority background thread.
* **CRC8 Data Integrity**: Full implementation of the datasheet-spec CRC8 checksum validation to reject corrupted frames.
* **Angular Binning (Persistent Map)**: Folds points into a 720-bin map ($0.5^\circ$ resolution). Bins degrade gracefully over time to ensure smooth updates without old ghost reflections.
* **High-Speed WebSocket Server**: Streams the compiled angular map 20 times per second to prevent network congestion.
* **Retro-Futuristic Radar HUD**:
  * Phosphor-glow persistence trails using Canvas alpha clearing.
  * Sweep-beam angle indicator synchronized with the laser's physical position.
  * Dynamic range rings and multi-unit scaling.
  * Real-time telemetry overlay (Points Per Second, scan speed, packet status, uptime).
* **Object Proximity Clustering**: Groups adjacent data points into spatial clusters, highlighting closest obstacles and identifying their relative distance and heading.

---

## 🏗️ Architecture Flow

```mermaid
graph TD
    A[LD19 LiDAR Hardware] -->|Raw UART @ 230400 baud| B(server.py)
    B -->|Thread 1: Serial Loop| C{Sync Header 0x54 0x2C}
    C -->|Yes| D[Read 47-Byte Packet]
    D -->|Validate| E[CRC8 Checksum]
    E -->|Pass| F[Linear Angle Interpolation]
    F -->|Insert / Update| G[(Persistent LidarMap: 720 Bins)]
    B -->|Thread 2: asyncio WS Server| H[Broadcast Loop @ 20Hz]
    G -.->|Snapshot / Filter Stale| H
    H -->|JSON Websocket Stream| I[index.html Browser Client]
    I -->|HTML5 Canvas| J[Draw Radar Grid & Persistent Trails]
    I -->|Clustering Logic| K[Highlight Detected Objects / Obstacles]
```

---

## 🔌 Hardware Setup

1. Connect the **LD19 LiDAR** to your PC using a USB-to-UART adapter.
2. Identify the active serial port:
   * **Windows**: `COM3`, `COM7`, etc. (Check Device Manager)
   * **Linux**: `/dev/ttyUSB0` or `/dev/ttyACM0`
3. Ensure your user has permissions to access the serial port (on Linux, run `sudo usermod -a -G dialout $USER` and log back in).

---

## 🚀 Getting Started

### 1. Install Dependencies

You'll need Python 3.8+ and two lightweight packages:

```bash
pip install pyserial websockets
```

### 2. Configure the Port

Open [server.py](file:///C:/Users/vikra/.gemini/antigravity-ide/scratch/ld19-lidar-websocket-map/server.py) and update the `PORT` variable with your hardware port:

```python
PORT = "COM7"  # Update with your COM/ttyUSB port
```

### 3. Run the Server

Start the WebSocket bridge:

```bash
python server.py
```

### 4. View the Radar UI

Simply open [index.html](file:///C:/Users/vikra/.gemini/antigravity-ide/scratch/ld19-lidar-websocket-map/index.html) directly in any modern web browser. The visualizer will automatically connect to `ws://localhost:8765` and begin displaying the live map.

---

## 🎛️ Control Panel Features

* **Range Slider**: Adjust the visualization range dynamically (from 1 meter up to 12 meters).
* **Min Intensity Slider**: Filter out low-confidence laser reflections (e.g. ambient light interference, dark objects).
* **Flip Button**: Mirros the X-axis of the radar to match your sensor's physical mounting orientation (upright vs. inverted).
* **Pause / Resume**: Freeze the canvas to analyze a specific frame.
* **Clear**: Wipe the visual persistence buffer.

---

## 📄 Protocol Reference

For custom packet processing, the LD19 uses 47-byte frames structured as follows:

| Offset | Size (Bytes) | Field Name | Description |
|---|---|---|---|
| `0` | 1 | Header | Fixed start byte (`0x54`) |
| `1` | 1 | VerLen | Version and length information (`0x2C`) |
| `2` | 2 | Speed | Rotation speed in degrees per second (little-endian) |
| `4` | 2 | Start Angle | Starting angle in hundredths of a degree (0..35999) |
| `6` | 36 | Point Data | 12 measurement points (3 bytes each: 2B Distance, 1B Intensity) |
| `42` | 2 | End Angle | Ending angle in hundredths of a degree (0..35999) |
| `44` | 2 | Timestamp | Data collection timestamp (wraps at 30000ms) |
| `46` | 1 | CRC8 | Packet validation checksum |
