# RAK Radar Relay Node (`rak_radar_relay_code`)

RUI3-based LoRa P2P slave/relay controller firmware for RAKwireless WisDuo modules (e.g., RAK3172 / STM32WLE5). It listens continuously for LoRa P2P control commands from the master node (`NEW_LORAWAN_RAK`), switches a relay output on `PA9`, persists the relay state in internal flash, and transmits an acknowledgment back over LoRa P2P.

## Project Structure

- [rak_radar_relay_code.ino](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/rak_radar_relay_code/rak_radar_relay_code/rak_radar_relay_code.ino) — Main Arduino/RUI3 sketch.

## Key Features

- **LoRa P2P Communication:** Configures the radio in LoRa P2P mode (`api.lora.nwm.get() != 0` switches and reboots into P2P mode) and stays in continuous receive mode (`api.lora.precv(65533)`).
- **Relay Control & Persistence:**
  - Receives command byte `111` (`0x6F`): sets `RELAY` (`PA9`) `HIGH`, stores `1` at flash offset `CMD_LOC` (`100`), and replies with `ACK_ONN`.
  - Receives command byte `100` (`0x64`): sets `RELAY` (`PA9`) `LOW`, stores `10` at flash offset `CMD_LOC` (`100`), and replies with `ACK_OFF`.
  - On boot, reads `CMD_LOC` from flash and restores `RELAY` `HIGH` if `prev_cmd == 1`.
- **Collision Avoidance & Retry:**
  - Registers a CAD callback (`registerPSendCADCallback`) and enables CAD on `api.lora.psend(packet_index, payload, true)`.
  - Applies a random backoff (`random(3000)` ms seeded from `analogRead(PB4) * 10`) before transmitting the ACK, retrying until `psend` succeeds.
- **Watchdog Protection:** Enables an 8000 ms hardware watchdog (`api.system.wdt.enable(8000)`), fed every 7000 ms by `RAK_TIMER_0`.

## LoRa P2P Radio Configuration

| Parameter | Value | RUI3 API / Variable |
| :--- | :--- | :--- |
| Frequency | `865000000` Hz (865.0 MHz) | `myFreq` / `api.lora.pfreq` |
| Spreading Factor | `7` (SF7) | `sf` / `api.lora.psf` |
| Bandwidth | `125` kHz | `bw` / `api.lora.pbw` |
| Coding Rate | `1` (`4/6` in RUI3; printed as `4/(cr+5)`) | `cr` / `api.lora.pcr` |
| Preamble Length | `8` symbols | `preamble` / `api.lora.ppl` |
| TX Power | `22` dBm | `txPower` / `api.lora.ptp` |

## Hardware & Pinout

| Signal | Pin | Description |
| :--- | :--- | :--- |
| `RELAY` | `PA9` | Digital output controlling the relay |
| Entropy Source | `PB4` | Analog input read for `randomSeed()` |
| Debug Serial | `Serial` | `115200` baud (`RAK_CUSTOM_MODE`) |
| Auxiliary Serial | `Serial1` | `9600` baud |

## Protocol Summary

1. Node boots, restores previous relay state from flash (`CMD_LOC = 100`), and enters continuous LoRa P2P RX (`65533`).
2. When `recv_cb` receives a packet, `rx_done` is set and `loop()` calls `Process_payload()`.
3. `Process_payload()` checks `rcv_data[0]`:
   - `111` (`0x6F`) → Relay ON, flash `= 1`, send `"ACK_ONN"`.
   - `100` (`0x64`) → Relay OFF, flash `= 10`, send `"ACK_OFF"`.
4. `uplink_routine()` waits `0–2999` ms and sends the 7-byte ASCII ACK via `api.lora.psend(..., true)`.

## Building & Flashing

1. Open [rak_radar_relay_code.ino](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/rak_radar_relay_code/rak_radar_relay_code/rak_radar_relay_code.ino) in the **Arduino IDE** with the **RAKwireless RUI3 STM32** board package installed.
2. Select your target RAK3172 / WisDuo board and COM port.
3. Compile and upload to the relay node.
4. Open Serial Monitor at `115200` baud to view P2P initialization, hex dumps of incoming frames, and ACK transmission status.
