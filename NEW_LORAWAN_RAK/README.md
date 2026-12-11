# NEW_LORAWAN_RAK (STM32WLE5 Dual-Mode LoRaWAN + LoRa P2P Radar/Modbus Node)

STM32CubeIDE firmware for the **STM32WLE5CCUX** (RAK3172) that combines **LoRaWAN** telemetry/remote configuration (region `IN865`, Class C, OTAA) with **LoRa P2P** (`SubGHz_Phy`) control of a remote relay node (`rak_radar_relay_code`). It reads radar/Modbus data over RS-485 (`USART1`) and automatically triggers the remote relay when measurements cross configured thresholds.

## Project Structure

- [Core/Src/main.c](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/Core/Src/main.c) — MCU initialization, flash read/write/erase helpers (`FLASH_PAGE_ADDRESS = 0x08037800`), RS-485 Modbus polling (`meter_data()`), `Radar_Init()`, and mode selection (`Lp2p` bit at `P2P_NVMCONFIGLOC`).
- [Core/Inc/main.h](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/Core/Inc/main.h) — Pin definitions, flash offset map, and Modbus/device configuration structs (`mlist`, `deviceIDList`).
- [LoRaWAN/App/lora_app.c](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/LoRaWAN/App/lora_app.c) & [lora_app.h](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/LoRaWAN/App/lora_app.h) — LoRaWAN application state machine, downlink command parser (`recvdataprocess()`), uplink packaging (`SendTxData()`, `sendACKstatus()`), threshold evaluation (`send_cmd()`), and `LoRaWAN_DeInit()`.
- [LoRaWAN/App/subghz_phy_app.c](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/LoRaWAN/App/subghz_phy_app.c) & [subghz_phy_app.h](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/LoRaWAN/App/subghz_phy_app.h) — LoRa P2P (`PingPong_Process()`) state machine, RSSI channel sensing/CSMA backoff, ACK handling (`ACK_ONN`, `ACK_OFF`), 60s timeout fallback (`Timeout_switch_lorawan()`), and `switch_lorawan()`.
- [Core/Src/modbus_crc.c](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/Core/Src/modbus_crc.c) & [Core/Inc/modbus_crc.h](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK/Core/Inc/modbus_crc.h) — Modbus RTU CRC-16 calculation.

## Hardware & Peripherals

| Interface | Pins | Configuration | Purpose |
| :--- | :--- | :--- | :--- |
| `USART1` (RS-485) | `PB6` (TX), `PB7` (RX), `PA1` (`RS485_DE`) | `9600` baud, 8N1 | Radar / Modbus RTU communication (`HAL_UARTEx_ReceiveToIdle_IT`) |
| `USART2` (Debug) | — | `115200` baud, 8N1 | `printf` / `APP_LOG` serial console |
| RF Switch | `PB8` (`RF_SW_CTRL1`), `PC13` (`RF_SW_CTRL2`), `PB12` (`FREQ_HIGH`) | GPIO | Sub-GHz RF front-end control |
| `RNG` / `RTC` / `DMA` | Internal | Enabled | Random backoff delays, LoRaWAN timers, UART TX DMA |

## Operating Modes & Workflow

1. **Boot Mode Selection (`main.c`):**
   - Reads `Lp2p` from flash (`FLASH_PAGE_ADDRESS + P2P_NVMCONFIGLOC`).
   - If `Lp2p != 1`: initializes **LoRaWAN** (`MX_LoRaWAN_Init()`) and puts the radar into query mode (`Radar_Init()`).
   - If `Lp2p == 1`: initializes **LoRa P2P** (`MX_SubGHz_Phy_Init()`).
2. **LoRaWAN Mode:**
   - Joins via OTAA (`IN865`, Class C, `APP_TX_DUTYCYCLE = 60000` ms).
   - Polls configured Modbus/radar registers, validates CRC-16, and uploads readings on `LORAWAN_USER_APP_PORT` (`2`).
   - Evaluates `modbus_data` in `send_cmd()` against stored thresholds:
     - `modbus_data > ON_trigger` and `status != 211` → stores `P2P_CMD = 111`, sets `Lp2p = 1`, deinitializes LoRaWAN, and switches to P2P mode.
     - `modbus_data < OFF_trigger` and `status != 200` → stores `P2P_CMD = 100`, sets `Lp2p = 1`, deinitializes LoRaWAN, and switches to P2P mode.
3. **LoRa P2P Mode:**
   - Performs RSSI carrier sense (`-80` dBm threshold, up to 5 trials) and transmits `111` (ON) or `100` (OFF) to `rak_radar_relay_code`.
   - Waits for `"ACK_ONN"` (stores `211` in `ACK_CMD`) or `"ACK_OFF"` (stores `200` in `ACK_CMD`), or times out after `60000` ms (`Lorawan_To`, storing `204` in `ACK_CMD`).
   - Clears `Lp2p` (`22`) and switches back to LoRaWAN mode (`switch_lorawan()`).

## LoRaWAN Downlink Commands (`recvdataprocess`)

| Command ID | Constant | Description |
| :--- | :--- | :--- |
| `1` | `ADDMETER` | Add/update meter register configuration |
| `2` | `DUTYCYCLE` | Set uplink periodicity (`Tx_time * 10` seconds) |
| `3` | `ADDBAUDRATE` | Store RS-485 baudrate setting & reboot |
| `4` | `ADDPARITY` | Store RS-485 parity setting & reboot |
| `5` | `ADDMETERID` | Map device IDs to meter IDs |
| `6` | `FLASHERASE` | Erase stored configuration flash & reboot |
| `7` | `Lora_P2P` | Manually switch to P2P mode with relay command (`lp2p_en`, `switch_M`) |
| `8` | `Set_threshould` | Set 16-bit `Max_Threshould` (OFF) and `Min_Threshould` (ON) |
| `9` | `Reboot` | Trigger `NVIC_SystemReset()` |

## Building & Flashing

1. Open the project folder [NEW_LORAWAN_RAK/NEW_LORAWAN_RAK](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/NEW_LORAWAN_RAK) in **STM32CubeIDE**.
2. Build the `Debug` configuration (produces `Debug/NEW_LORAWAN_RAK.elf`, `.bin`, `.hex`).
3. Flash to the STM32WLE5CCUX target using ST-Link / `NEW_LORAWAN_RAK Debug.launch`.

> [!NOTE]
> See [UPDATES_NEEDED.md](file:///c:/Users/santo/OneDrive/Desktop/BIPL_Project/NEW_LORAWAN_RAK/UPDATES_NEEDED.md) for required modifications to align `NEW_LORAWAN_RAK` with the updated `rak_radar_relay_code` firmware.
