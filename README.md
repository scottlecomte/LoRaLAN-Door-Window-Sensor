# LoRaLAN Door/Window Sensor (firmware, Phase 1)

MicroPython firmware for the custom ESP32-S3-MINI-1U board (rev C) with an Ebyte E22-900M22S
(SX1262) and an onboard 2x14 mm N/O glass reed switch. LoRa only (no Wi-Fi). It is a LoRaLAN
**client**: sensor only, no repeating, deep sleep between events.

Phase 1 scope: LoRa link, reed switch triggering, display in Home Assistant (flashed and working since 2026-12-04).
Phase 2 (2026-12-11): battery monitor. `bat_mv`, `bat_pct` and `vbus` ride in every Door and Heartbeat packet
(`BAT_ENABLED = True`, 3300..4100 mV linear `bat_pct`, same field names as the moisture nodes).

- `bat_mv` = 2 x V(GPIO1) (R10/R11 1M/1M, C9), trimmed mean of 16 calibrated `read_uv()` samples, read **once per wake** and reused for every packet of that wake.
- `vbus` = GPIO4 (VBUS_DET): 1 = USB present. While `vbus=1` the reading is the charger-loaded BAT+ node (up to ~4.2 V in CC/CV), not the resting cell voltage.
- There is **no charge-state bit**: MCP73831 STAT only drives LED D1 and the optional CHG_SENSE divider (R7/R8) is not fitted (GPIO5 floats). `vbus` is the closest thing.
- Cost: ~40 ms of ADC per wake plus the 2 M divider (about 2 uA constant at 4.1 V). Deep sleep behaviour is unchanged.

## Network identity

| item | value |
|---|---|
| node address (`CLIENT_ADDRESS`) | **18** (door/window test) |
| gateway (`SERVER_ADDRESS`) | **5** house Wi-Fi gateway, raw frames on `loralan/gateway5/rx` (2 = shop bridge) |
| radio | 915.0 MHz, BW125, CR4/5, SF7, preamble 8, CRC on, sync 0x12, 20 dBm |
| framing | RadioHead 4-byte header `[to, from, id, flags]`, ACK flag 0x80, ACK body `!` (same as the other nodes) |
| MQTT location | `loralan/door_window_test` (set by the gateway-side Node-RED flow, not by the sensor; not included in this repo) |

The sensor does not ACK anything (`acks=False`), it only waits for the gateway's ACK to its own frames.

## Packets (JSON, ~50 bytes)

- `{"type":"Door","node":18,"state":"open"|"closed"}` on every reed change (`"retry":true` if re-sent after a missed ACK; battery fields appear in Phase 2)
- `{"type":"Heartbeat","node":18,"state":"open"|"closed"}` every 6 h (`HEARTBEAT_S`), plus one with `"boot":true` on a cold boot

Reed: magnet present = contact closed = GPIO2 reads 0 = `closed`. Flip with `REED_CLOSED_LEVEL` if the magnet is mounted the other way round.

## Behaviour

1. Wake (reed edge via EXT1, or timer). Debounce the reed (`DEBOUNCE_MS`).
2. If the state changed (or a retry is pending), send a `Door` packet (up to 3 tries waiting for the gateway ACK, then retry on the next wake `RETRY_S` later, max `EVENT_OUTER_RETRIES`).
3. If a heartbeat is due, send `Heartbeat`.
4. Arm the wake pin for the **opposite** level (ESP32-S3 EXT1 can watch only one level: pin low -> wake on high, pin high -> wake on low), re-read the reed once more in case it moved during TX, then deep sleep until the next edge or the heartbeat timer.

State (last reed state, packet id, pending retry, last heartbeat) survives deep sleep in RTC memory. NSS/NRST/RXEN are held through deep sleep.

## Pins (rev C)

| function | GPIO | | function | GPIO |
|---|---|---|---|---|
| reed SW3 (4.7 M pull-up R9, no internal pull) | 2 | | E22 SCK / MOSI / MISO | 8 / 9 / 11 |
| E22 NSS | 10 | | E22 NRST / BUSY / DIO1 | 12 / 13 / 14 |
| E22 RXEN (high in RX, low in TX/sleep) | 7 | | VBAT_ADC (Phase 2) | 1 |
| VBUS_DET | 4 | | CHG_SENSE (Phase 2) | 5 |

DIO2 drives TXEN on the module (`SetDIO2AsRfSwitchCtrl`); the TCXO is powered from DIO3 (1.8 V, `TCXO_MV`).

## Files

| file | purpose |
|---|---|
| `main.py` | the application (reed, RTC state, TX, deep sleep, debug loop) |
| `boot.py` | comment-only, no delay |
| `config.py` | all settings (see below) |
| `sx1262_ulora.py` | ulora-style wrapper over the MicroPython `lora-sx126x` driver, E22 pins + RF switch, `tx_enabled` guard |
| `lib/lora/*` | the official MicroPython `lora-sx126x` driver (same copy as the moisture/gate/Tap nodes) |
| `secrets.example.py` | copy to `secrets.py` on the board for per-board overrides (git-ignored; no real secrets exist, the sensor has no Wi-Fi/MQTT login) |
| `tests/test_door.py` | host unit tests with mocked MicroPython modules |
| `homeassistant/` | DRAFT HA MQTT config (not applied) |

## Config knobs (`config.py`, overridable in `secrets.py`)

| name | default | meaning |
|---|---|---|
| `TX_ENABLED` | `True` | master TX switch. **False** = radio still initialises, reed changes are printed as `TX disabled, would send ...`, nothing is ever transmitted. Use for bench tests. |
| `CLIENT_ADDRESS` / `SERVER_ADDRESS` | 18 / 5 | node and gateway |
| `RF95_FREQ` | 915.0 | MHz. Calibration offset goes here (see notes) |
| `RF95_POW` | 20 | dBm (module max 22) |
| `TCXO_MV` | 1800 | DIO3 TCXO supply. Set 0 only if init fails with a TCXO error |
| `REED_CLOSED_LEVEL` | 0 | pin level meaning closed |
| `HEARTBEAT_S` | 21600 | slow heartbeat |
| `DEBUG_AWAKE` | False | force the awake debug loop on battery |
| `DEBUG_AWAKE_ON_VBUS` | True | awake debug loop whenever GPIO4 (VBUS_DET) is high, i.e. on USB |
| `BOOT_GRACE_S` | 8 | cold-boot window to hit Ctrl-C for the REPL |

## Flashing with Thonny

The board already runs MicroPython (ESP32-S3). **Do not** re-flash the interpreter; only copy files.

1. Thonny > Run > Configure interpreter: *MicroPython (ESP32)*, port = the board's USB serial (macOS `/dev/cu.usbmodem1101`). Stop any running program (Ctrl-C).
2. View > Files. For each of `main.py`, `boot.py`, `config.py`, `sx1262_ulora.py`: right-click on the local file > *Upload to /*.
3. Create `/lib/lora` on the board and upload `lib/lora/*.py` into it (`__init__.py`, `modem.py`, `sx126x.py`, `sync_modem.py`).
4. Optional per-board overrides: copy `secrets.example.py` to the board as `secrets.py` and edit.
5. Press RESET (or Ctrl-D). On USB power the board runs the awake debug loop, so the console stays alive.
   Deep sleep drops native USB, so on battery the REPL disappears. To get in again: unplug/replug USB or press RESET and hit **Ctrl-C within 8 s**.
   From the REPL: `import main; main.start()` runs the node.

## Notes and caveats

- **Antenna / J3 / R14:** this E22-900M22S is the IPEX variant and the antenna is on the module's own jack. The board still has R14 populated with J3 empty; the design docs say J3/R14 should be DNP when an IPEX-equipped module is used, so there may be a short unterminated stub (slight loss/mismatch). Harmless for bring-up; remove R14 for the final build.
- **Frequency calibration:** the garage board's crystal ran ~45 kHz high. If this one shows poor RSSI/SNR or a large offset against the gateway, tune `RF95_FREQ` (e.g. 915.0 +/- 0.045).
- **TCXO:** the module's TCXO is fed from DIO3 at 1.8 V. If radio init fails with a TCXO/calibration error, try `TCXO_MV = 0` (XTAL).
- **VBUS_DET (GPIO4):** the USB-powered auto-debug mode assumes GPIO4 reads high on USB. Not verified on hardware. If it misbehaves set `DEBUG_AWAKE = True` or `DEBUG_AWAKE_ON_VBUS = False` in `secrets.py`.
- **Debug mode airtime:** with TX on, the awake USB debug loop sends a Heartbeat every `DEBUG_HEARTBEAT_S` (60 s), so a bench unit on USB reports often. Fine for testing.


## Home Assistant drafts

See `homeassistant/`. The Node-RED flow that turns gateway frames into these MQTT topics is not included in this repo.

- Retained topics: `loralan/door_window_test/sensor/state` (`open`/`closed`), `.../sensor/last_change`, `.../status/{node,type,state,boot,rssi,snr,packet_id,timestamp,last_seen,availability}`, `.../status` (JSON).
- HA: discovery creates `binary_sensor.door_window_test_door` (device class door, ON = open) plus last change / last seen / RSSI / SNR sensors. Heartbeats re-publish the state, so `expire_after` 7 h is safe with the 6 h heartbeat.
