# LoRaLAN door / window sensor: custom ESP32-S3-MINI-1U board (rev C) with an
# Ebyte E22-900M22S (SX1262) module and an onboard glass reed switch. MicroPython.
# Battery-powered LoRaLAN client: sensor only, NO repeating, deep sleep between events.
#
# Per-board values (address, gateway, TX switch, ...) can also go in an optional
# secrets.py on the board (never committed); see secrets.example.py. Anything set
# there wins over the defaults below.

# --- Radio: Ebyte E22-900M22S on the ESP32-S3 (GPIO numbers) ---------------
# Pins are in sx1262_ulora.PINS["e22"]:
#   SCK 8, MOSI 9, NSS 10, MISO 11, NRST 12, BUSY 13, DIO1 14, RXEN 7
# DIO2 drives TXEN on the module (SetDIO2AsRfSwitchCtrl). RXEN (GPIO7) is high in RX,
# low in TX and in deep sleep. The module's TCXO is powered from DIO3.
BOARD = "e22"

# LoRa channel. Must match the gateway (915 MHz, BW125, CR4/5, SF7, sync word 0x12).
RF95_FREQ = 915.0   # MHz. If this board's crystal/TCXO is off, calibrate here (see README).
RF95_POW = 20       # dBm, same as the other LoRaLAN nodes (module max is 22)
TCXO_MV = 1800      # DIO3 TCXO supply in mV. Set 0 only if init fails with a TCXO error.

# Master TX switch. False = the radio is still initialised (standby / RX) but NOTHING
# is ever transmitted; reed changes are printed as "would send". Use it for bench tests.
TX_ENABLED = True

# This node and its gateway. 18 = door/window test sensor. 5 = house Wi-Fi gateway
# (raw frames on loralan/gateway5/rx), 2 = shop Ethernet bridge.
CLIENT_ADDRESS = 18
SERVER_ADDRESS = 5

# Extra sends if the gateway does not ACK. 2 means three tries total.
ACK_RETRIES = 2
# Base ACK wait per try (ms); each try waits this plus a random 0..ACK_TIMEOUT_MS.
ACK_TIMEOUT_MS = 1000
# A door change that is still not ACKed after ACK_RETRIES is retried on the next wake
# (RETRY_S later) up to this many times.
EVENT_OUTER_RETRIES = 4
RETRY_S = 60

# --- Reed switch -----------------------------------------------------------
# SW3 N/O glass reed on GPIO2 (RTC-capable), 4.7 M external pull-up (R9), internal
# pull-up OFF. Magnet present = contact closed = pin reads 0 = "closed".
REED_PIN = 2
REED_CLOSED_LEVEL = 0   # pin level that means "closed". Flip to 1 if you mount the magnet the other way round.
DEBOUNCE_MS = 30        # pin must hold one level this long before it counts

# --- Timing ----------------------------------------------------------------
# Reed wake from deep sleep. "ext0" keeps the RTC IO powered (works for BOTH directions); "ext1" only
# woke on door open -> closed on this board. CLOSED_POLL_S > 0 also wakes a closed node that often.
REED_WAKE = "ext0"
CLOSED_POLL_S = 0
# Reed (GPIO2) RTC-domain pulls during deep sleep. The S3's RTC pad for GPIO2 defaults to
# pull-down ON, which holds the pin low against the weak external pull-up once EXT0 switches
# the pad to RTC. False (default): RTC pull-down and pull-up both OFF in sleep, external
# pull-up only, no extra sleep current. True: RTC pull-up ON in sleep (strong, ~45 k) as a
# fallback; costs ~70 uA the whole time the door is closed (pin held at 0 V by the reed).
REED_SLEEP_RTC_PULLUP = False
HEARTBEAT_S = 6 * 60 * 60   # slow Heartbeat with the current state (RTC clock keeps counting in deep sleep)
BOOT_GRACE_S = 8            # USB console grace on a cold boot only. Ctrl-C = REPL.

# --- USB-powered debug mode (stays awake, prints, never deep-sleeps) ---------
DEBUG = False                  # extra prints on the normal (deep sleep) path
DEBUG_AWAKE = False            # force the awake debug loop even on battery
DEBUG_AWAKE_ON_VBUS = True     # awake debug loop whenever USB power is present (VBUS_DET_PIN high)
VBUS_DET_PIN = 4               # high (~3.0 V) when USB is plugged in
DEBUG_POLL_MS = 100            # reed poll / RX listen slice
DEBUG_HEARTBEAT_S = 60         # Heartbeat period while in debug mode
DEBUG_SNIFF = True             # print any LoRaLAN frame heard (header, rssi, snr). Never ACKs.

# --- Battery monitor (Phase 2) -------------------------------------------------
# bat_mv / bat_pct / vbus ride in every Door and Heartbeat packet (same field names and
# 3300..4100 mV linear bat_pct as the moisture nodes). vbus=1 means USB is plugged in;
# the charger STAT pin only drives the LED (CHG_SENSE R7/R8 are not fitted), so there is
# no real "charging" bit. While vbus=1, bat_mv reads the charger-loaded BAT+ node.
BAT_ENABLED = True
BAT_ADC_PIN = 1        # VBAT_ADC, divider midpoint R10/R11, Vbat = 2 * Vpin
BAT_DIVIDER = 2.0
BAT_SAMPLES = 16
BAT_EMPTY_MV = 3300
BAT_FULL_MV = 4100

# --- Payload ---------------------------------------------------------------
LORA_MAX_PAYLOAD_LEN = 120   # keep small: the bridge/gateway wrap it in JSON

# --- Per-board overrides (optional secrets.py on the board) -----------------
_OVERRIDES = (
    "CLIENT_ADDRESS", "SERVER_ADDRESS", "TX_ENABLED", "RF95_FREQ", "RF95_POW",
    "TCXO_MV", "HEARTBEAT_S", "REED_CLOSED_LEVEL", "DEBUG", "DEBUG_AWAKE",
    "DEBUG_AWAKE_ON_VBUS", "BAT_ENABLED", "REED_WAKE", "CLOSED_POLL_S",
    "REED_SLEEP_RTC_PULLUP",
)
try:
    import secrets as _secrets
    for _k in _OVERRIDES:
        if hasattr(_secrets, _k):
            globals()[_k] = getattr(_secrets, _k)
except ImportError:
    pass
