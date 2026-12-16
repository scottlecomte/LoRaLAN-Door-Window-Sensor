# ulora-style LoRa API on the official MicroPython lora-sx126x driver (lib/lora),
# for the Ebyte E22-900M22S on the LoRaLAN door/window sensor board.
# Speaks the same RadioHead header as the other LoRaLAN nodes and the gateways:
#   [to, from, id, flags] + payload, ACK = flags 0x80 with the same id, body b"!".
# Radio settings match the gateways (Bw125 Cr4/5 SF7, preamble 8, CRC on,
# explicit header, sync word 0x12).
#
# E22-900M22S wiring: DIO2 is tied to TXEN on the module (dio2_rf_sw=True), RXEN is a
# host GPIO (high in RX, low in TX and in sleep), the TCXO is powered from DIO3.
#
# No repeater code: this is a battery client that deep-sleeps between sends.
# tx_enabled=False makes every transmit a no-op (the radio still initialises and can RX).

from ucollections import namedtuple
from urandom import getrandbits
import time
from machine import Pin, SPI
from lora import SX1262

FLAGS_ACK = 0x80
BROADCAST_ADDRESS = 255

Payload = namedtuple(
    "Payload",
    ["message", "header_to", "header_from", "header_id", "header_flags", "rssi", "snr"],
)

# ESP32-S3 GPIO numbers (schematic rev C).
PINS = {
    "e22": dict(sck=8, mosi=9, miso=11, cs=10, reset=12, busy=13, dio1=14, rxen=7),
}


class E22RfSwitch:
    """RXEN high while receiving; low for TX (DIO2 drives TXEN) and when idle/asleep."""

    def __init__(self, pin):
        self.rxen = Pin(pin, Pin.OUT, value=0)

    def tx(self, _hp):
        self.rxen(0)

    def rx(self):
        self.rxen(1)

    def idle(self):
        self.rxen(0)


class LoRa:
    def __init__(
        self,
        this_address,
        freq=915.0,
        tx_power=20,
        acks=False,
        receive_all=False,
        board="e22",
        retry_timeout_ms=1000,
        last_header_id=0,
        tcxo_mv=1800,
        tx_enabled=True,
        debug=False,
    ):
        self._this_address = this_address
        self._acks = acks
        self._receive_all = receive_all
        self.tx_enabled = tx_enabled
        # Callers that deep-sleep pass the last id back in (kept in RTC memory) so ids
        # keep counting across wakes; gateways drop repeats of the same (from, id)
        # seen within 30 s.
        self._last_header_id = last_header_id & 0xFF
        self._last_payload = None
        self.retry_timeout_ms = retry_timeout_ms
        self.debug = debug

        p = PINS[board]
        spi = SPI(
            1,
            baudrate=2_000_000,
            polarity=0,
            phase=0,
            sck=Pin(p["sck"]),
            mosi=Pin(p["mosi"]),
            miso=Pin(p["miso"]),
        )
        lora_cfg = {
            "freq_khz": int(freq * 1000),
            "sf": 7,
            "bw": "125",
            "coding_rate": 5,
            "preamble_len": 8,
            "output_power": tx_power,
            "implicit_header": False,
            "crc_en": True,
            "syncword": 0x12,
            "invert_iq_tx": False,
            "invert_iq_rx": False,
        }
        self.modem = SX1262(
            spi,
            Pin(p["cs"], Pin.OUT),
            busy=Pin(p["busy"], Pin.IN),
            dio1=Pin(p["dio1"], Pin.IN),
            reset=Pin(p["reset"], Pin.OUT),
            dio2_rf_sw=True,
            dio3_tcxo_millivolts=(tcxo_mv or None),
            ant_sw=E22RfSwitch(p["rxen"]),
            lora_cfg=lora_cfg,
        )

    @property
    def last_header_id(self):
        return self._last_header_id

    def on_recv(self, message):
        pass

    def sleep(self, warm_start=True):
        """Put the SX1262 in its lowest-power state before MCU deep sleep."""
        try:
            self.modem.sleep(warm_start=warm_start)
        except Exception:
            try:
                self.modem.standby()
            except Exception:
                pass
        try:
            self.modem._ant_sw.idle()
        except Exception:
            pass

    def _to_bytes(self, data):
        if isinstance(data, int):
            return bytes((data,))
        if isinstance(data, str):
            return data.encode()
        return bytes(data)

    def send(self, data, header_to, header_id=0, header_flags=0):
        if not self.tx_enabled:
            if self.debug:
                print("TX disabled: not sending to", header_to)
            return False
        payload = bytes(
            (header_to & 0xFF, self._this_address & 0xFF, header_id & 0xFF, header_flags & 0xFF)
        ) + self._to_bytes(data)
        self.modem.send(payload)  # blocks until TX done
        return True

    def send_ack(self, header_to, header_id):
        self.send(b"!", header_to, header_id, FLAGS_ACK)

    def _parse(self, rx):
        if rx is None or len(rx) < 4:
            return None
        try:
            if not rx.valid_crc:
                return None
        except AttributeError:
            pass
        header_to = rx[0]
        if header_to != self._this_address:
            if header_to != BROADCAST_ADDRESS or not self._receive_all:
                return None
        return Payload(
            bytes(rx[4:]), header_to, rx[1], rx[2], rx[3], rx.rssi, rx.snr / 4
        )

    def _handle(self, parsed):
        if parsed is None:
            return None
        if (
            self._acks
            and parsed.header_to == self._this_address
            and not (parsed.header_flags & FLAGS_ACK)
        ):
            self.send_ack(parsed.header_from, parsed.header_id)
        self._last_payload = parsed
        if not (parsed.header_flags & FLAGS_ACK):
            self.on_recv(parsed)
        return parsed

    def recv(self, timeout_ms=None):
        rx = self.modem.recv(timeout_ms=timeout_ms)
        return self._handle(self._parse(rx))

    def sniff(self, timeout_ms=100):
        """Listen up to timeout_ms; return (to, from, id, flags, rssi, snr, len) for ANY
        valid frame heard, or None. Receive-only: never ACKs, never transmits."""
        rx = self.modem.recv(timeout_ms=timeout_ms)
        if rx is None or len(rx) < 4:
            return None
        try:
            if not rx.valid_crc:
                return None
        except AttributeError:
            pass
        return (rx[0], rx[1], rx[2], rx[3], rx.rssi, rx.snr / 4, len(rx) - 4)

    def send_to_wait(self, data, header_to, header_flags=0, retries=2):
        """Send, wait for the matching ACK. retries = extra tries (2 -> 3 total).
        Returns False without touching the radio when tx_enabled is False."""
        if not self.tx_enabled:
            if self.debug:
                print("TX disabled: send_to_wait skipped")
            return False
        self._last_header_id = (self._last_header_id + 1) & 0xFF
        if self._last_header_id == 0:
            self._last_header_id = 1
        hid = self._last_header_id

        for attempt in range(retries + 1):
            self._last_payload = None
            self.send(data, header_to, header_id=hid, header_flags=header_flags)
            if header_to == BROADCAST_ADDRESS:
                return True

            base = self.retry_timeout_ms
            timeout_ms = base + (base * getrandbits(16)) // 0xFFFF
            deadline = time.ticks_add(time.ticks_ms(), max(timeout_ms, 200))
            while True:
                remaining = time.ticks_diff(deadline, time.ticks_ms())
                if remaining <= 0:
                    break
                parsed = self.recv(timeout_ms=remaining)
                if (
                    parsed
                    and parsed.header_to == self._this_address
                    and (parsed.header_flags & FLAGS_ACK)
                    and parsed.header_id == hid
                ):
                    if self.debug:
                        print("ACK RX id=%d from=%d rssi=%s" % (hid, parsed.header_from, parsed.rssi))
                    return True
            if self.debug:
                print("ACK timeout id=%d try=%d" % (hid, attempt))
        return False
