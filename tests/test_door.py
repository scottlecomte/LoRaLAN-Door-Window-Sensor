"""Host-side tests for the door/window sensor logic. CPython only, with MicroPython
modules mocked: python3 -m unittest tests/test_door.py   (run from the firmware dir)."""
import collections
import importlib
import io
import os
import random
import sys
import time
import types
import unittest
from contextlib import redirect_stdout

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


class Slept(Exception):
    def __init__(self, ms):
        self.ms = ms


class FakePin:
    IN, OUT = 0, 1
    levels = {}   # gpio -> level (test controls)
    inits = []

    def __init__(self, n, mode=None, pull=None, value=None, hold=None):
        self.n = n
        if value is not None:
            FakePin.levels[n] = value
        FakePin.inits.append((n, mode, value, hold))

    def value(self, v=None):
        if v is not None:
            FakePin.levels[self.n] = v
        return FakePin.levels.get(self.n, 1)

    def __call__(self, v=None):
        return self.value(v)

    def init(self, mode=None, pull=None, **kw):
        FakePin.inits.append((self.n, mode, None, kw.get("hold")))


class FakeRTC:
    mem = b""

    def memory(self, data=None):
        if data is None:
            return FakeRTC.mem
        FakeRTC.mem = bytes(data)


class FakeLoRa:
    instances = []
    ack = True

    def __init__(self, **kw):
        self.kw = kw
        self.sent = []
        self.last_header_id = kw.get("last_header_id", 0)
        self.slept = False
        FakeLoRa.instances.append(self)

    def send_to_wait(self, packet, to, retries=2):
        if not self.kw["tx_enabled"]:
            return False
        self.last_header_id = (self.last_header_id + 1) & 0xFF or 1
        self.sent.append((packet, to))
        return FakeLoRa.ack

    def sleep(self, warm_start=True):
        self.slept = True

    def sniff(self, timeout_ms=100):
        time.sleep_ms(timeout_ms)   # the real call blocks for the listen window
        return None


def load(tx_enabled=True, vbus=0, closed_level=0, debug_awake=False):
    """Fresh import of config + main with mocks installed."""
    for m in ("config", "main", "sx1262_ulora"):
        sys.modules.pop(m, None)
    FakePin.levels = {2: 1, 4: vbus}
    FakePin.inits = []
    FakeLoRa.instances = []
    FakeLoRa.ack = True

    machine = types.ModuleType("machine")
    machine.Pin = FakePin
    machine.ADC = object
    machine.RTC = FakeRTC
    machine.DEEPSLEEP_RESET = 4
    machine.EXT1_WAKE = 3
    machine.TIMER_WAKE = 4
    machine.PIN_WAKE = 2
    machine.reset_cause = lambda: machine._cause
    machine.wake_reason = lambda: machine._wake
    machine._cause = 1
    machine._wake = 0

    def deepsleep(ms):
        raise Slept(ms)
    machine.deepsleep = deepsleep

    class FakeMem32:
        def __init__(self):
            # RTC_IO_TOUCH_PAD2 reset default: RDE (bit 28) = 1, RUE (bit 27) = 0
            self.regs = {0x6000848C: (1 << 28) | (2 << 29)}
            self.writes = []
        def __getitem__(self, a):
            return self.regs.get(a, 0)
        def __setitem__(self, a, v):
            self.regs[a] = v & 0xFFFFFFFF
            self.writes.append((a, v & 0xFFFFFFFF))
    machine.mem32 = FakeMem32()
    esp32 = types.ModuleType("esp32")
    esp32.WAKEUP_ALL_LOW = 0
    esp32.WAKEUP_ANY_HIGH = 1
    esp32.ext1 = []
    esp32.ext0 = []
    esp32.ext1_disarms = []
    def _w1(pins, level):
        if pins is None:
            esp32.ext1_disarms.append(level)
            return
        esp32.ext1.append((tuple(p.n for p in pins), level))
    esp32.wake_on_ext1 = _w1
    esp32.wake_on_ext0 = lambda pin, level: esp32.ext0.append((pin.n, level))
    esp32.gpio_deep_sleep_hold = lambda b: None
    sys.modules["machine"] = machine
    sys.modules["esp32"] = esp32

    time.sleep_ms = lambda ms: None
    t = {"ms": 0}

    def ticks_ms():
        t["ms"] += 5
        return t["ms"]
    time.ticks_ms = ticks_ms
    time.ticks_diff = lambda a, b: a - b
    time.ticks_add = lambda a, b: a + b

    fake = types.ModuleType("sx1262_ulora")
    fake.LoRa = FakeLoRa
    fake.PINS = {"e22": dict(sck=8, mosi=9, miso=11, cs=10, reset=12, busy=13, dio1=14, rxen=7)}
    sys.modules["sx1262_ulora"] = fake

    FakeRTC.mem = b""
    config = importlib.import_module("config")
    config.TX_ENABLED = tx_enabled
    config.DEBUG_AWAKE = debug_awake
    config.REED_CLOSED_LEVEL = closed_level
    main = importlib.import_module("main")
    return main, config, machine, esp32


def run_capture(main):
    main._lora = None   # every deep-sleep wake is a fresh boot of the module
    main._reed = None
    buf = io.StringIO()
    slept = None
    with redirect_stdout(buf):
        try:
            main.run()
        except Slept as e:
            slept = e.ms
    return buf.getvalue(), slept


class DoorTests(unittest.TestCase):
    def test_config_defaults(self):
        _, config, _, _ = load()
        self.assertEqual(config.CLIENT_ADDRESS, 18)
        self.assertEqual(config.SERVER_ADDRESS, 5)
        self.assertTrue(config.TX_ENABLED)
        self.assertEqual(config.REED_PIN, 2)

    def test_packets(self):
        main, _, _, _ = load()
        self.assertEqual(main.door_packet(main.OPEN), '{"type":"Door","node":18,"state":"open"}')
        self.assertEqual(main.door_packet(main.CLOSED, retry=True),
                         '{"type":"Door","node":18,"state":"closed","retry":true}')
        self.assertEqual(main.heartbeat_packet(main.CLOSED, boot=True),
                         '{"type":"Heartbeat","node":18,"state":"closed","boot":true}')

    def test_cold_boot_tx_enabled_sends_heartbeat_then_door(self):
        main, _, _, esp32 = load(tx_enabled=True)
        FakePin.levels[2] = 0  # magnet present -> closed
        out, slept = run_capture(main)
        lora = FakeLoRa.instances[0]
        types_ = [p for p, _ in lora.sent]
        self.assertEqual(len(types_), 2)
        self.assertIn('"Heartbeat"', types_[0]); self.assertIn('"boot":true', types_[0])
        self.assertIn('"state":"closed"', types_[1])
        self.assertTrue(all(to == 5 for _, to in lora.sent))
        self.assertTrue(lora.slept)
        # reed low now -> EXT1 must wake on HIGH (ANY_HIGH == 1)
        self.assertEqual(esp32.ext0[-1], (2, 1))   # EXT0, wake on HIGH
        self.assertEqual(esp32.ext1, [])
        self.assertIsNotNone(slept)

    def test_open_arms_wake_on_low(self):
        main, _, _, esp32 = load()
        FakePin.levels[2] = 1  # open
        run_capture(main)
        self.assertEqual(esp32.ext0[-1], (2, 0))  # EXT0, wake on LOW

    def test_tx_disabled_never_transmits_but_inits_radio(self):
        main, _, _, _ = load(tx_enabled=False)
        FakePin.levels[2] = 1
        out, slept = run_capture(main)
        lora = FakeLoRa.instances[0]          # radio was initialised
        self.assertEqual(lora.sent, [])       # nothing transmitted
        self.assertFalse(lora.kw["tx_enabled"])
        self.assertIn("TX disabled, would send Heartbeat", out)
        self.assertIn("TX disabled, would send Door", out)
        self.assertIn('"state":"open"', out)
        self.assertIsNotNone(slept)

    def test_change_sends_once_and_no_resend_when_unchanged(self):
        main, _, machine, _ = load()
        FakePin.levels[2] = 0
        run_capture(main)                      # cold boot, closed
        machine._cause = machine.DEEPSLEEP_RESET
        machine._wake = machine.EXT1_WAKE
        FakeLoRa.instances.clear()
        FakePin.levels[2] = 1                  # door opens
        run_capture(main)
        sent = FakeLoRa.instances[0].sent
        self.assertEqual(len(sent), 1)
        self.assertIn('"state":"open"', sent[0][0])
        FakeLoRa.instances.clear()
        machine._wake = machine.TIMER_WAKE     # timer wake, nothing changed, hb not due
        _, slept = run_capture(main)
        self.assertEqual(FakeLoRa.instances, [])  # radio never even powered up
        self.assertTrue(slept > 60000)

    def test_unacked_event_retries_on_next_wake(self):
        main, config, machine, _ = load()
        FakePin.levels[2] = 0
        run_capture(main)
        machine._cause = machine.DEEPSLEEP_RESET
        machine._wake = machine.EXT1_WAKE
        FakeLoRa.ack = False
        FakePin.levels[2] = 1
        _, slept = run_capture(main)
        self.assertEqual(slept, config.RETRY_S * 1000)   # short retry sleep
        FakeLoRa.ack = True
        FakeLoRa.instances.clear()
        machine._wake = machine.TIMER_WAKE
        run_capture(main)
        sent = FakeLoRa.instances[0].sent
        self.assertIn('"retry":true', sent[0][0])

    def test_closed_level_flip(self):
        main, _, _, _ = load(closed_level=1)
        self.assertEqual(main.state_of(1), main.CLOSED)
        self.assertEqual(main.state_of(0), main.OPEN)

    def test_debounce_chatter_settles(self):
        main, _, _, _ = load()
        seq = iter([1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
        pin = main.reed_pin()
        pin.value = lambda v=None: next(seq, 0)
        self.assertEqual(main.read_reed_stable(), main.CLOSED)

    def test_usb_power_selects_debug_loop(self):
        main, config, _, _ = load(vbus=1)
        self.assertTrue(main.debug_active())
        main2, _, _, _ = load(vbus=0)
        self.assertFalse(main2.debug_active())

    def test_debug_loop_prints_reed_change_and_never_sleeps(self):
        main, config, _, _ = load(tx_enabled=False, vbus=1)
        FakePin.levels[2] = 1
        calls = {"n": 0}

        def sleep_ms(ms):
            calls["n"] += 1
            if calls["n"] == 60:
                FakePin.levels[2] = 0       # magnet arrives
            if calls["n"] > 400:
                raise KeyboardInterrupt
        time.sleep_ms = sleep_ms
        buf = io.StringIO()
        with redirect_stdout(buf):
            try:
                main.run()
            except KeyboardInterrupt:
                pass
        out = buf.getvalue()
        self.assertIn("DEBUG (awake)", out)
        self.assertIn("radio init OK", out)
        self.assertIn("reed: open -> closed", out)
        self.assertIn('TX disabled, would send Door', out)
        self.assertEqual(FakeLoRa.instances[0].sent, [])


class UsbRemovalTests(unittest.TestCase):
    def _run_debug(self, unplug_at, tx_enabled=True):
        main, config, _, esp = load(tx_enabled=tx_enabled, vbus=1)
        main.ADC = FakeADC
        config.BAT_ENABLED = True
        main._bat_cache = None
        FakePin.levels[2] = 1                      # door open
        calls = {"n": 0}

        def sleep_ms(ms):
            calls["n"] += 1
            if calls["n"] == unplug_at:
                FakePin.levels[4] = 0              # USB unplugged, no reset
            if calls["n"] > 2000:
                raise KeyboardInterrupt            # failsafe: it never went to sleep
        time.sleep_ms = sleep_ms
        buf = io.StringIO()
        slept = None
        with redirect_stdout(buf):
            try:
                main.run()
            except Slept as e:
                slept = e.ms
            except KeyboardInterrupt:
                pass
        return main, config, esp, buf.getvalue(), slept

    def test_unplug_leaves_debug_loop_and_deep_sleeps(self):
        main, config, esp, out, slept = self._run_debug(unplug_at=80)
        self.assertIsNotNone(slept, "stayed awake after USB removal")
        self.assertIn("USB gone -> battery deep sleep", out)
        self.assertTrue(FakeLoRa.instances[0].slept)           # SX1262 put to sleep
        self.assertEqual(esp.ext0[-1], (2, 0))                 # open -> EXT0 wake on LOW
        self.assertGreater(slept, 5 * 3600 * 1000)             # next heartbeat ~HEARTBEAT_S away
        last = FakeLoRa.instances[0].sent[-1][0]
        self.assertIn('"vbus":0', last)                        # final heartbeat shows hand-over
        self.assertIn('"bat_mv"', last)
        self.assertIn('"type":"Heartbeat"', last)

    def test_one_glitch_pass_does_not_sleep(self):
        main, config, esp, out, slept = self._run_debug(unplug_at=10**9)
        self.assertIsNone(slept)                                # USB stayed: never slept
        main2, _, _, _ = load(vbus=1)
        self.assertEqual(main2.USB_GONE_PASSES, 3)

    def test_keyboardinterrupt_on_battery_deep_sleeps(self):
        main, config, machine, esp = load(vbus=0)
        def boom():
            raise KeyboardInterrupt
        main.run = boom
        main._cold_boot = lambda: False
        buf = io.StringIO()
        with redirect_stdout(buf):
            with self.assertRaises(Slept):
                main.start()
        self.assertIn("REPL - import main", buf.getvalue())

    def test_keyboardinterrupt_on_usb_stays_at_repl(self):
        main, config, machine, esp = load(vbus=1)
        def boom():
            raise KeyboardInterrupt
        main.run = boom
        main._cold_boot = lambda: False
        with redirect_stdout(io.StringIO()):
            main.start()                                        # returns: stays at REPL

    def test_exception_on_battery_deep_sleeps_on_usb_stays(self):
        main, config, machine, esp = load(vbus=0)
        sys.print_exception = lambda e: None
        def boom():
            raise RuntimeError("x")
        main.run = boom
        main._cold_boot = lambda: False
        with redirect_stdout(io.StringIO()), self.assertRaises(Slept):
            main.start()
        main, config, machine, esp = load(vbus=1)
        main.run = boom
        main._cold_boot = lambda: False
        with redirect_stdout(io.StringIO()):
            main.start()

    def test_repl_guard_sleeps_only_after_usb_stays_gone(self):
        main, config, machine, esp = load(vbus=1)
        slept = []
        main.battery_sleep = lambda s, state=None: slept.append(1)
        main._guard_gone = 0
        main._guard_run()
        FakePin.levels[4] = 0
        main._guard_run()
        main._guard_run()                                       # 2 of 3: still awake
        self.assertEqual(slept, [])
        main._guard_run()                                       # 3rd: deep sleep
        self.assertEqual(slept, [1])
        FakePin.levels[4] = 1
        main._guard_gone = 2
        main._guard_run()                                       # USB back: counter resets
        self.assertEqual(main._guard_gone, 0)


class ReedWakeTests(unittest.TestCase):
    def _sleep(self, closed, **cfg):
        main, config, _, esp = load(vbus=0)
        for k, v in cfg.items():
            setattr(config, k, v)
        FakePin.levels[2] = 0 if closed else 1
        out, slept = run_capture(main)
        return esp, slept, config

    def test_closed_arms_ext0_high_and_open_arms_ext0_low(self):
        esp, _, _ = self._sleep(closed=True)
        self.assertEqual(esp.ext0[-1], (2, 1))      # closed (pin low) -> wake when it goes HIGH
        self.assertEqual(esp.ext1, [])
        esp, _, _ = self._sleep(closed=False)
        self.assertEqual(esp.ext0[-1], (2, 0))      # open (pin high) -> wake when it goes LOW

    def test_ext1_fallback_when_configured_or_ext0_missing(self):
        esp, _, _ = self._sleep(closed=True, REED_WAKE="ext1")
        self.assertEqual(esp.ext0, [])
        self.assertEqual(esp.ext1[-1], ((2,), 1))
        main, config, _, esp = load(vbus=0)
        del esp.wake_on_ext0
        FakePin.levels[2] = 0
        with redirect_stdout(io.StringIO()):
            try:
                main.run()
            except Slept:
                pass
        self.assertEqual(esp.ext1[-1], ((2,), 1))

    def test_six_hour_timer_kept_and_closed_poll_optional(self):
        _, slept, _ = self._sleep(closed=True)
        self.assertGreater(slept, 5 * 3600 * 1000)
        _, slept, _ = self._sleep(closed=True, CLOSED_POLL_S=45)
        self.assertEqual(slept, 45000)
        _, slept, _ = self._sleep(closed=False, CLOSED_POLL_S=45)   # poll only while closed
        self.assertGreater(slept, 5 * 3600 * 1000)


class ReedRtcPullTests(unittest.TestCase):
    REG = 0x6000848C
    RUE = 1 << 27
    RDE = 1 << 28

    def _sleep_closed(self, **cfg):
        main, config, machine, esp = load(vbus=0)
        for k, v in cfg.items():
            setattr(config, k, v)
        FakePin.levels[2] = 0
        FakePin.inits = []
        out, slept = run_capture(main)
        return main, config, machine, esp, slept

    def test_default_clears_rtc_pulldown_and_pullup_and_holds_reed(self):
        main, config, machine, esp, slept = self._sleep_closed()
        self.assertIsNotNone(slept)
        reg = machine.mem32[self.REG]
        self.assertEqual(reg & self.RDE, 0)          # RTC pull-down off
        self.assertEqual(reg & self.RUE, 0)          # RTC pull-up stays off (current budget)
        self.assertEqual(reg & (3 << 29), 2 << 29)   # other bits untouched
        self.assertIn((2, FakePin.IN, None, True), FakePin.inits)   # reed held for sleep
        self.assertEqual(esp.ext0[-1], (2, 1))       # still EXT0, wake on HIGH

    def test_optional_rtc_pullup_in_sleep(self):
        main, config, machine, esp, slept = self._sleep_closed(REED_SLEEP_RTC_PULLUP=True)
        reg = machine.mem32[self.REG]
        self.assertEqual(reg & self.RDE, 0)
        self.assertEqual(reg & self.RUE, self.RUE)

    def test_open_sleep_also_clears_rtc_pulldown(self):
        main, config, machine, esp = load(vbus=0)
        FakePin.levels[2] = 1
        run_capture(main)
        self.assertEqual(machine.mem32[self.REG] & (self.RDE | self.RUE), 0)
        self.assertEqual(esp.ext0[-1], (2, 0))

    def test_boot_releases_reed_hold(self):
        main, config, machine, esp = load(vbus=0)
        FakePin.levels[2] = 0
        FakePin.inits = []
        run_capture(main)
        self.assertIn((2, None, None, False), FakePin.inits)

    def test_error_fallback_sleep_clears_rtc_pulldown(self):
        main, config, machine, esp = load(vbus=0)
        with redirect_stdout(io.StringIO()):
            try:
                main._battery_fallback(60)
            except Slept:
                pass
        self.assertEqual(machine.mem32[self.REG] & (self.RDE | self.RUE), 0)


class FakeADC:
    ATTN_11DB = 3
    uv = 2015000   # 2.015 V at the pin = 4030 mV battery
    reads = 0

    def __init__(self, pin):
        pass

    def atten(self, a):
        pass

    def read_uv(self):
        FakeADC.reads += 1
        return FakeADC.uv + (FakeADC.reads % 5 - 2) * 3000  # +-6 mV jitter around uv


class BatteryTests(unittest.TestCase):
    def _load(self):
        main, config, machine, esp32 = load()
        machine.ADC = FakeADC
        main.ADC = FakeADC
        config.BAT_ENABLED = True
        config.BAT_FULL_MV = 4100
        main._bat_cache = None
        return main, config, machine

    def test_battery_fields_and_pct(self):
        main, config, _ = self._load()
        FakePin.levels[4] = 0
        d = {}
        main._add_battery(d)
        self.assertAlmostEqual(d["bat_mv"], 4030, delta=15)
        self.assertEqual(d["bat_pct"], (d["bat_mv"] - 3300) * 100 // 800)
        self.assertEqual(d["vbus"], 0)

    def test_pct_clamps_and_vbus_flag(self):
        main, config, _ = self._load()
        FakePin.levels[4] = 1
        FakeADC.uv = 2300000     # 4600 mV
        try:
            d = {}
            main._add_battery(d)
            self.assertEqual(d["bat_pct"], 100)
            self.assertEqual(d["vbus"], 1)
            main._bat_cache = None
            FakeADC.uv = 1500000  # 3000 mV
            d = {}
            main._add_battery(d)
            self.assertEqual(d["bat_pct"], 0)
        finally:
            FakeADC.uv = 2015000

    def test_packets_carry_battery_and_stay_small(self):
        main, config, _ = self._load()
        FakePin.levels[4] = 0
        hb = main.heartbeat_packet(main.CLOSED, boot=True)
        dr = main.door_packet(main.OPEN, retry=True)
        for pk in (hb, dr):
            self.assertIn('"bat_mv"', pk)
            self.assertIn('"bat_pct"', pk)
            self.assertIn('"vbus":0', pk)
            self.assertLess(len(pk), config.LORA_MAX_PAYLOAD_LEN)

    def test_disabled_adds_nothing(self):
        main, config, _ = self._load()
        config.BAT_ENABLED = False
        main._bat_cache = None
        d = {}
        main._add_battery(d)
        self.assertEqual(d, {})


class RadioGuardTests(unittest.TestCase):
    def test_tx_disabled_driver_never_touches_modem_send(self):
        for m in ("sx1262_ulora", "lora", "ucollections", "urandom", "machine"):
            sys.modules.pop(m, None)
        machine = types.ModuleType("machine")
        machine.Pin = FakePin
        machine.SPI = lambda *a, **k: object()
        sys.modules["machine"] = machine
        sys.modules["ucollections"] = collections
        ur = types.ModuleType("urandom")
        ur.getrandbits = random.getrandbits
        sys.modules["urandom"] = ur
        sent = []
        cfgs = {}

        class FakeModem:
            def __init__(self, spi, cs, **kw):
                cfgs.update(kw)

            def send(self, payload):
                sent.append(payload)

            def recv(self, timeout_ms=None):
                return None
        lora = types.ModuleType("lora")
        lora.SX1262 = FakeModem
        sys.modules["lora"] = lora
        time.ticks_ms = lambda: 0
        time.ticks_add = lambda a, b: a + b
        time.ticks_diff = lambda a, b: a - b
        drv = importlib.import_module("sx1262_ulora")
        r = drv.LoRa(18, tx_enabled=False)
        self.assertFalse(r.send(b"x", 5))
        self.assertFalse(r.send_to_wait(b"x", 5))
        r.send_ack(5, 1)
        self.assertEqual(sent, [])
        # radio config for the E22: DIO2 RF switch + 1.8 V TCXO on DIO3, RXEN on GPIO7
        self.assertTrue(cfgs["dio2_rf_sw"])
        self.assertEqual(cfgs["dio3_tcxo_millivolts"], 1800)
        self.assertEqual(cfgs["ant_sw"].rxen.n, 7)
        self.assertEqual(cfgs["lora_cfg"]["syncword"], 0x12)
        self.assertEqual(cfgs["lora_cfg"]["sf"], 7)
        r2 = drv.LoRa(18, tx_enabled=True)
        self.assertTrue(r2.send(b"x", 5))
        self.assertEqual(sent[0][:4], bytes((5, 18, 0, 0)))


if __name__ == "__main__":
    unittest.main()
