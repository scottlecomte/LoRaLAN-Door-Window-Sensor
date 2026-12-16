# LoRaLAN door / window sensor: custom ESP32-S3 board + Ebyte E22-900M22S (MicroPython).
# Battery-powered LoRaLAN client. Sensor only: it never repeats other nodes' frames.
#
# Normal (deep sleep) operation, one pass per wake:
#   - read the reed (debounced): open / closed
#   - cold boot        -> Heartbeat {"boot": true} then a Door packet with the real state
#   - state changed    -> Door packet, ACKed by the gateway (RadioHead send_to_wait)
#   - every HEARTBEAT_S -> Heartbeat with the current state
#   - radio to sleep, then deep sleep until the reed changes again (EXT1 wake) or the
#     next heartbeat / retry timer.
#
# The ESP32-S3 EXT1 wake can only watch ONE level, so before each sleep it is armed for
# the OPPOSITE of the current reed level (low now -> wake on high, high now -> wake on
# low). A change that happens while the radio is busy still wakes it straight away.
#
# TX_ENABLED = False (config.py / secrets.py): the radio is still initialised and can
# listen, but nothing is transmitted; reed changes print "would send". USB power (or
# DEBUG_AWAKE) selects an awake debug loop that prints and never deep-sleeps.
# All tunables are in config.py.

import sys
import time
import struct
try:
    import ujson as json
except ImportError:
    import json
import machine
from machine import Pin, ADC, RTC, deepsleep, reset_cause, DEEPSLEEP_RESET
import esp32
try:
    import micropython
except ImportError:  # host tests
    micropython = None

import config

rtc = RTC()

OPEN = 1
CLOSED = 0
UNKNOWN = 255

# --- State kept in RTC memory across deep sleep --------------------------------
# magic, last reed state, last LoRa header id, outer retries left for an unACKed
# Door event, RTC seconds of the last heartbeat.
_MAGIC = 0xD8
_FMT = ">BBBBI"


def load_state():
    try:
        m = rtc.memory()
        if m and len(m) >= struct.calcsize(_FMT) and m[0] == _MAGIC:
            _, last, hid, pending, last_hb = struct.unpack(_FMT, m[: struct.calcsize(_FMT)])
            return {"last": last, "hid": hid, "pending": pending, "last_hb": last_hb}
    except Exception:
        pass
    return {"last": UNKNOWN, "hid": 0, "pending": 0, "last_hb": 0}


def save_state(s):
    try:
        rtc.memory(
            struct.pack(
                _FMT,
                _MAGIC,
                s["last"] & 0xFF,
                s["hid"] & 0xFF,
                s["pending"] & 0xFF,
                s["last_hb"] & 0xFFFFFFFF,
            )
        )
    except Exception as e:
        print("rtc save:", e)


def now_s():
    # ESP32 RTC keeps counting through deep sleep (no NTP on this node, so not wall time;
    # Thonny's "sync time" can step it, which only makes one heartbeat come early).
    return int(time.time())


# --- Reed ----------------------------------------------------------------------
_reed = None


def reed_pin():
    global _reed
    if _reed is None:
        # No internal pull: R9 (4.7 M) is the external pull-up. Magnet = closed = low.
        _reed = Pin(config.REED_PIN, Pin.IN)
    return _reed


def state_of(level):
    return CLOSED if level == config.REED_CLOSED_LEVEL else OPEN


def state_name(state):
    return "open" if state == OPEN else "closed"


def read_reed_stable():
    """Debounced reed state: the pin must hold one level for DEBOUNCE_MS."""
    pin = reed_pin()
    last = pin.value()
    t0 = time.ticks_ms()
    since = t0
    while True:
        time.sleep_ms(2)
        v = pin.value()
        now = time.ticks_ms()
        if v != last:
            last = v
            since = now
        elif time.ticks_diff(now, since) >= config.DEBOUNCE_MS:
            return state_of(v)
        if time.ticks_diff(now, t0) > 500:  # chattering reed: report where it is now
            return state_of(v)


# --- Battery (Phase 2) ----------------------------------------------------------
# Vbat = BAT_DIVIDER * V(GPIO1), R10/R11 1M/1M from BAT+ (the charger/LDO node), C9 at the
# pin. Read once per wake and reused for every packet of that wake (so a second packet
# is not measured right after a TX current pulse). Trimmed mean of BAT_SAMPLES calibrated
# readings: the 500 k divider impedance makes single ADC samples noisy.
_bat_cache = None
_bat_t = 0
BAT_CACHE_MS = 5000   # one wake's packets all fall inside this; the awake debug loop re-reads


def _read_battery_raw():
    adc = ADC(Pin(config.BAT_ADC_PIN, Pin.IN))
    try:
        adc.atten(ADC.ATTN_11DB)
    except Exception:
        pass
    n = max(4, config.BAT_SAMPLES)
    vals = []
    try:
        adc.read_uv()  # throw-away read to settle the sample cap
        for _ in range(n):
            vals.append(adc.read_uv() // 1000)
            time.sleep_ms(2)
    except AttributeError:
        # Older firmware without read_uv(): approx full scale ~3.1 V at 11 dB.
        for _ in range(n):
            vals.append(adc.read_u16() * 3100 // 65535)
            time.sleep_ms(2)
    vals.sort()
    k = n // 8  # drop the lowest and highest 1/8
    vals = vals[k:n - k] or vals
    return int(sum(vals) // len(vals) * config.BAT_DIVIDER)


def read_vbus():
    """1 if USB power is present (GPIO4 divider high), 0 if not, None if unknown."""
    if config.VBUS_DET_PIN is None:
        return None
    try:
        return 1 if Pin(config.VBUS_DET_PIN, Pin.IN).value() else 0
    except Exception:
        return None


def read_battery():
    """Return (bat_mv, bat_pct) or (None, None) when disabled/unavailable."""
    if not config.BAT_ENABLED or config.BAT_ADC_PIN is None:
        return None, None
    try:
        bat_mv = _read_battery_raw()
    except Exception as e:
        print("bat read:", e)
        return None, None
    span = config.BAT_FULL_MV - config.BAT_EMPTY_MV
    pct = (bat_mv - config.BAT_EMPTY_MV) * 100 // span if span > 0 else 0
    return bat_mv, min(100, max(0, pct))


def battery_once(refresh=False):
    """(bat_mv, bat_pct, vbus), measured once per wake (reused for BAT_CACHE_MS)."""
    global _bat_cache, _bat_t
    now = time.ticks_ms()
    if (_bat_cache is None or refresh or time.ticks_diff(now, _bat_t) > BAT_CACHE_MS):
        mv, pct = read_battery()
        _bat_cache = (mv, pct, read_vbus())
        _bat_t = now
    return _bat_cache


# --- Wake reason ---------------------------------------------------------------
def wake_kind():
    try:
        if reset_cause() != DEEPSLEEP_RESET:
            return "boot"
    except Exception:
        return "boot"
    try:
        wr = machine.wake_reason()
        if wr == getattr(machine, "EXT1_WAKE", 3) or wr == getattr(machine, "PIN_WAKE", 2):
            return "reed"
        if wr == getattr(machine, "TIMER_WAKE", 4):
            return "timer"
        return "other:%s" % (wr,)
    except Exception:
        return "deep"


# --- Packets -------------------------------------------------------------------
def _dumps(d):
    try:
        return json.dumps(d, separators=(",", ":"))
    except TypeError:
        return json.dumps(d)


def _add_battery(d):
    bat_mv, bat_pct, vbus = battery_once()
    if bat_mv is not None:
        d["bat_mv"] = bat_mv
        d["bat_pct"] = bat_pct
        if vbus is not None:
            # 1 = USB power present: bat_mv is then the charger-loaded pin voltage, not the
            # resting cell voltage. (There is no charge-state GPIO: STAT only drives the LED.)
            d["vbus"] = vbus


def door_packet(state, retry=False):
    d = {"type": "Door", "node": config.CLIENT_ADDRESS, "state": state_name(state)}
    if retry:
        d["retry"] = True
    _add_battery(d)
    return _dumps(d)


def heartbeat_packet(state, boot=False):
    d = {"type": "Heartbeat", "node": config.CLIENT_ADDRESS, "state": state_name(state)}
    if boot:
        d["boot"] = True
    _add_battery(d)
    return _dumps(d)


# --- Radio (lazy: only powered up on wakes that report something) ---------------
_lora = None


def radio(s):
    """Initialise the radio (standby/RX, no TX). Raises if the SX1262 does not answer."""
    global _lora
    if _lora is None:
        from sx1262_ulora import LoRa
        _lora = LoRa(
            this_address=config.CLIENT_ADDRESS,
            freq=config.RF95_FREQ,
            tx_power=config.RF95_POW,
            acks=False,  # a sensor never ACKs anything
            board=config.BOARD,
            retry_timeout_ms=config.ACK_TIMEOUT_MS,
            last_header_id=s["hid"],
            tcxo_mv=config.TCXO_MV,
            tx_enabled=config.TX_ENABLED,
            debug=config.DEBUG,
        )
    return _lora


def send_lora(s, packet, pkt_type):
    """True = delivered (ACKed) or intentionally skipped (TX disabled). False = failed."""
    if len(packet) > config.LORA_MAX_PAYLOAD_LEN:
        print("LoRa packet too large:", len(packet), "bytes")
        print(packet)
        return False
    if not config.TX_ENABLED:
        print("TX disabled, would send %s -> gw %d: %s" % (pkt_type, config.SERVER_ADDRESS, packet))
        try:
            radio(s)  # still bring the radio up so init problems show during bench tests
        except Exception as e:
            print("radio init FAILED:", e)
        return True
    try:
        lora = radio(s)
    except Exception as e:
        print("radio init FAILED:", e)
        return False
    if config.DEBUG or debug_active():
        nxt = (lora.last_header_id + 1) & 0xFF or 1
        print("TX type=%s id=%d -> gw %d: %s" % (pkt_type, nxt, config.SERVER_ADDRESS, packet))
    ok = lora.send_to_wait(packet, config.SERVER_ADDRESS, retries=config.ACK_RETRIES)
    s["hid"] = lora.last_header_id
    if config.DEBUG or debug_active():
        print("ACKed" if ok else "NO ACK")
    return ok


def radio_sleep():
    if _lora is not None:
        _lora.sleep(warm_start=True)


# --- Sleep ---------------------------------------------------------------------
def _hold_list():
    from sx1262_ulora import PINS
    p = PINS[config.BOARD]
    # NSS and NRST high, RXEN low through deep sleep so the SX1262 is not woken/reset.
    return ((p["cs"], 1), (p["reset"], 1), (p["rxen"], 0))


# --- Reed RTC-domain pulls (ESP32-S3) --------------------------------------------
# On the ESP32-S3 the RTC IO pads have their own pull-up/pull-down bits, separate from the
# digital GPIO pulls that Pin(pull=...) sets (soc_caps.h: SOC_GPIO_SUPPORT_RTC_INDEPENDENT).
# EXT0 wake switches the wake pad to the RTC function (sleep_modes.c ext0_wakeup_prepare ->
# rtcio_hal_function_select(RTC)), and the RTC_IO_TOUCH_PAD2 reset default is pull-down ON
# (rtc_io_reg.h: RTC_IO_TOUCH_PAD2_RDE default 1, RUE default 0). That ~45 k pull-down beats
# the ~820 k external pull-up, so a closed node slept with the pin held low and never saw the
# magnet leave. MicroPython exposes no RTC pull API, so set the bits directly.
# GPIO2 = RTC_IO_TOUCH_PAD2_REG = 0x60008400 + 0x8C; bit 27 = RUE (pull-up), bit 28 = RDE (pull-down).
_RTC_IO_GPIO2_REG = 0x6000848C
_RTC_RUE = 1 << 27
_RTC_RDE = 1 << 28


def reed_sleep_pulls():
    """GPIO2 for deep sleep: RTC pull-down off; RTC pull-up off unless REED_SLEEP_RTC_PULLUP.
    Holds the pad so the RTC setting stays put through deep sleep."""
    pin = config.REED_PIN
    if pin == 2:  # register address below is for GPIO2 only
        try:
            Pin(pin).init(hold=False)  # unhold so the RTC bits can be changed
            v = machine.mem32[_RTC_IO_GPIO2_REG]
            v &= ~_RTC_RDE
            if getattr(config, "REED_SLEEP_RTC_PULLUP", False):
                v |= _RTC_RUE
            else:
                v &= ~_RTC_RUE
            machine.mem32[_RTC_IO_GPIO2_REG] = v
        except Exception as e:
            print("reed rtc pulls:", e)
    try:
        # Input, no digital pull, pad held through deep sleep (as the moisture nodes hold
        # their EXT0 probe pin).
        Pin(pin, Pin.IN, pull=None, hold=True)
    except Exception as e:
        print("reed hold:", e)


def release_holds():
    # Must run before touching the radio or reed after a deep-sleep wake.
    try:
        esp32.gpio_deep_sleep_hold(False)
    except Exception:
        pass
    try:
        Pin(config.REED_PIN).init(hold=False)   # reed pad was held for deep sleep
    except Exception:
        pass
    try:
        for n, _ in _hold_list():
            Pin(n).init(hold=False)
    except Exception:
        pass


def hold_pins():
    try:
        for n, v in _hold_list():
            try:
                Pin(n, Pin.OUT, value=v, hold=True)
            except Exception as e:
                print("hold", n, e)
    except Exception as e:
        print("hold list:", e)
    try:
        esp32.gpio_deep_sleep_hold(True)
    except Exception:
        pass


def arm_sleep(state, sleep_s):
    """Arm the reed wake for the OPPOSITE of the current level, plus a timer wake.

    REED_WAKE = "ext0" (default) uses EXT0, which keeps the RTC IO powered during deep sleep.
    EXT1 (REED_WAKE = "ext1") powers the RTC peripherals down; on this board it only woke on
    the high->low edge (door open -> closed) and never on low->high, so it is the fallback.
    CLOSED_POLL_S > 0 additionally wakes a closed node that often to re-read the reed
    (belt and braces if the open-direction wake is ever unreliable)."""
    level_now = config.REED_CLOSED_LEVEL if state == CLOSED else 1 - config.REED_CLOSED_LEVEL
    if level_now == 0:
        wake = getattr(esp32, "WAKEUP_ANY_HIGH", 1)   # low now -> wake when it goes high
    else:
        wake = getattr(esp32, "WAKEUP_ALL_LOW", 0)    # high now -> wake when it goes low
    armed = False
    if getattr(config, "REED_WAKE", "ext0") == "ext0":
        try:
            esp32.wake_on_ext1(None, wake)            # make sure EXT1 is not also armed
        except Exception:
            pass
        try:
            esp32.wake_on_ext0(reed_pin(), 1 if level_now == 0 else 0)  # level: 1 = high, 0 = low
            armed = True
        except Exception as e:
            print("ext0:", e)
    if not armed:
        try:
            esp32.wake_on_ext1(pins=(reed_pin(),), level=wake)
        except Exception as e:
            print("ext1:", e)
    poll = getattr(config, "CLOSED_POLL_S", 0)
    if poll and state == CLOSED:
        sleep_s = min(sleep_s, poll)
    ms = max(1, int(sleep_s)) * 1000
    if config.DEBUG:
        print("deepsleep %d ms, state=%s, %s wake on %s" % (
            ms, state_name(state), "ext0" if armed else "ext1", "HIGH" if level_now == 0 else "LOW"))
        time.sleep_ms(50)  # let the UART flush
    hold_pins()
    reed_sleep_pulls()
    deepsleep(ms)


def next_sleep_s(s, now):
    due = config.HEARTBEAT_S - (now - s["last_hb"])
    if due < 1 or now < s["last_hb"]:
        due = 1
    if s["pending"]:
        due = min(due, config.RETRY_S)
    return due


def battery_sleep(s, state=None):
    """Leave awake/debug mode for the normal battery deep sleep: radio asleep, EXT1 reed
    wake armed for the opposite level, timer wake at the next heartbeat. Never returns."""
    if state is None:
        state = read_reed_stable()
    try:
        save_state(s)
    except Exception:
        pass
    try:
        radio_sleep()
    except Exception:
        pass
    arm_sleep(state, next_sleep_s(s, now_s()))


# --- Debug mode ----------------------------------------------------------------
USB_GONE_PASSES = 3     # debug loop leaves after this many consecutive passes without VBUS
GUARD_PERIOD_MS = 3000  # REPL guard poll period (needs USB_GONE_PASSES polls in a row)
_guard_timer = None
_guard_gone = 0


def debug_active():
    if config.DEBUG_AWAKE:
        return True
    if config.DEBUG_AWAKE_ON_VBUS and config.VBUS_DET_PIN is not None:
        try:
            return Pin(config.VBUS_DET_PIN, Pin.IN).value() == 1
        except Exception:
            return False
    return False


def report_door(s, state, retry=False):
    ok = send_lora(s, door_packet(state, retry=retry), "Door")
    s["pending"] = 0 if ok else config.EVENT_OUTER_RETRIES
    return ok


def debug_loop(s, kind):
    """USB-powered bench mode: stay awake, print reed changes, listen for LoRaLAN
    traffic, send per the TX switch. Ctrl-C = REPL."""
    print("=== door/window sensor DEBUG (awake) node=%d gw=%d wake=%s ===" % (
        config.CLIENT_ADDRESS, config.SERVER_ADDRESS, kind))
    print("TX_ENABLED =", config.TX_ENABLED, " freq =", config.RF95_FREQ, "MHz  tcxo_mv =", config.TCXO_MV)
    lora = None
    try:
        lora = radio(s)
        print("radio init OK (E22-900M22S standby/RX, TX %s)" % ("ON" if config.TX_ENABLED else "OFF"))
    except Exception as e:
        print("radio init FAILED:")
        sys.print_exception(e)
    state = read_reed_stable()
    print("reed: %s (pin=%d, closed level=%d)" % (state_name(state), reed_pin().value(), config.REED_CLOSED_LEVEL))
    now = now_s()
    send_lora(s, heartbeat_packet(state, boot=True), "Heartbeat")
    report_door(s, state)
    s["last"] = state
    s["last_hb"] = now
    save_state(s)
    last_status = time.ticks_ms()
    gone = 0
    while True:
        # USB unplugged (and not forced awake): this is a battery node again. Send one final
        # heartbeat (vbus=0, so the log shows the hand-over), then deep sleep like normal.
        if debug_active():
            gone = 0
        else:
            gone += 1
            if gone >= USB_GONE_PASSES:
                print("USB gone -> battery deep sleep")
                try:
                    battery_once(refresh=True)
                    send_lora(s, heartbeat_packet(state), "Heartbeat")
                    s["last_hb"] = now_s()
                except Exception as e:
                    print("final heartbeat:", e)
                s["last"] = state
                battery_sleep(s, state)
        heard = None
        if lora is not None and config.DEBUG_SNIFF:
            try:
                heard = lora.sniff(config.DEBUG_POLL_MS)
            except Exception as e:
                print("rx error:", e)
                time.sleep_ms(config.DEBUG_POLL_MS)
        else:
            time.sleep_ms(config.DEBUG_POLL_MS)
        if heard:
            print("RX heard to=%d from=%d id=%d flags=0x%02x rssi=%s snr=%s len=%d" % heard)
        if reed_pin().value() != (config.REED_CLOSED_LEVEL if state == CLOSED else 1 - config.REED_CLOSED_LEVEL):
            new = read_reed_stable()
            if new != state:
                print("reed: %s -> %s (pin=%d)" % (state_name(state), state_name(new), reed_pin().value()))
                state = new
                report_door(s, state)
                s["last"] = state
                save_state(s)
        t = now_s()
        if t - s["last_hb"] >= config.DEBUG_HEARTBEAT_S or t < s["last_hb"]:
            send_lora(s, heartbeat_packet(state), "Heartbeat")
            s["last_hb"] = t
            save_state(s)
        if time.ticks_diff(time.ticks_ms(), last_status) >= 10000:
            bm, bp, vb = battery_once(refresh=True)
            print("alive: reed=%s pin=%d bat_mv=%s bat_pct=%s vbus=%s" % (
                state_name(state), reed_pin().value(), bm, bp, vb))
            last_status = time.ticks_ms()


# --- One wake ------------------------------------------------------------------
def run():
    release_holds()
    s = load_state()
    kind = wake_kind()
    boot = kind == "boot"

    if debug_active():
        debug_loop(s, kind)
        return

    state = read_reed_stable()
    now = now_s()
    hb_due = (now - s["last_hb"] >= config.HEARTBEAT_S) or (now < s["last_hb"])

    for _ in range(4):  # re-check the reed if it moved while we were transmitting
        last = s["last"]
        changed = boot or last == UNKNOWN or state != last
        if config.DEBUG:
            print("wake=%s reed=%s last=%s pending=%d hb_due=%s" % (
                kind, state_name(state), last, s["pending"], hb_due))
        if boot:
            print("Door sensor ready node=%d -> gw %d (TX %s)" % (
                config.CLIENT_ADDRESS, config.SERVER_ADDRESS, "on" if config.TX_ENABLED else "OFF"))
            send_lora(s, heartbeat_packet(state, boot=True), "Heartbeat")
            s["last_hb"] = now
            hb_due = False
            report_door(s, state)
            boot = False
        elif changed:
            report_door(s, state)
        elif s["pending"]:
            ok = send_lora(s, door_packet(state, retry=True), "Door")
            s["pending"] = 0 if ok else s["pending"] - 1
        if hb_due:
            send_lora(s, heartbeat_packet(state), "Heartbeat")
            s["last_hb"] = now  # next one in HEARTBEAT_S even if unACKed (saves battery)
            hb_due = False
        s["last"] = state
        save_state(s)
        again = read_reed_stable()
        if again == state:
            break
        state = again

    save_state(s)
    radio_sleep()
    arm_sleep(state, next_sleep_s(s, now_s()))


def _cold_boot():
    try:
        return reset_cause() != DEEPSLEEP_RESET
    except Exception:
        return True


def _guard_run(_=None):
    """Runs from the scheduler (also while the REPL waits for input). If we are sitting awake
    at the REPL and USB has been unplugged, this is a battery node: deep sleep."""
    global _guard_gone
    try:
        if debug_active():
            _guard_gone = 0
            return
        _guard_gone += 1
        if _guard_gone >= USB_GONE_PASSES:
            battery_sleep(load_state())
    except Exception:
        pass


def _guard_tick(_t):
    try:
        micropython.schedule(_guard_run, 0)
    except Exception:
        pass


def repl_guard():
    """Called when we stop at the REPL on USB power. A periodic timer notices when USB goes
    away and deep sleeps, so a node left at the REPL can never sit awake on battery."""
    global _guard_timer
    if _guard_timer is not None or micropython is None:
        return
    try:
        _guard_timer = machine.Timer(0)
        _guard_timer.init(period=GUARD_PERIOD_MS, mode=machine.Timer.PERIODIC, callback=_guard_tick)
    except Exception as e:
        print("repl guard:", e)


def _guard_stop():
    global _guard_timer, _guard_gone
    _guard_gone = 0
    if _guard_timer is not None:
        try:
            _guard_timer.deinit()
        except Exception:
            pass
        _guard_timer = None


def _battery_fallback(delay_s):
    # Don't sit awake on battery: radio asleep, then sleep and retry (or heartbeat).
    try:
        radio_sleep()
    except Exception:
        pass
    try:
        arm_sleep(read_reed_stable(), delay_s)
    except Exception:
        try:
            hold_pins()
        except Exception:
            pass
        try:
            reed_sleep_pulls()
        except Exception:
            pass
        time.sleep_ms(500)
        deepsleep(delay_s * 1000)


def start():
    _guard_stop()  # main.start() re-run from the REPL: the debug loop handles USB removal itself
    try:
        if _cold_boot() and config.BOOT_GRACE_S:
            # USB console grace on power-up only; deep-sleep wakes go straight to work.
            print("door sensor: starting in %ds (Ctrl-C for REPL)" % config.BOOT_GRACE_S)
            time.sleep(config.BOOT_GRACE_S)
        run()
    except KeyboardInterrupt:
        print("REPL - import main; main.start() to run the node")
        if debug_active():
            repl_guard()  # stay at the REPL while USB is present; sleep once it is gone
            return
        battery_sleep(load_state())
    except Exception as e:
        sys.print_exception(e)
        if debug_active():
            repl_guard()
            return  # stay awake in the REPL on USB power
        _battery_fallback(config.RETRY_S)


if __name__ == "__main__":
    start()
