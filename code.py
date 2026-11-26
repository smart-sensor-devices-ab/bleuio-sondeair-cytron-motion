# Automatic plant watering: a SondeAir rhT sensor (SSD014) heard through a
# BleuIO on the Cytron MOTION 2350 Pro's USB-A host port, and a small DC pump
# on motor channel M1.
#
# The pump runs when the air is warm and dry: above TEMP_ABOVE_C and below
# RH_BELOW_PCT, in readings that are fresh and plausible, for CONFIRM_S in a
# row. Each run lasts PUMP_SECONDS at most, and the runs are spaced by
# COOLDOWN_S and capped at MAX_RUNS_PER_DAY.
#
# The sensor measures the air, not the soil. Warm, dry air says nothing certain
# about whether a plant needs water, so this is a demonstration to watch, not
# an irrigation system to leave alone.
import time
import json
import binascii
import board
import digitalio
import pwmio
import usb_host
import usb.core
import microcontroller
import watchdog
import supervisor
import asyncio

# --- SETTINGS ----------------------------------------------------------------
# Which sensor to follow: None takes the first SondeAir rhT heard; an id as the
# SondeAir app shows it ("A1A2A3") follows that one only.
SENSOR_ID = None

# When to water. Indoors in a Nordic winter the air is dry but seldom warm, so
# these rarely trigger; a hairdryer held at the sensor raises the temperature
# and lowers the humidity together, which meets both at once.
TEMP_ABOVE_C = 28.0
RH_BELOW_PCT = 40.0
CONFIRM_S = 10             # both conditions must hold this long ...
CONFIRM_READINGS = 3       # ... over at least this many readings
STALE_S = 30               # a reading older than this counts for nothing

# How much to water.
PUMP_SECONDS = 3.0         # one run; never more than PUMP_MAX_S whatever this says
PUMP_MAX_S = 3.0
COOLDOWN_S = 30 * 60       # at least this long between the starts of two runs
MAX_RUNS_PER_DAY = 6       # in any 24 hours

# The pump on motor channel M1. The FIT0910 is rated 3-6 V. If the board's
# motor supply is higher, PUMP_DUTY limits the average voltage the pump sees:
# 6 V from a 9 V supply is 0.66. Measure before trusting it. PUMP_REVERSE swaps
# M1A and M1B if the pump turns the wrong way.
PUMP_DUTY = 1.0
PUMP_PWM_HZ = 1000
PUMP_REVERSE = False

# The watchdog restarts the board if the program hangs, and the pump pins come
# up off after a restart. When the program ends -- Ctrl-C at the console, or
# an error -- CircuitPython stops the watchdog itself.
WATCHDOG_S = 8.0

# --- THE PUMP --------------------------------------------------------------------
# Set up first of all, before anything that can wait, so that the pump is off
# from the first moment, whatever the pins were doing before.
_pump_pin = pwmio.PWMOut(board.M1B if PUMP_REVERSE else board.M1A,
                         frequency=PUMP_PWM_HZ, duty_cycle=0)
_pump_low = digitalio.DigitalInOut(board.M1A if PUMP_REVERSE else board.M1B)
_pump_low.switch_to_output(value=False)
pump_on_until = None       # ms; None while the pump is off


def now_ms():
    """Milliseconds since start, as an integer: time.monotonic() is a 32-bit
    float on this board and loses its fractions after a few days."""
    return time.monotonic_ns() // 1_000_000


def pump_off():
    global pump_on_until
    _pump_pin.duty_cycle = 0
    pump_on_until = None


def pump_start(seconds):
    global pump_on_until
    seconds = max(0.0, min(seconds, PUMP_MAX_S))
    pump_on_until = now_ms() + int(seconds * 1000)
    _pump_pin.duty_cycle = int(max(0.0, min(PUMP_DUTY, 1.0)) * 65535)


pump_off()

# A record in non-volatile memory that a run is under way. If the board
# restarts with it set, the last run was cut short by a restart -- a fault, a
# watchdog, a brown-out from the pump itself -- and watering waits a full
# COOLDOWN_S, so that a fault that restarts the board does not water on every
# start.
NVM_FLAG = b"PUMP"
interrupted_run = microcontroller.nvm[0:4] == NVM_FLAG
if interrupted_run:
    microcontroller.nvm[0:4] = b"\x00\x00\x00\x00"
    print("The last run was cut short by a restart: no watering for "
          f"{COOLDOWN_S // 60} minutes")

# --- THE DONGLE ----------------------------------------------------------------
try:
    print("Initializing USB Host via microcontroller pins...")
    uh = usb_host.Port(microcontroller.pin.GPIO24, microcontroller.pin.GPIO25)
    print("USB Host successfully initialized!")
except Exception as e:
    print("USB Host already running or initialization failed:", e)

# The standard BleuIO and BleuIO Pro both run as 2DCF:6002. Each has a
# bootloader with an ID of its own for its first seconds after power-up; it is
# not looked for, so the program simply waits until the dongle has started.
BLEUIO_VID = 0x2DCF
BLEUIO_PID = 0x6002
endpoint_out = 0x02
endpoint_in = 0x81
device = None
device_serial = None


def open_dongle():
    """Find BleuIO and make it ready to talk: its configuration, then DTR and
    RTS, without which it sends nothing back. Done again before every scan, so
    that a dongle unplugged and put back, or swapped for another, is found;
    the old device object would only answer with errors. None while there is
    no dongle."""
    global device, device_serial
    d = usb.core.find(idVendor=BLEUIO_VID, idProduct=BLEUIO_PID)
    if d is None:
        return None
    try:
        d.set_configuration()
        d.ctrl_transfer(0x21, 0x22, 0x03, 0, None)
        serial = d.serial_number
    except Exception as e:
        print("BleuIO found but not ready:", e)
        return None
    if serial != device_serial:
        print(f"BleuIO found: {d.product} {serial}")
        device_serial = serial
    device = d
    return d


print("Waiting for BleuIO dongle to be connected...")
while open_dongle() is None:
    time.sleep(1)

# --- SONDEAIR ------------------------------------------------------------------
# SondeAir shares HibouAir's company id, 0x075B, sent as 5B 07 after the
# manufacturer-data type FF. The rhT sensor is beacon 0x07, so FF5B0707 passes
# it and nothing from HibouAir, whose readings are beacon 0x05. Offsets count
# from the company id:
#   0 company id, 2 beacon 0x07, 3 board type 0x02, 4-6 board id,
#   7 temperature in hundredths of a degree, signed, little endian,
#   9 humidity, whole percent, 10 its hundredths, 11 battery (raw ADC value).
SCAN_FILTER = "FF5B0707"
BEACON_RHT = 0x07
BOARD_RHT = 0x02

# The latest reading from the sensor being followed.
reading = None             # {"id", "temp_c", "rh_pct", "battery", "ms"}


def manufacturer_data(adv):
    """The manufacturer-specific data in an advertisement, from the company id
    on, if it is Smart Sensor Devices'; otherwise None."""
    i = 0
    while i + 1 < len(adv):
        n = adv[i]
        if n == 0 or i + 1 + n > len(adv):
            break
        if adv[i + 1] == 0xFF and n >= 3 and adv[i + 2] == 0x5B and adv[i + 3] == 0x07:
            return adv[i + 2:i + 1 + n]
        i += n + 1
    return None


def u16(p, i):
    return p[i] | (p[i + 1] << 8)


def s16(p, i):
    v = u16(p, i)
    return v - 0x10000 if v & 0x8000 else v


def decode_rht(p):
    """A SondeAir rhT frame as a dict, or None if it is not one or does not
    make sense: a wrong reading must not water."""
    if len(p) < 13 or p[2] != BEACON_RHT:
        return None
    if p[3] != BOARD_RHT:
        print(f"SondeAir beacon 0x07 with board type {p[3]:#04x}, which is not documented")
    temp = s16(p, 7) / 100
    if p[10] > 99:
        return None
    rh = p[9] + p[10] / 100
    if not (-40 <= temp <= 85 and 0 <= rh <= 100):
        return None
    return {"id": "%02X%02X%02X" % (p[4], p[5], p[6]),
            "temp_c": temp, "rh_pct": rh, "battery": u16(p, 11)}


last_print = 0


def take_scan_line(msg):
    global reading, last_print
    try:
        adv = binascii.unhexlify(msg.get("data", ""))
    except Exception:
        return
    p = manufacturer_data(adv)
    if p is None:
        return
    r = decode_rht(p)
    if r is None or SENSOR_ID not in (None, r["id"]):
        return
    if reading is not None and SENSOR_ID is None and r["id"] != reading["id"] \
            and now_ms() - reading["ms"] < STALE_S * 1000:
        return             # following the first sensor heard while it lasts
    r["ms"] = now_ms()
    reading = r
    if r["ms"] - last_print >= 10_000:
        last_print = r["ms"]
        print(f"[SondeAir {r['id']}] {r['temp_c']:.2f} C  {r['rh_pct']:.2f} %RH")


# --- TALKING TO THE DONGLE -----------------------------------------------------
# What the dongle says arrives in 64-byte pieces that ignore line ends, so the
# reader keeps the remainder and hands on whole lines only. Scan results go to
# take_scan_line; everything else waits in `replies` for a command.
replies = []
last_scan_line = 0
last_rx = 0
discarding = False


def to_text(raw):
    """A line as text. A line cut short by Ctrl-C can end in half a character;
    it costs that line and nothing else."""
    try:
        return raw.decode("utf-8").strip()
    except Exception:
        return "".join(chr(c) for c in raw if 32 <= c < 127).strip()


def take_line(line):
    global last_scan_line
    if line.startswith("{"):
        try:
            msg = json.loads(line)
        except ValueError:
            msg = None
        if isinstance(msg, dict) and "SF" in msg:
            last_scan_line = now_ms()
            take_scan_line(msg)
            return
    replies.append(line)
    if len(replies) > 20:
        replies.pop(0)


async def read_from_dongle():
    global last_rx
    buf = bytearray(64)
    pending = b""
    while True:
        try:
            n = device.read(endpoint_in, buf, timeout=10)
            if n > 0:
                last_rx = now_ms()
                if discarding:
                    pending = b""
                else:
                    pending += bytes(buf[:n])
                    # The line leaves `pending` before it is looked at, so one
                    # that cannot be understood is gone, not read again.
                    while True:
                        cut = -1
                        for i, c in enumerate(pending):
                            if c == 10 or c == 13:
                                cut = i
                                break
                        if cut < 0:
                            break
                        raw = pending[:cut]
                        pending = pending[cut + 1:]
                        line = to_text(raw)
                        if line:
                            take_line(line)
                    if len(pending) > 1024:
                        pending = b""
        except Exception:
            pass           # a timeout, or no dongle: nothing to read
        await asyncio.sleep(0.01)


async def send(cmd):
    print(f"[Sending]: {cmd}")
    try:
        device.write(endpoint_out, (cmd + "\r").encode())
    except Exception as e:
        print(f"Error writing to USB: {e}")


async def stop_scan():
    """Ctrl-C, three times, ends a scan left running from before; then what the
    dongle still had queued is thrown away until it has been quiet for 0.3 s."""
    global discarding
    discarding = True
    for _ in range(3):
        try:
            device.write(endpoint_out, b"\x03")
        except Exception as e:
            print(f"Error writing to USB: {e}")
        await asyncio.sleep(0.15)
    end = now_ms() + 3000
    while now_ms() < end and now_ms() - last_rx < 300:
        await asyncio.sleep(0.05)
    discarding = False
    replies.clear()


async def command(cmd, want, timeout=2.0, tries=3):
    for _ in range(tries):
        replies.clear()
        await send(cmd)
        end = now_ms() + int(timeout * 1000)
        while now_ms() < end:
            if any(w in line for line in replies for w in want):
                return True
            await asyncio.sleep(0.05)
        print(f"No answer to {cmd}; trying again")
    print(f"The dongle never answered {cmd}")
    return False


async def start_scan():
    while open_dongle() is None:
        await asyncio.sleep(1)
    await stop_scan()
    await command("ATE0", ("ECHO OFF", '"err":0'))
    await command("ATV1", ("VERBOSE ON", '"err":0'))
    # Scanning needs the central role. BleuIO Pro starts in one that scans,
    # but the standard BleuIO starts as a peripheral and refuses with "Wrong
    # GAP role". A dongle already central answers "already done".
    await command("AT+CENTRAL", ('"err":0', "already done", "CENTRAL"))
    await send("AT+FINDSCANDATA=" + SCAN_FILTER)


async def keep_scanning():
    """The scan runs until stopped; if nothing has come for 15 s it has stopped
    anyway, or the dongle was unplugged and put back, so start it again."""
    global last_scan_line
    await asyncio.sleep(1)
    print("Starting the SondeAir scan...")
    await start_scan()
    last_scan_line = now_ms()
    while True:
        await asyncio.sleep(1)
        if now_ms() - last_scan_line > 15_000:
            print("Nothing heard for 15 s; starting the scan again")
            await start_scan()
            last_scan_line = now_ms()


# --- DECIDING ------------------------------------------------------------------
def conditions_met(r):
    return r["temp_c"] > TEMP_ABOVE_C and r["rh_pct"] < RH_BELOW_PCT


async def decide():
    """Once a second: is there a fresh reading, has it been warm and dry for
    long enough, and do the cooldown and the daily cap allow a run?"""
    runs = []              # start times, ms, of the runs in the last 24 hours
    # After a run cut short by a restart, the first run waits a full cooldown.
    hold_until = now_ms() + COOLDOWN_S * 1000 if interrupted_run else 0
    since = None           # when the conditions began to hold
    seen = 0               # readings that met them since then
    last_ms = None
    said = None

    def say(what):
        nonlocal said
        if what != said:
            said = what
            print(what)

    while True:
        await asyncio.sleep(1)
        t = now_ms()
        runs[:] = [r for r in runs if t - r < 86_400_000]
        r = reading

        if r is None or t - r["ms"] > STALE_S * 1000:
            since, seen = None, 0
            say("No fresh reading: not watering")
            continue
        if not conditions_met(r):
            since, seen = None, 0
            say(f"{r['temp_c']:.1f} C, {r['rh_pct']:.1f} %RH: no need to water")
            continue
        if r["ms"] != last_ms:
            last_ms = r["ms"]
            seen += 1
        if since is None:
            since = t
            say(f"{r['temp_c']:.1f} C, {r['rh_pct']:.1f} %RH: warm and dry; "
                f"waiting {CONFIRM_S} s to be sure")
            continue
        if t - since < CONFIRM_S * 1000 or seen < CONFIRM_READINGS:
            continue
        if pump_on_until is not None:
            continue
        if t < hold_until:
            say(f"Warm and dry, but holding off for {COOLDOWN_S} s after a run cut "
                "short by a restart")
            continue
        if runs and t - runs[-1] < COOLDOWN_S * 1000:
            say(f"Warm and dry, but within {COOLDOWN_S} s of the last run")
            continue
        if len(runs) >= MAX_RUNS_PER_DAY:
            say(f"Warm and dry, but {len(runs)} runs in 24 hours is the limit")
            continue

        # The run is recorded before the pump starts, here and in flash, so
        # that nothing going wrong from now on can skip the cooldown.
        runs.append(t)
        microcontroller.nvm[0:4] = NVM_FLAG
        seconds = min(PUMP_SECONDS, PUMP_MAX_S)
        print(f"WATERING for {seconds:.1f} s ({r['temp_c']:.1f} C, {r['rh_pct']:.1f} %RH; "
              f"run {len(runs)} in 24 hours)")
        pump_start(seconds)
        said = None
        since, seen = None, 0


async def run_pump():
    """Ends each run at its deadline, and feeds the watchdog. Both are here, in
    one short loop, so that if this loop stops, the watchdog restarts the board
    and the pump comes up off."""
    wd = microcontroller.watchdog
    wd.timeout = WATCHDOG_S
    wd.mode = watchdog.WatchDogMode.RESET
    while True:
        if pump_on_until is not None and now_ms() >= pump_on_until:
            pump_off()
            microcontroller.nvm[0:4] = b"\x00\x00\x00\x00"
            print("Pump off")
        wd.feed()
        await asyncio.sleep(0.02)


async def main():
    await asyncio.gather(asyncio.create_task(read_from_dongle()),
                         asyncio.create_task(keep_scanning()),
                         asyncio.create_task(decide()),
                         asyncio.create_task(run_pump()))


try:
    asyncio.run(main())
except KeyboardInterrupt:
    pump_off()
    raise
except Exception as e:
    # Anything else is a bug. The pump goes off at once, and the program starts
    # again after a pause rather than leaving the plant unwatched for good. A
    # run the error cut short still holds off the next one, through the flag.
    pump_off()
    print("Stopped by an error:", repr(e))
    print("Starting again in 5 s")
    time.sleep(5)          # less than WATCHDOG_S, which is still running here
    supervisor.reload()
finally:
    pump_off()
