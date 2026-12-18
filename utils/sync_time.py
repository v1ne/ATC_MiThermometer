#!/usr/bin/env python3
"""Set the clock of pvvx thermohygrometers and correct its rate.
"""
import argparse
import asyncio
import calendar
import math
import struct
import sys
import time
from datetime import datetime, timezone

from bleak import BleakClient, BleakScanner

CMD_CHAR = "00001f1f-0000-1000-8000-00805f9b34fb"
CMD_UTC_TIME = 0x23
CMD_TADJUST = 0x24
CMD_CFG = 0x55
FLG3_CLOCK_ONLY = 0x10  # cfg.flg3.clock_only in src/inc/app.h
STEP_NOMINAL = 16_000_000  # ticks of 1/16 us that the device counts as one second
MIN_ELAPSED = 12 * 3600  # the reading is only good to about 1 s, so short intervals are mostly noise
MIN_DRIFT = 1.5
# An uncorrected clock can be off by 1000 ppm; far more means it was set wrongly, not that it drifted.
MAX_CHANGE_PPM = 2000
CLAMP_PPM = 500
MIN_DELTA, MAX_DELTA = -0x8000, 0x7FFF


def local_epoch(now):
    # The display renders the counter without any timezone handling, so it must hold local wall-clock time.
    return calendar.timegm(time.localtime(now)) + now % 1


def utc_offsets(wall):
    """UTC offsets the host's zone gives a local wall-clock epoch; two values if that time is ambiguous."""
    naive = datetime.fromtimestamp(wall, timezone.utc).replace(tzinfo=None)
    return {naive.replace(fold=f).astimezone().utcoffset() for f in (0, 1)}


def to_ppm(step):
    return (step - STEP_NOMINAL) / STEP_NOMINAL * 1e6


def corrected_step(step, device, last_set, now, clamp=True):
    """Return (new step or None, reason) from a reading taken at Unix time `now`."""
    if not last_set:
        return None, "never set since power-up"
    # The device stores no zone, so this assumes it was last set to this host's local time.
    if utc_offsets(last_set) != {datetime.fromtimestamp(now).astimezone().utcoffset()}:
        return None, "UTC offset differs from when it was last set"
    drift = device - local_epoch(now)
    counted = device - last_set
    actual = counted - drift
    if counted < MIN_ELAPSED or actual < MIN_ELAPSED:
        return None, "set too recently to measure"
    if abs(drift) < MIN_DRIFT:
        return None, "drift is within the measurement error"
    ppm = drift / actual * 1e6
    if abs(ppm) > MAX_CHANGE_PPM:
        return None, f"implausible drift of {ppm:+.0f} ppm"
    reason = f"drift of {ppm:+.0f} ppm ({ppm * 0.0864:+.1f} s/day)"
    if clamp and abs(ppm) > CLAMP_PPM:
        ppm = math.copysign(CLAMP_PPM, ppm)
        reason += f", WARNING: change clamped to {ppm:+.0f} ppm (see --no-clamp-offset)"
    new = round(step * (1 + ppm / 1e6))
    if not MIN_DELTA <= new - STEP_NOMINAL <= MAX_DELTA:
        return None, "correction exceeds the device's range"
    return new, reason


async def request(client, replies, cmd, payload=b"", sends=1):
    """Send a command and return the reply without its command byte."""
    while not replies.empty():
        replies.get_nowait()
    for _ in range(sends):
        await client.write_gatt_char(CMD_CHAR, bytes([cmd]) + payload, response=False)
        try:
            r = await asyncio.wait_for(replies.get(), 3)
        except asyncio.TimeoutError:
            continue
        if len(r) < 5 or r[0] != cmd:
            raise RuntimeError(f"unexpected reply {r.hex()}")
        return r[1:]
    raise RuntimeError(f"no reply to command {cmd:#04x}")


def parse_time(reply):
    """Return (device time, time it was last set to or 0)."""
    return struct.unpack("<II", reply[:8].ljust(8, b"\0"))


async def get_step(client, replies):
    return struct.unpack("<I", (await request(client, replies, CMD_TADJUST, sends=2))[:4])[0]


async def set_step(client, replies, step):
    payload = struct.pack("<h", step - STEP_NOMINAL)
    got = struct.unpack("<I", (await request(client, replies, CMD_TADJUST, payload, sends=3))[:4])[0]
    if got != step:
        raise RuntimeError(f"clock step reads {got} after setting {step}")


async def write_offset(mac, client, replies, step):
    await set_step(client, replies, step)
    print(f"{mac}: offset set to {to_ppm(step):+.1f} ppm")


async def set_clock_mode(mac, client, replies, on):
    # The reply is the firmware version followed by cfg_t; only the config goes back.
    cfg = bytearray((await request(client, replies, CMD_CFG, sends=2))[1:])
    cfg[2] = cfg[2] | FLG3_CLOCK_ONLY if on else cfg[2] & ~FLG3_CLOCK_ONLY
    got = (await request(client, replies, CMD_CFG, bytes(cfg), sends=2))[1:]
    if got != cfg:
        raise RuntimeError(f"config reads {got.hex()} after writing {cfg.hex()}")
    print(f"{mac}: clock mode {'on' if on else 'off'}")


async def sync(mac, args, pending):
    """Run one attempt. `pending` carries a computed step over to a retry, which could not measure it again."""
    dev = await BleakScanner.find_device_by_address(mac, timeout=args.scan_timeout)
    if dev is None:
        raise RuntimeError("not found while scanning")
    async with BleakClient(dev, timeout=20) as client:
        replies = asyncio.Queue()
        await client.start_notify(CMD_CHAR, lambda _, d: replies.put_nowait(bytes(d)))
        # The firmware tends to drop the first command after connecting.
        device, last_set = parse_time(await request(client, replies, CMD_UTC_TIME, sends=4))
        now = time.time()
        drift = device - local_epoch(now)
        if not last_set:
            print(f"{mac}: never set since power-up")
        else:
            print(f"{mac}: off by {drift:+.0f} s, {(device - last_set) / 3600:.1f} h after it was last set")

        if args.clock_mode:
            await set_clock_mode(mac, client, replies, args.clock_mode == "on")
            return

        if args.offset is not None:
            await write_offset(mac, client, replies, args.offset)
            return

        if not args.only_time and not pending:
            step = await get_step(client, replies)
            new_step, reason = corrected_step(step, device, last_set, now, not args.no_clamp_offset)
            action = "keep" if new_step is None else f"change to {to_ppm(new_step):+.1f} ppm"
            print(f"{mac}: offset {to_ppm(step):+.1f} ppm, {action}: {reason}",
                  file=sys.stderr if "WARNING" in reason else sys.stdout)
            if new_step is not None:
                pending.append(new_step)
        if args.check:
            return

        if not args.only_offset:
            # Aim for the start of a second, as the counter has no sub-second part.
            target = math.ceil(time.time() + 0.2)
            await asyncio.sleep(target - time.time())
            want = int(local_epoch(target))
            got, _ = parse_time(await request(client, replies, CMD_UTC_TIME, struct.pack("<I", want)))
            if abs(got - want) > 2:
                raise RuntimeError(f"clock reads {got} after setting {want}")
            print(f"{mac}: set to {time.strftime('%F %T', time.gmtime(got))}")
        if pending:
            await write_offset(mac, client, replies, pending[0])


async def sync_with_retries(mac, args):
    pending = []
    for attempt in range(1, args.tries + 1):
        try:
            await sync(mac, args, pending)
            return True
        except Exception as e:
            print(f"{mac}: attempt {attempt}/{args.tries}: {type(e).__name__}: {e}", file=sys.stderr)
            if attempt < args.tries:
                # Grow the pause: a busy or resetting adapter needs several seconds to come back.
                await asyncio.sleep(min(4 * attempt, 12))
    return False


async def sync_within(mac, args):
    """Retry until success, or give up after args.max_time seconds."""
    try:
        # Cancelling disconnects cleanly; being killed from outside can leave BlueZ busy for the next run.
        return await asyncio.wait_for(sync_with_retries(mac, args), args.max_time)
    except asyncio.TimeoutError:
        print(f"{mac}: gave up after {args.max_time:.0f} s", file=sys.stderr)
        return False


def offset_step(text):
    """Parse an offset in ppm into a clock step."""
    ppm = float(text)
    lo, hi = to_ppm(STEP_NOMINAL + MIN_DELTA), to_ppm(STEP_NOMINAL + MAX_DELTA)
    if not lo <= ppm <= hi:
        raise argparse.ArgumentTypeError(f"{text} is outside {lo:.0f}..{hi:.0f} ppm")
    return STEP_NOMINAL + round(ppm * STEP_NOMINAL / 1e6)


async def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mac", nargs="+")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="change nothing, only report")
    mode.add_argument("--only-time", action="store_true", help="set the time, leave the offset alone")
    mode.add_argument("--only-offset", action="store_true",
                      help="correct the offset from the measured drift, leave the time alone")
    mode.add_argument("--offset", type=offset_step, metavar="PPM",
                      help="set the offset to PPM without any checks, leave the time alone")
    mode.add_argument("--clock-mode", choices=("on", "off"),
                      help="LYWSD03MMC with the clock_only firmware: always show the time, change nothing else")
    ap.add_argument("--no-clamp-offset", action="store_true",
                    help=f"allow a measured change of more than {CLAMP_PPM} ppm at once")
    ap.add_argument("--tries", type=int, default=5)
    ap.add_argument("--max-time", type=float, metavar="SECONDS", help="give up on a device after this time")
    ap.add_argument("--scan-timeout", type=float, default=20)
    args = ap.parse_args()
    # One at a time: BlueZ handles parallel connection attempts on one adapter poorly.
    results = [await sync_within(mac, args) for mac in args.mac]
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
