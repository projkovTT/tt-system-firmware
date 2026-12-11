#!/usr/bin/env python3

# Copyright (c) 2026 Tenstorrent AI ULC
# SPDX-License-Identifier: Apache-2.0

"""
Measure the achieved SMC telemetry update period over PCIe using pyluwen.

See doc/services/telemetry/update_rate.rst for the analysis and pass criteria.

By default this is read-only: it polls TAG_TIMER_HEARTBEAT at whatever interval the
firmware is currently using and reports the achieved period, how often other tags
changed, and the DVFS counters (GET only). It sends no message and resets nothing.

With --apply it also sends TT_SUB_MSG_SET_TELEMETRY_UPDATE_INTERVAL for each value in
--intervals, clears the DVFS counters before each step, and always restores the
default interval (0) before exiting, including after Ctrl-C or a failed step. The
setting is volatile, so any SMC reset also restores 100 ms.

It never reads Tensix or other tile L1. Only the ARC scratch registers, the telemetry
table in ARC memory and ARC messages are used. ARC status is read first and after every
step as a control, and the sweep stops if it is not 0xc0de....
"""

import argparse
import errno
import statistics
import sys
import time

import dump_telemetry
import pcie_utils

ARC_STATUS_ADDR = 0x80030060
ARC_STATUS_OK = 0xC0DE

TT_SMC_MSG_COUNTER = 0x35
TT_SMC_MSG_CHARACTERISATION = 0xC6
TT_SUB_MSG_SET_TELEMETRY_UPDATE_INTERVAL = 0x5
COUNTER_CMD_GET = 0
COUNTER_CMD_CLEAR = 1
COUNTER_BANK_DVFS = 1
DVFS_COUNTERS = ("dropped_ticks", "max_period_us", "max_pass_us")

TAG_UPDATE_TELEM_SPEED = 5
TAG_VCORE = 6
TAG_ASIC_TEMPERATURE = 11
TAG_ETH_LIVE_STATUS = 21
TAG_TIMER_HEARTBEAT = 32
TAG_MAX_GDDR_TEMP = 51
WATCHED_TAGS = {
    TAG_VCORE: "VCORE",
    TAG_ASIC_TEMPERATURE: "ASIC_TEMPERATURE",
    TAG_ETH_LIVE_STATUS: "ETH_LIVE_STATUS",
    TAG_MAX_GDDR_TEMP: "MAX_GDDR_TEMP",
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Measure the achieved SMC telemetry update period.",
        allow_abbrev=False,
    )
    parser.add_argument("--asic-id", type=int, default=0, help="Chip to test.")
    parser.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="Seconds to poll per step (default: 10).",
    )
    parser.add_argument(
        "--intervals",
        type=int,
        nargs="+",
        default=[],
        metavar="MS",
        help="Intervals in ms to sweep, in order. Needs --apply.",
    )
    parser.add_argument(
        "--apply",
        action="store_true",
        help="Send the interval message and clear DVFS counters. Without this the "
        "script is read-only.",
    )
    return parser.parse_args()


def arc_status_ok(chip):
    status = chip.axi_read32(ARC_STATUS_ADDR)
    return (status >> 16) == ARC_STATUS_OK, status


def arc_msg(chip, code, arg):
    resp = chip.as_bh().arc_msg_buf([code, arg, 0, 0, 0, 0, 0, 0])
    return resp[0], resp[2]


def set_interval(chip, interval_ms):
    rc, _ = arc_msg(
        chip,
        TT_SMC_MSG_CHARACTERISATION | (TT_SUB_MSG_SET_TELEMETRY_UPDATE_INTERVAL << 8),
        interval_ms,
    )
    return rc


def dvfs_counter(chip, cmd, index):
    return arc_msg(
        chip,
        TT_SMC_MSG_COUNTER,
        cmd | (COUNTER_BANK_DVFS << 8) | (index << 16),
    )


def read_dvfs(chip):
    out = {}
    for i, name in enumerate(DVFS_COUNTERS):
        rc, val = dvfs_counter(chip, COUNTER_CMD_GET, i)
        out[name] = val if rc == 0 else None
    return out


def clear_dvfs(chip):
    for i in range(len(DVFS_COUNTERS)):
        rc, _ = dvfs_counter(chip, COUNTER_CMD_CLEAR, i)
        if rc != 0:
            return False
    return True


def poll(chip, data_addr, offsets, duration):
    """Poll the table as fast as possible. Returns (samples, read_costs)."""
    heartbeat_addr = data_addr + 4 * offsets[TAG_TIMER_HEARTBEAT]
    watched = {
        tag: data_addr + 4 * offsets[tag] for tag in WATCHED_TAGS if tag in offsets
    }
    clock = time.perf_counter
    last_hb = None
    change_times = []
    changes = {tag: 0 for tag in watched}
    last_val = {tag: None for tag in watched}
    costs = []
    end = clock() + duration
    while True:
        t0 = clock()
        if t0 >= end:
            break
        hb = chip.axi_read32(heartbeat_addr)
        t1 = clock()
        costs.append(t1 - t0)
        if hb != last_hb:
            if last_hb is not None:
                change_times.append((t1, (hb - last_hb) & 0xFFFFFFFF))
            last_hb = hb
        for tag, addr in watched.items():
            val = chip.axi_read32(addr)
            if last_val[tag] is not None and val != last_val[tag]:
                changes[tag] += 1
            last_val[tag] = val
    return change_times, costs, changes


def summarize(label, change_times, costs, changes, dvfs, duration):
    # Time between heartbeat changes, divided by how many passes that change covers.
    # The host read cost is the resolution limit, so report it as the error bar.
    periods = []
    for (t_prev, _), (t_cur, delta) in zip(change_times, change_times[1:]):
        if delta > 0:
            periods.append((t_cur - t_prev) / delta * 1000.0)
    skipped = sum(delta - 1 for _, delta in change_times if delta > 1)
    total_passes = sum(delta for _, delta in change_times)
    print(f"--- {label} ---")
    if not periods:
        print("  no heartbeat changes seen")
    else:
        periods.sort()
        p99 = periods[min(len(periods) - 1, int(len(periods) * 0.99))]
        print(
            f"  achieved period ms: mean {duration * 1000.0 / max(total_passes, 1):.3f}"
            f"  median {statistics.median(periods):.3f}  p99 {p99:.3f}"
            f"  max {periods[-1]:.3f}"
        )
    print(
        f"  passes observed {total_passes}, passes missed between polls {skipped}, "
        f"polls {len(costs)}"
    )
    if costs:
        print(
            f"  host read cost us: median {statistics.median(costs) * 1e6:.1f}"
            f"  max {max(costs) * 1e6:.1f} (resolution limit)"
        )
    for tag, count in changes.items():
        print(f"  {WATCHED_TAGS[tag]:<18} changed {count} times")
    if dvfs:
        print("  dvfs " + "  ".join(f"{k}={v}" for k, v in dvfs.items()))


def main():
    args = parse_args()
    if args.intervals and not args.apply:
        print("--intervals needs --apply (default is read-only).", file=sys.stderr)
        return errno.EINVAL
    if any(i < 1 for i in args.intervals):
        print("Intervals must be at least 1 ms.", file=sys.stderr)
        return errno.EINVAL

    chip = pcie_utils.get_chip(args.asic_id, rescan_on_fail=False)
    ok, status = arc_status_ok(chip)
    if not ok:
        print(f"ARC status control failed: 0x{status:08x}. Not touching the chip.")
        return errno.EIO

    _, _, data_addr, entries = dump_telemetry.read_tag_table(chip)
    offsets = dict(entries)
    if TAG_TIMER_HEARTBEAT not in offsets:
        print("TAG_TIMER_HEARTBEAT not present in this telemetry table.")
        return errno.ENOENT

    def current_interval():
        return chip.axi_read32(data_addr + 4 * offsets[TAG_UPDATE_TELEM_SPEED])

    steps = args.intervals if args.intervals else [None]
    rc = 0
    try:
        for interval in steps:
            if interval is not None:
                if set_interval(chip, interval) != 0:
                    print(f"Setting {interval} ms was rejected, stopping.")
                    rc = errno.EIO
                    break
                time.sleep(0.5)
                if current_interval() != interval:
                    print(f"TAG_UPDATE_TELEM_SPEED is {current_interval()}, stopping.")
                    rc = errno.EIO
                    break
                if not clear_dvfs(chip):
                    print("Clearing DVFS counters failed, stopping.")
                    rc = errno.EIO
                    break
            label = f"{current_interval()} ms requested"
            change_times, costs, changes = poll(chip, data_addr, offsets, args.duration)
            dvfs = read_dvfs(chip)
            summarize(label, change_times, costs, changes, dvfs, args.duration)
            ok, status = arc_status_ok(chip)
            if not ok:
                print(f"ARC status control failed: 0x{status:08x}. Stopping.")
                rc = errno.EIO
                break
    except KeyboardInterrupt:
        rc = errno.EINTR
    finally:
        if args.apply:
            try:
                restored = set_interval(chip, 0) == 0
                print("Restored default interval." if restored else "RESTORE FAILED.")
                if not restored:
                    rc = rc or errno.EIO
            except Exception as e:  # noqa: BLE001
                print(f"RESTORE FAILED: {e}. Reset the SMC to restore 100 ms.")
                rc = rc or errno.EIO
    return rc


if __name__ == "__main__":
    sys.exit(main())
