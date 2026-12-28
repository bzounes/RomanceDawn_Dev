#!/usr/bin/env python3
"""Read IMU notifications from a BLE device.
 
Install:  pip install bleak
 
Usage:
    python ble_imu_reader.py                      # scan and list devices
    python ble_imu_reader.py --name MyDevice      # connect and print data
    python ble_imu_reader.py --name MyDevice --uuid <char-uuid> --csv imu.csv
 
    python ble_imu_reader.py --name MyDevice --test Shake --ntest 20 --tlen 5 --dlen 3

--test records a set of CSV files to data/<test>/, so run it from the client folder.
The firmware only sends data when IMU_STREAM is 1 in src/main.c.

Packet format: one or more 45-byte samples (little-endian, no header), matching
imu_sample_t in src/main.c: int64 ts (us), int16 raw accel xyz, int16 raw gyro xyz,
float32 accel xyz (g), float32 gyro xyz (deg/s), uint8 detected gesture.
Use --seq if each packet starts with a uint16 sequence number.
"""
import argparse
import asyncio
import csv
import struct
import time
import os
 
from bleak import BleakClient, BleakScanner
 
SAMPLE_FORMAT = "q6h6fB"
SAMPLE_SIZE = struct.calcsize("<" + SAMPLE_FORMAT)
CSV_HEADER = ["host_time", "seq", "ts", "rax", "ray", "raz", "rgx", "rgy", "rgz",
              "ax", "ay", "az", "gx", "gy", "gz", "gest"]
SIG_SUFFIX = "-0000-1000-8000-00805f9b34fb"  # standard (non-custom) UUIDs
 
 
def decode(data, has_seq=False, big_endian=False):
    """Return (seq or None, list of sample tuples). Raise ValueError on bad length."""
    order = ">" if big_endian else "<"
    data = bytes(data)
    seq = None
    if has_seq:
        if len(data) < 2:
            raise ValueError("packet too short for sequence number")
        (seq,) = struct.unpack_from(order + "H", data)
        data = data[2:]
    if not data or len(data) % SAMPLE_SIZE:
        raise ValueError(f"payload of {len(data)} bytes is not a multiple of {SAMPLE_SIZE}")
    return seq, list(struct.iter_unpack(order + SAMPLE_FORMAT, data))
 
 
async def scan():
    print("Scanning for 5 s...")
    found = await BleakScanner.discover(timeout=5.0, return_adv=True)
    for device, adv in sorted(found.values(), key=lambda x: -x[1].rssi):
        print(f"{adv.rssi:4d} dBm  {device.address}  {adv.local_name or device.name or '?'}")
 
 
def pick_characteristic(client, uuid):
    notify = []
    for service in client.services:
        print(f"Service {service.uuid}")
        for char in service.characteristics:
            print(f"  Char {char.uuid}  {','.join(char.properties)}")
            if "notify" in char.properties and not char.uuid.endswith(SIG_SUFFIX):
                notify.append(char.uuid)
    if uuid:
        return uuid
    if len(notify) == 1:
        return notify[0]
    raise SystemExit(f"Found {len(notify)} custom notify characteristics; pass --uuid.")
 
 
def make_test_dir(name):
    """Create data/<name>, or data/<name>_1, _2, ... if it already exists."""
    path = os.path.join("data", name)
    i = 1
    while os.path.exists(path):
        path = os.path.join("data", f"{name}_{i}")
        i += 1
    os.makedirs(path)
    return path


class Recorder:
    """Writes samples to one CSV file at a time."""

    def __init__(self):
        self.file = None
        self.writer = None

    def open(self, path):
        self.file = open(path, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(CSV_HEADER)

    def write(self, row):
        if self.writer:
            self.writer.writerow(row)

    def close(self):
        if self.file:
            self.file.close()
        self.file = self.writer = None


async def run(args):
    print(f"Looking for '{args.name}'...")
    device = await BleakScanner.find_device_by_filter(
        lambda d, adv: (adv.local_name or d.name) == args.name, timeout=10.0
    )
    if device is None:
        raise SystemExit("Device not found. Run with no arguments to list devices.")

    done = asyncio.Event()  # all tests recorded
    disconnected = asyncio.Event()
    rec = Recorder()
    stats = {"packets": 0, "samples": 0, "lost": 0, "last_seq": None}
    # structured test: wait dlen seconds, record tlen seconds, repeat ntest times
    test = {"dir": None, "count": 0, "recording": False, "t0": None}

    def step_test():
        """Start or finish a test when its time is up."""
        elapsed = time.time() - test["t0"]
        if not test["recording"] and elapsed >= args.dlen:
            test["count"] += 1
            rec.open(os.path.join(test["dir"], f"{args.test}_{test['count']}.csv"))
            print(f"Test {test['count']} starting now for {args.tlen} seconds")
        elif test["recording"] and elapsed >= args.tlen:
            rec.close()
            print(f"Test {test['count']} complete of {args.ntest}.")
            if test["count"] >= args.ntest:
                print("All tests complete, disconnecting")
                done.set()
            else:
                print(f"Delay for {args.dlen} seconds before next test")
        else:
            return
        test["recording"] = not test["recording"]
        test["t0"] = time.time()

    def on_notify(_, data):
        if done.is_set():
            return
        now = time.time()
        stats["packets"] += 1
        try:
            seq, samples = decode(data, args.seq, args.big_endian)
        except ValueError as err:
            print(f"{err}; raw: {data.hex(' ')}")
            return
        if seq is not None:
            if stats["last_seq"] is not None:
                gap = (seq - stats["last_seq"] - 1) & 0xFFFF
                if gap:
                    stats["lost"] += gap
                    print(f"Lost {gap} packet(s)")
            stats["last_seq"] = seq
        if not args.test or test["recording"]:
            for sample in samples:
                rec.write([f"{now:.4f}", seq, *sample])
                stats["samples"] += 1
                print("ts = {} ra=({},{},{}) rg=({},{},{}) a=({:8.3f},{:8.3f},{:8.3f})  "
                      "g=({:8.2f},{:8.2f},{:8.2f}) gest={}".format(*sample))
        if args.test:
            step_test()

    start = None
    try:
        async with BleakClient(device, disconnected_callback=lambda _: disconnected.set()) as client:
            uuid = pick_characteristic(client, args.uuid)
            if args.test:
                test["dir"] = make_test_dir(args.test)
                print(f"Starting structured test: {args.test}, saving to {test['dir']}")
            elif args.csv:
                rec.open(args.csv)
            print(f"MTU: {client.mtu_size}. Subscribing to {uuid}. Ctrl+C to stop.")
            start = test["t0"] = time.time()
            await client.start_notify(uuid, on_notify)
            waits = [asyncio.create_task(e.wait()) for e in (done, disconnected)]
            try:
                await asyncio.wait(waits, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for w in waits:
                    w.cancel()
            if not done.is_set():
                print("Device disconnected.")
    finally:
        rec.close()
        if args.test and start and not done.is_set():
            finished = test["count"] - (1 if test["recording"] else 0)
            print(f"WARNING: stopped after {finished} of {args.ntest} tests.")
            if test["recording"]:
                print(f"WARNING: {args.test}_{test['count']}.csv is incomplete.")
        if start:
            elapsed = max(time.time() - start, 1e-6)
            print(f"{stats['packets']} packets, {stats['samples']} samples in {elapsed:.1f} s, "
                  f"{stats['lost']} lost")


def main():
    p = argparse.ArgumentParser(description="Read BLE IMU notifications")
    p.add_argument("--name", help="advertised device name")
    p.add_argument("--uuid", help="notify characteristic UUID")
    p.add_argument("--csv", help="log samples to this CSV file")
    p.add_argument("--seq", action="store_true", help="packets start with a uint16 counter")
    p.add_argument("--big-endian", action="store_true", help="values are big-endian")
    p.add_argument("--test", help="name of the test being run")
    p.add_argument("--ntest", type=int, default=10, help="number of tests in the set (default 10)")
    p.add_argument("--tlen", type=float, default=10, help="duration of each test in seconds (default 10)")
    p.add_argument("--dlen", type=float, default=10, help="delay before each test in seconds (default 10)")
    args = p.parse_args()
    if args.ntest < 1 or args.tlen <= 0 or args.dlen < 0:
        p.error("--ntest and --tlen must be above 0, and --dlen cannot be negative")
    if args.test and args.csv:
        p.error("--test names its own files, so it cannot be combined with --csv")
    try:
        asyncio.run(run(args) if args.name else scan())
    except KeyboardInterrupt:
        pass
 
 
if __name__ == "__main__":
    main()
 