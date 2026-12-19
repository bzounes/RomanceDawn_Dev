#!/usr/bin/env python3
"""Read IMU notifications from a BLE device.
 
Install:  pip install bleak
 
Usage:
    python ble_imu_reader.py                      # scan and list devices
    python ble_imu_reader.py --name MyDevice      # connect and print data
    python ble_imu_reader.py --name MyDevice --uuid <char-uuid> --csv imu.csv
 
Packet format: one or more samples of int64 ts, int16 raw accel x3, int16 raw
gyro x3, float32 ax, ay, az, gx, gy, gz (little-endian), 44 bytes, optionally
followed by a uint8 gesture code (45 bytes; see gesture_event_t). Both sizes
are accepted. Use --seq if each packet starts with a uint16 sequence number.

Data collection (firmware built with IMU_STREAM 1):
    python ble_imu_reader.py --name MyDevice --test Single_Tap --ntest 50 --tlen 4 --dlen 3
"""
import argparse
import asyncio
import csv
import struct
import time
import os
 
from bleak import BleakClient, BleakScanner
 
SAMPLE_FORMATS = {45: "q6h6fB", 44: "q6h6f"}  # with / without the gesture byte
CSV_HEADER = ["host_time", "seq", "ts", "rax", "ray", "raz", "rgx", "rgy", "rgz",
              "ax", "ay", "az", "gx", "gy", "gz", "gest"]
GESTURES = ["NONE", "TWIST_CW", "TWIST_CCW", "SINGLE_TAP", "DOUBLE_TAP", "SHAKE"]
SIG_SUFFIX = "-0000-1000-8000-00805f9b34fb"  # standard (non-custom) UUIDs
 
 
def decode(data, has_seq=False, big_endian=False):
    """Return (seq or None, list of 6-tuples). Raise ValueError on bad length."""
    order = ">" if big_endian else "<"
    data = bytes(data)
    seq = None
    if has_seq:
        if len(data) < 2:
            raise ValueError("packet too short for sequence number")
        (seq,) = struct.unpack_from(order + "H", data)
        data = data[2:]
    for size, fmt in SAMPLE_FORMATS.items():
        if data and len(data) % size == 0:
            samples = list(struct.iter_unpack(order + fmt, data))
            if size == 44:
                samples = [s + (None,) for s in samples]
            return seq, samples
    raise ValueError(f"payload of {len(data)} bytes is not a multiple of "
                     f"{' or '.join(map(str, SAMPLE_FORMATS))}")
 
 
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
 
 
async def run(args):
    print(f"Looking for '{args.name}'...")
    done = asyncio.Event()
    device = await BleakScanner.find_device_by_filter(
        lambda d, adv: (adv.local_name or d.name) == args.name, timeout=10.0
    )
    if device is None:
        raise SystemExit("Device not found. Run with no arguments to list devices.")
 
    disconnected = asyncio.Event()
    if args.test:
        stest = True
        print(f"Starting Structred Test: {args.test}")
        if args.ntest:
            ntest = args.ntest
            #make directory in data folder
            if os.path.isdir(f"data/{args.test}"):
                i = 1
                while True:
                    if os.path.isdir(f"data/{args.test}_{i}"):
                        i += 1
                    else:
                        #make directory
                        dpath = f"data/{args.test}_{i}"
                        os.makedirs(dpath)
                        break
            else:
                dpath = f"data/{args.test}"
                os.makedirs(dpath)
        else:
            ntest = 10 #default 10 tests to be run
        if args.tlen:
            tlen = args.tlen
        else:
            tlen = 10 #default collect data for 10 seconds
        if args.dlen:
            dlen = args.dlen
        else:
            dlen = 10 #default delay 10 seconds between test
        #stuctured test
        wenabled = False
        denabled = True
        tstart = time.time()
        tcount = 1
        csv_file = None
        test_file = None
        test_ts = []
    else:
        stest = False
        csv_file = open(args.csv, "w", newline="") if args.csv else None
        writer = csv.writer(csv_file) if csv_file else None
        if writer:
            writer.writerow(CSV_HEADER)
 
    stats = {"packets": 0, "samples": 0, "lost": 0, "last_seq": None}
 
    def on_notify(_, data):
        if not stest:
            nonlocal writer
        else:
            nonlocal wenabled
            nonlocal denabled
            nonlocal tstart
            nonlocal tcount
            nonlocal test_file
            nonlocal test_ts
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
        for sample in samples:
            line = "ts = {} ra=({},{},{}) rg=({},{},{}) a=({:8.3f},{:8.3f},{:8.3f})  g=({:8.2f},{:8.2f},{:8.2f})".format(*sample[:13])
            gest = sample[13]
            if gest is not None and gest not in (0, 1, 2):  # show taps and shakes only
                line += "  <<< " + (GESTURES[gest] if gest < len(GESTURES) else str(gest))
            if stest and wenabled:
                writer.writerow([f"{now:.4f}", seq, *sample])
                test_ts.append(sample[0])
                stats["samples"] += 1
                print(line)
            elif not stest:
                stats["samples"] += 1
                print(line)
                if writer:
                    writer.writerow([f"{now:.4f}", seq, *sample])
        if stest and denabled:
            if time.time() - tstart >= dlen:
                test_file = open(dpath + f"/{args.test}_{tcount}.csv", "w", newline="")
                writer = csv.writer(test_file)
                writer.writerow(CSV_HEADER)
                test_ts = []
                print(f"Test {tcount} starting now for {tlen} seconds")
                wenabled = True
                denabled = False
                tstart = time.time()
        elif stest and wenabled:
            if time.time() - tstart >= tlen:
                rate = ""
                if len(test_ts) > 1:
                    rate = f" ({(len(test_ts) - 1) / ((test_ts[-1] - test_ts[0]) / 1e6):.1f} Hz)"
                print(f"Test {tcount} complete of {ntest}{rate}. Delay for {dlen} seconds before next test")
                wenabled = False
                denabled = True
                tstart = time.time()
                tcount += 1
                test_file.close()
                test_file = None
        if stest and tcount > ntest:
            print("All tests complete disconnecting")
            done.set()
    start = None
    try:
        async with BleakClient(device, disconnected_callback=lambda _: disconnected.set()) as client:
            uuid = pick_characteristic(client, args.uuid)
            print(f"MTU: {client.mtu_size}. Subscribing to {uuid}. Ctrl+C to stop.")
            start = time.time()
            await client.start_notify(uuid, on_notify)
            await done.wait()
            print("Device disconnected.")
    finally:
        if csv_file:
            csv_file.close()
        if start:
            elapsed = max(time.time() - start, 1e-6)
            print(f"{stats['packets']} packets, {stats['samples']} samples "
                  f"({stats['samples'] / elapsed:.1f} Hz), {stats['lost']} lost")
        await client.disconnect()
 
 
def main():
    p = argparse.ArgumentParser(description="Read BLE IMU notifications")
    p.add_argument("--name", help="advertised device name")
    p.add_argument("--uuid", help="notify characteristic UUID")
    p.add_argument("--csv", help="log samples to this CSV file")
    p.add_argument("--seq", action="store_true", help="packets start with a uint16 counter")
    p.add_argument("--big-endian", action="store_true", help="values are big-endian")
    p.add_argument("--test", help="name of the test being run")
    p.add_argument("--ntest", type = int, help="number of tests in the set")
    p.add_argument("--tlen", type = float, help="duration of the test in seconds")
    p.add_argument("--dlen", type = float, help="delay between sets in a test")
    args = p.parse_args()
    try:
        asyncio.run(run(args) if args.name else scan())
    except KeyboardInterrupt:
        pass
 
 
if __name__ == "__main__":
    main()
 