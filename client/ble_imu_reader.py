#!/usr/bin/env python3
"""Read IMU notifications from a BLE device.
 
Install:  pip install bleak
 
Usage:
    python ble_imu_reader.py                      # scan and list devices
    python ble_imu_reader.py --name MyDevice      # connect and print data
    python ble_imu_reader.py --name MyDevice --uuid <char-uuid> --csv imu.csv
 
Default packet format: one or more 24-byte samples of
float32 ax, ay, az, gx, gy, gz (little-endian), with no header.
Use --seq if each packet starts with a uint16 sequence number.
"""
import argparse
import asyncio
import csv
import struct
import time
 
from bleak import BleakClient, BleakScanner
 
SAMPLE_SIZE = 24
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
    if not data or len(data) % SAMPLE_SIZE:
        raise ValueError(f"payload of {len(data)} bytes is not a multiple of {SAMPLE_SIZE}")
    return seq, list(struct.iter_unpack(order + "6f", data))
 
 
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
    device = await BleakScanner.find_device_by_filter(
        lambda d, adv: (adv.local_name or d.name) == args.name, timeout=10.0
    )
    if device is None:
        raise SystemExit("Device not found. Run with no arguments to list devices.")
 
    disconnected = asyncio.Event()
    csv_file = open(args.csv, "w", newline="") if args.csv else None
    writer = csv.writer(csv_file) if csv_file else None
    if writer:
        writer.writerow(["host_time", "seq", "ax", "ay", "az", "gx", "gy", "gz"])
 
    stats = {"packets": 0, "samples": 0, "lost": 0, "last_seq": None}
 
    def on_notify(_, data):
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
            stats["samples"] += 1
            print("a=({:8.3f},{:8.3f},{:8.3f})  g=({:8.2f},{:8.2f},{:8.2f})".format(*sample))
            if writer:
                writer.writerow([f"{now:.4f}", seq, *sample])
 
    start = None
    try:
        async with BleakClient(device, disconnected_callback=lambda _: disconnected.set()) as client:
            uuid = pick_characteristic(client, args.uuid)
            print(f"MTU: {client.mtu_size}. Subscribing to {uuid}. Ctrl+C to stop.")
            start = time.time()
            await client.start_notify(uuid, on_notify)
            await disconnected.wait()
            print("Device disconnected.")
    finally:
        if csv_file:
            csv_file.close()
        if start:
            elapsed = max(time.time() - start, 1e-6)
            print(f"{stats['packets']} packets, {stats['samples']} samples "
                  f"({stats['samples'] / elapsed:.1f} Hz), {stats['lost']} lost")
 
 
def main():
    p = argparse.ArgumentParser(description="Read BLE IMU notifications")
    p.add_argument("--name", help="advertised device name")
    p.add_argument("--uuid", help="notify characteristic UUID")
    p.add_argument("--csv", help="log samples to this CSV file")
    p.add_argument("--seq", action="store_true", help="packets start with a uint16 counter")
    p.add_argument("--big-endian", action="store_true", help="values are big-endian")
    args = p.parse_args()
    try:
        asyncio.run(run(args) if args.name else scan())
    except KeyboardInterrupt:
        pass
 
 
if __name__ == "__main__":
    main()
 