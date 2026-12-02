"""Send deterministic fake ESP32 readings to a dock receiver."""

import argparse
import json
from math import sin
import time
from urllib.request import Request, urlopen


def sample(sequence, boot="bench-fixture"):
    return {
        "schema_version": 1, "device_id": "simulated-light", "boot_id": boot,
        "sequence": sequence, "uptime_ms": sequence * 1000, "transmit_uptime_ms": sequence * 1000,
        "lux": round(550 + 160 * sin(sequence / 10), 2), "valid": True,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--receiver", default="http://127.0.0.1:8090")
    parser.add_argument("--count", type=int, default=60)
    parser.add_argument("--interval", type=float, default=1)
    parser.add_argument("--boot-id", default="bench-fixture")
    parser.add_argument("--skip", type=int, help="Omit this sequence to simulate a gap")
    parser.add_argument("--invalid", type=int, help="Emit an invalid reading at this sequence")
    args = parser.parse_args()
    if args.count <= 0 or args.interval < 0:
        parser.error("Count must be positive and interval must be nonnegative.")
    for sequence in range(args.count):
        if sequence != args.skip:
            packet = sample(sequence, args.boot_id)
            if sequence == args.invalid:
                packet.update(lux=None, valid=False)
            request = Request(args.receiver.rstrip("/") + "/api/v1/samples",
                              data=json.dumps(packet).encode(),
                              headers={"Content-Type": "application/json"})
            try:
                with urlopen(request, timeout=3) as response:
                    print(sequence, json.load(response)["status"])
            except OSError as error:
                parser.error(str(error))
        if sequence + 1 < args.count:
            time.sleep(args.interval)


if __name__ == "__main__":
    main()
