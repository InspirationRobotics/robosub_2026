#!/usr/bin/env python3
"""First real-water test: point the sonar at a vertical pole and look at it.

WHAT THIS TESTS
    The sonar talks through the new sweep code.
    DOWN_GRADIAN is calibrated - which sonar angle really points down.
    The floor detector finds the bottom (in deep enough water).
    Blobs are found, measured, and shown with real numbers.
    The viewer renders something you can read.

WHAT THIS DOES NOT TEST
    A vertical pole is not a horizontal pipeline, and the difference matters:

      - It sits ON the bottom, so there is no clear water underneath it. Height
        above the floor is the main way this code tells a pipeline from the
        seabed, and a pole does not exercise that at all.
      - It is round about its vertical axis, so yawing the sub barely changes
        how it looks. The whole span-to-orientation idea has nothing to bite on.
      - It does not run anywhere, so there is no following and no bends.

    So this validates the plumbing and the measurements. It cannot tell you
    whether ORIENT or FOLLOW work. Do not read a good pole test as those being
    proven.

RUNNING IT
    python3 run_pole_test.py --udp 127.0.0.1:9092
    python3 run_pole_test.py --udp 127.0.0.1:9092 --assume-floor 0.8
    python3 run_pole_test.py --udp 127.0.0.1:9092 --down-gradian 100

    q quits, s saves the current view, [ and ] nudge DOWN_GRADIAN so you can
    calibrate live and read the right value straight off the screen.
"""
import argparse
import time

import cv2

from auv.pipeline_sonar import settings as S
from auv.pipeline_sonar.detect import perceive
from auv.pipeline_sonar.floor import Floor
from auv.pipeline_sonar.sweep import Sonar
from auv.pipeline_sonar.viewer import render


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--udp", help="host:port of pingproxy, e.g. 127.0.0.1:9092")
    p.add_argument("--device", help="serial by-id path, if not using pingproxy")
    p.add_argument("--range", type=float, default=4.0, help="max range, metres")
    p.add_argument("--start", type=float, default=0.0, help="sweep start, degrees")
    p.add_argument("--end", type=float, default=360.0, help="sweep end, degrees")
    p.add_argument("--step", type=float, default=2.0, help="degrees between pings")
    p.add_argument("--down-gradian", type=int, default=S.DOWN_GRADIAN,
                   help="which hardware gradian points straight down")
    p.add_argument("--assume-floor", type=float, default=None,
                   help="metres below the sonar. Use in shallow water where the "
                        "bottom sits inside the 0.75 m blind zone and genuinely "
                        "cannot be measured.")
    p.add_argument("--threshold", type=int, default=S.DETECT["threshold"])
    args = p.parse_args()

    udp = None
    if args.udp:
        host, port = args.udp.split(":")
        udp = (host, int(port))

    sonar = Sonar(device=args.device, udp=udp, down_gradian=args.down_gradian)

    # A FULL circle by default, not the downward half the mission states use.
    # In shallow water a pole standing a couple of metres away sits near the
    # horizontal, not below you, so a downward-only sweep would miss most of it.
    pings = int((args.end - args.start) / args.step)
    print(f"[INFO] {pings} pings per sweep at {args.range} m")
    print(f"[INFO] down gradian = {args.down_gradian}  (use [ and ] to adjust)")
    if args.assume_floor:
        print(f"[INFO] assuming a floor {args.assume_floor} m below - not measuring it")

    down_gradian = args.down_gradian
    tuning = {"threshold": args.threshold}

    while True:
        sonar.down_gradian = down_gradian
        t0 = time.time()
        sweep = sonar.sweep(args.start, args.end, args.step, args.range)
        floor = Floor.from_known_depth(args.assume_floor) if args.assume_floor else None

        # No profile: measure everything, judge nothing. This is discovery mode,
        # and it is the whole point - you are here to find out what the real
        # numbers are, not to test a guess about them.
        per = perceive(sweep, profile=None, tuning=tuning, floor=floor)

        view = render(per, None, state=f"POLE TEST  down={down_gradian}")
        cv2.putText(view, f"sweep {time.time() - t0:.1f}s", (12, 500),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1)
        cv2.imshow("pole test", view)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):
            name = f"pole_{int(time.time())}.png"
            cv2.imwrite(name, view)
            print(f"[INFO] saved {name}")
        if key == ord("["):
            down_gradian = (down_gradian - 5) % S.GRADIANS
            print(f"[INFO] down gradian = {down_gradian}")
        if key == ord("]"):
            down_gradian = (down_gradian + 5) % S.GRADIANS
            print(f"[INFO] down gradian = {down_gradian}")

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
