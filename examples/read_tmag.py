"""Read mapped TMAG samples for two seconds with drivers disabled."""
import argparse
import time
from magnetic_control import Controller

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("port")
parser.add_argument("mode", choices=["microscope", "helmholtz", "custom"])
parser.add_argument("--csv", help="New file for full-rate sensor and coil readings")
args = parser.parse_args()

with Controller(args.port, args.mode) as lab:
    if args.csv:
        lab.start_csv(args.csv)
    for _ in range(20):
        sample = lab.read_field()
        print("t={t_s:.3f} s   X={bx_mT:+.3f}   Y={by_mT:+.3f}   "
              "Z={bz_mT:+.3f}   |B|={mag_mT:.3f} mT".format(**sample))
        time.sleep(.1)
    lab.stop_csv()

