"""Apply a 0.5 mT example field for five seconds and print TMAG readings."""
import argparse
import time
from magnetic_control import Controller

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("port")
parser.add_argument("mode", choices=["microscope", "helmholtz", "custom"])
parser.add_argument("field", choices=["static", "rotate", "oscillate"])
parser.add_argument("--enable", action="store_true", help="Actually enable the drivers")
args = parser.parse_args()
if args.mode == "microscope" and args.field == "oscillate":
    parser.error("Single-axis oscillation requires Helmholtz wiring.")
if not args.enable:
    parser.error("Check the wiring and sensor orientation before passing --enable.")

with Controller(args.port, args.mode) as lab:
    lab.read_field()  # Verify that TMAG samples arrive before requesting output.
    lab.enable()
    if args.field == "static":
        lab.static_field((1, 0, 0), 0.5)
    elif args.field == "rotate":
        lab.rotate((0, 0, 1), 0.5, 0.2)  # One XY revolution in five seconds.
    else:
        lab.oscillate("x", 0.5, 0.2)
    end = time.monotonic() + 5
    while time.monotonic() < end:
        print(lab.read_field(timeout=.25))
        time.sleep(.1)
    lab.disable()

