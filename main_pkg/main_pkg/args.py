#!/usr/bin/env python3
import os
import argparse

# Set by mode_argument(); read in main_node.py
isPID = False
isREF = False


def str2bool(value):
    if isinstance(value, bool):
        return value
    v = value.strip().lower()
    if v in ("true", "t", "yes", "y", "1"):
        return True
    if v in ("false", "f", "no", "n", "0"):
        return False
    raise argparse.ArgumentTypeError("value must be true or false")


def mode_argument():
    global isPID, isREF

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-mode",
        required=True,
        choices=[
            "physical",
            "simulation"
        ],
        help="Set how you're running the code")
    parser.add_argument(
        "-isPID",
        type=str2bool,
        default=False,
        help="true: use the PID right-wall follower; false (default): existing behaviour")

    parser.add_argument(
        "-isREF",
        type=str2bool,
        default=False,
        help="true: use the fuzzy logic right-edge follower (takes priority over -isPID); false (default): off")

    args = parser.parse_args()
    isPID = args.isPID
    isREF = args.isREF

    if args.mode == "simulation":
        print("-- Code running in simulation environment --")
        os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    elif args.mode == "physical":
        print("-- Code running on physical robot --")
        os.environ["RMW_IMPLEMENTATION"] = "rmw_zenoh_cpp"

    print(f"-- PID control {'enabled' if isPID else 'disabled'} --")
    print(f"-- Fuzzy right-edge following {'enabled' if isREF else 'disabled'} --")
    if isPID and isREF:
        print("-- Both -isPID and -isREF set: -isREF takes priority --")
