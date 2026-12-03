#!/usr/bin/env python3

import subprocess
import sys


def main():
    print("TurtleBot3 - Remote Shutdown")

    if "--non-interactive" not in sys.argv:
        confirmation = input(
            "Is the robot stopped? Power off? [y/N]: "
        )

        if confirmation.strip().lower() != "y":
            print("Shutdown cancelled.")
            return 0

    return subprocess.call([
        "ssh",
        "-T",
        "-o", "BatchMode=yes",
        "-o", "StrictHostKeyChecking=yes",
        "-o", "ConnectTimeout=5",
        "ubuntu@turtlebot3.local",
        "sudo -n /usr/sbin/shutdown -h now"
    ])


if __name__ == "__main__":
    sys.exit(main())