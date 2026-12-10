#!/usr/bin/env python3

import subprocess
import sys

ROBOT_PASSWORD = "turtlebot"


def main():
    print("TurtleBot3 - Remote Shutdown")

    if "--non-interactive" not in sys.argv:
        confirmation = input(
            "Is the robot stopped? Power off? [y/N]: "
        )

        if confirmation.strip().lower() != "y":
            print("Shutdown cancelled.")
            return 0

    proc = subprocess.run(
        [
            "sshpass", "-p", ROBOT_PASSWORD,
            "ssh",
            "-T",
            "-o", "StrictHostKeyChecking=accept-new",
            "-o", "ConnectTimeout=5",
            "ubuntu@turtlebot3.local",
            "sudo -S -p '' /usr/sbin/shutdown -h now",
        ],
        input=ROBOT_PASSWORD + "\n",
        text=True,
    )
    return proc.returncode


if __name__ == "__main__":
    sys.exit(main())