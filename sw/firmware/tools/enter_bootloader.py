#!/usr/bin/env python3
"""Ask the running firmware to reboot into the UF2 bootloader.

Usage: tools/enter_bootloader.py [port]

Opens the port with DTR high, sends BOOTLOADER + newline, and waits for the
bytes to go out before closing (a plain `printf > port` can close too early).
"""
import fcntl, os, struct, sys, termios, time, tty

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
TIOCMBIS, TIOCM_DTR, TIOCM_RTS = 0x5416, 0x002, 0x004

fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
try:
    tty.setraw(fd)
    fcntl.ioctl(fd, TIOCMBIS, struct.pack("I", TIOCM_DTR | TIOCM_RTS))
    time.sleep(0.2)
    os.write(fd, b"BOOTLOADER\n")
    termios.tcdrain(fd)
    time.sleep(0.5)
finally:
    os.close(fd)
