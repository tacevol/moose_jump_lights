#!/usr/bin/env python3
"""Print the firmware's USB serial console. Usage: tools/monitor.py [port] [seconds]

Holds DTR high (the firmware waits for it at boot). Ctrl-C to quit.
"""
import fcntl, os, struct, sys, time, tty

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else float("inf")

TIOCMBIS, TIOCM_DTR, TIOCM_RTS = 0x5416, 0x002, 0x004

fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
tty.setraw(fd)
fcntl.ioctl(fd, TIOCMBIS, struct.pack("I", TIOCM_DTR | TIOCM_RTS))
end = time.time() + seconds
try:
    while time.time() < end:
        try:
            data = os.read(fd, 4096)
            if data:
                sys.stdout.write(data.decode(errors="replace"))
                sys.stdout.flush()
        except BlockingIOError:
            time.sleep(0.02)
except KeyboardInterrupt:
    pass
finally:
    os.close(fd)
