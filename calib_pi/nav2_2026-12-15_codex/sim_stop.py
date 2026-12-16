"""Exercise the keyboard stop through a virtual terminal in simulation only."""
import os
import pty
import select
import signal
import time

pid, fd = pty.fork()
if pid == 0:
    os.execvp("ros2", ["ros2", "run", "minihema_launch", "parada_teclado.py"])
start = time.monotonic()
released = False
try:
    while time.monotonic() - start < 90:
        if select.select([fd], [], [], 0.05)[0]:
            try:
                output = os.read(fd, 4096)
            except OSError:
                break
            if not output:
                break
            print(output.decode(errors="replace"), flush=True)
            if b"PARADO" in output and not released:
                os.write(fd, b"r")
                released = True
except KeyboardInterrupt:
    pass
finally:
    try:
        os.kill(pid, signal.SIGINT)
    except ProcessLookupError:
        pass
