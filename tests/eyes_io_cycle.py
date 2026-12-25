"""Exercise the USB1 IO thread against a simulated F101 serial endpoint."""
import os
import pty
import select
import subprocess
import sys
import tempfile
import time
from pathlib import Path


def main(executable, config):
    master, slave = pty.openpty()
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp, "eyes.yaml")
        template = Path(config).read_text()
        path.write_text(template.replace(
            "/dev/serial/by-id/usb-Yuzuki_F101_Panel_Debug_2022123456-if00",
            os.ttyname(slave)))
        process = subprocess.Popen([executable, str(path)])
        writes, reads = [], []
        pending = b""
        modes = ["6", "2"]
        deadline = time.monotonic() + 6
        try:
            while process.poll() is None:
                assert time.monotonic() < deadline, "IO test timed out"
                if not select.select([master], [], [], 0.05)[0]:
                    continue
                pending += os.read(master, 256)
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    if line == b"ping":
                        reply = "OK lcd-diag-v1"
                    elif line == b"status":
                        reads.append(time.monotonic())
                        reply = "STATE " + " ".join(modes)
                    else:
                        assert line in (b"lcd 0 red", b"lcd 0 eye"), line
                        writes.append(line)
                        modes[0] = "0" if line.endswith(b"red") else "6"
                        reply = "OK"
                    os.write(master, (reply + "\n").encode())
            assert process.returncode == 0
            assert writes == [b"lcd 0 red", b"lcd 0 eye"], writes
            assert len(reads) >= 13, reads
            rate = (len(reads) - 1) / (reads[-1] - reads[0])
            assert 9 <= rate <= 11, rate
            print(f"{len(reads)} status queries at {rate:.2f} Hz, {len(writes)} writes")
        finally:
            if process.poll() is None:
                process.kill()
            process.wait()
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    main(*sys.argv[1:])
