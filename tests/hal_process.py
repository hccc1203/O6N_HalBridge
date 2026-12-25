import os
import pty
import select
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path


def config(port):
    return f"""
buses:
  - name: shared_uart
    type: uart3
    address: {port}
    frequency_hz: 120
devices:
  - name: neck
    type: ft2915
    bus: shared_uart
    addresses: [12, 13, 14]
    read_only: true
  - name: attitude
    type: radxa_imu
    bus: shared_uart
    address: 200
"""


def run_peer(executable, directory, drop_feedback=False):
    master, slave = pty.openpty()
    path = Path(directory) / "hardware.yaml"
    path.write_text(config(os.ttyname(slave)))
    process = subprocess.Popen(
        [executable, str(path), "--print-state"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    incoming = b""
    output = b""
    interrupted = False
    dropped_at = None
    counter = 0
    try:
        deadline = time.monotonic() + 5
        while process.poll() is None and time.monotonic() < deadline:
            ready, _, _ = select.select([master, process.stdout], [], [], 0.05)
            if process.stdout in ready:
                output += os.read(process.stdout.fileno(), 65536)
                if output.count(b"neck id=14") >= 2 and not interrupted:
                    interrupted = True
                    if drop_feedback:
                        dropped_at = time.monotonic()
                    else:
                        process.send_signal(signal.SIGINT)
            if master in ready:
                incoming += os.read(master, 4096)
                while len(incoming) >= 4 and len(incoming) >= incoming[3] + 4:
                    length = incoming[3] + 4
                    request, incoming = incoming[:length], incoming[length:]
                    assert request[:2] == b"\xff\xff"
                    assert sum(request[2:]) & 255 == 255
                    assert request[4] == 2, "monitor must only issue read requests"
                    if drop_feedback and interrupted:
                        continue
                    device_id, address = request[2], request[5]
                    if device_id == 200:
                        if address == 0:
                            data = bytes([0, 2, 0, 68, 77])
                        else:
                            assert address == 56
                            counter = (counter + 1) & 255
                            data = bytes(7) + bytes([128]) + bytes(4) + bytes([counter, 0, 0])
                    else:
                        assert device_id in [12, 13, 14] and address == 56
                        data = bytes([device_id, 0, 7, 128])
                    body = bytes([device_id, len(data) + 2, 0]) + data
                    os.write(master, request + b"\xff\xff" + body + bytes([~sum(body) & 255]))
            # 断反馈只会让 HAL 进入 fault（继续跑、继续发状态），不该自己退出。
            # 确认它还活着再发 SIGINT 干净收尾。
            if dropped_at is not None and process.poll() is None and time.monotonic() - dropped_at > 1.0:
                process.send_signal(signal.SIGINT)
                dropped_at = None
        assert process.poll() is not None, "HAL failed to terminate"
        output += process.stdout.read()
        text = output.decode()
        assert interrupted and "Initial feedback verified" in text, text
        assert "attitude valid=true" in text and "neck id=14" in text, text
        # 断反馈只进 fault（safety_mode=3）继续跑，不再因 fault 退出；SIGINT 后都干净退出，返回 0。
        assert process.returncode == 0, text
        assert "HAL stopped; devices and buses closed" in text, text
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        os.close(master)
        os.close(slave)


def reject_config(executable, directory, text):
    path = Path(directory) / "invalid.yaml"
    path.write_text(text)
    result = subprocess.run([executable, str(path)], capture_output=True, timeout=2)
    assert result.returncode == 1, result.stdout
    assert b"opened" not in result.stdout, result.stdout


with tempfile.TemporaryDirectory() as directory:
    valid = config("/dev/does-not-exist")
    for invalid in [
        valid.replace("type: ft2915", "type: unsupported"),
        valid.replace("bus: shared_uart", "bus: missing"),
        valid.replace("[12, 13, 14]", "[12, 12, 14]"),
        valid.replace("[12, 13, 14]", "[12, 200, 14]"),
        valid.replace("frequency_hz: 120", "frequency_hz: 0"),
        valid.replace("type: uart3", "type: uart3\n    type: uart3"),
        valid + "\n---\nbuses: []\n",
        valid.replace("address: 200", "address: 199"),
    ]:
        reject_config(sys.argv[1], directory, invalid)
    run_peer(sys.argv[1], directory)
    run_peer(sys.argv[1], directory, drop_feedback=True)
print("YAML validation, real main, StateStore output, SIGINT and disconnect passed")
