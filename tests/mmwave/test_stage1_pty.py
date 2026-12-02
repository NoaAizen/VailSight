"""Feed the C stage-1 UART tool a synthetic radar stream through a pty and check
the magic-word count, including a magic deliberately split across two writes.

POSIX only (needs a pseudo-terminal and gcc); skipped elsewhere.
"""
import os
import shutil
import subprocess
import sys
import time

import pytest

pty = pytest.importorskip("pty", reason="needs a POSIX pseudo-terminal")
if sys.platform.startswith("win"):
    pytest.skip("needs a POSIX pseudo-terminal", allow_module_level=True)

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                   "sensors", "mmwave", "bringup", "mmwave_stage1_raw_uart.c")
MAGIC = bytes([0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07])
FRAME = MAGIC + bytes(range(256)) * 4   # ~1 KB fake frame


@pytest.fixture(scope="module")
def stage1_binary(tmp_path_factory):
    gcc = shutil.which("gcc") or shutil.which("cc")
    if not gcc:
        pytest.skip("no C compiler available")
    out = str(tmp_path_factory.mktemp("stage1") / "mmwave_stage1_raw_uart")
    r = subprocess.run([gcc, "-O2", "-Wall", "-Wextra", "-o", out, SRC],
                       capture_output=True, text=True)
    if r.returncode != 0:
        pytest.skip("could not build the stage-1 tool: " + r.stderr[-300:])
    return out


def test_magic_count_including_split_magic(stage1_binary):
    master, slave = pty.openpty()
    proc = subprocess.Popen([stage1_binary, os.ttyname(slave)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(0.3)

    sent = 0
    for _ in range(10):                       # 10 whole frames at ~10 Hz
        os.write(master, FRAME)
        sent += 1
        time.sleep(0.1)

    # one magic split across two writes: 3 bytes, pause, remaining 5 + payload
    os.write(master, FRAME[:3])
    time.sleep(0.05)
    os.write(master, FRAME[3:])
    sent += 1
    time.sleep(0.1)

    # garbage that must NOT count (magic bytes shuffled)
    os.write(master, bytes([0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x07, 0x08]) * 3)
    time.sleep(2.2)                           # let a stats window fire

    proc.terminate()
    out, _ = proc.communicate(timeout=5)
    assert f"magics total {sent}" in out, out[-600:]
