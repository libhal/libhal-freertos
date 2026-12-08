# Generated and written by GPT Sol (OpenAI).
# AI authorship notice added: 2026-12-06.
# The repository maintainer did not write this material and has not
# thoroughly reviewed its analysis.

# Copyright 2026 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Reset an already-flashed STM32F103C8 and capture its hardware test."""
import argparse
from pathlib import Path
import time

import serial


def capture(port, timeout):
    port.reset_input_buffer()
    port.dtr = True
    time.sleep(0.1)
    port.dtr = False
    data = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        data.extend(port.read(4096))
        if b"RESULT PASS" in data or b"FAIL line=" in data:
            data.extend(port.read(4096))
            break
    return data.decode("ascii", errors="replace")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output-directory", required=True, type=Path)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--timeout", type=float, default=12)
    args = parser.parse_args()
    if args.runs < 1 or args.timeout <= 0:
        parser.error("--runs and --timeout must be positive")

    args.output_directory.mkdir(parents=True, exist_ok=True)
    for index in range(1, args.runs + 1):
        path = args.output_directory / f"serial-run-{index}.log"
        if path.exists():
            parser.error(f"Refusing to overwrite existing capture: {path}")

    # Wiring: deasserted RTS selects flash; asserted DTR holds reset low.
    port = serial.Serial(port=None, baudrate=115200, timeout=0.1)
    port.rts = False
    port.dtr = False
    port.port = args.port
    port.open()
    try:
        for index in range(1, args.runs + 1):
            text = capture(port, args.timeout)
            path = args.output_directory / f"serial-run-{index}.log"
            path.write_text(text, encoding="utf-8")
            print(f"Run {index}:\n{text}", flush=True)
            if "FAIL line=" in text or "RESULT PASS" not in text:
                raise SystemExit(f"Hardware test failed; see {path}")
    finally:
        port.rts = False
        port.dtr = False
        port.close()


if __name__ == "__main__":
    main()
