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

"""Capture HALbord GPIO markers and UART results from already-flashed firmware."""
import argparse
from pathlib import Path
import subprocess
import time

import serial

from run_serial import capture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--driver", default="fx2lafw")
    parser.add_argument("--output-directory", type=Path, required=True)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--duration-ms", type=int, default=2000)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    if not 1000 <= args.duration_ms <= 10000:
        parser.error("--duration-ms must be between 1000 and 10000")
    args.output_directory.mkdir(parents=True, exist_ok=True)
    paths = [(args.output_directory / f"logic-run-{index}.sr",
              args.output_directory / f"serial-run-{index}.log",
              args.output_directory / f"sigrok-run-{index}.log")
             for index in range(1, args.runs + 1)]
    for group in paths:
        for path in group:
            if path.exists():
                parser.error(f"Refusing to overwrite existing capture: {path}")

    port = serial.Serial(port=None, baudrate=115200, timeout=0.1)
    port.rts = False
    port.dtr = False
    port.port = args.port
    port.open()
    try:
        for logic_path, serial_path, log_path in paths:
            with log_path.open("w") as log:
                process = subprocess.Popen([
                    "sigrok-cli", "--driver", args.driver,
                    "--config", "samplerate=12MHz", "--time", str(
                        args.duration_ms),
                    "--output-file", str(logic_path)],
                    stdout=log, stderr=subprocess.STDOUT)
                try:
                    time.sleep(0.5)
                    if process.poll() is not None:
                        raise RuntimeError(
                            f"Analyzer stopped early; see {log_path}")
                    text = capture(port, 12)
                    serial_path.write_text(text.replace("\r\n", "\n"),
                                           encoding="utf-8")
                    process.wait(timeout=args.duration_ms / 1000 + 5)
                    if process.returncode != 0:
                        raise RuntimeError(f"Analyzer failed; see {log_path}")
                    print(f"{logic_path.name}:\n{text}", flush=True)
                    if "FAIL line=" in text or "RESULT PASS" not in text:
                        raise RuntimeError(
                            f"Hardware test failed; see {serial_path}")
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait()
    finally:
        port.rts = False
        port.dtr = False
        port.close()


if __name__ == "__main__":
    main()
