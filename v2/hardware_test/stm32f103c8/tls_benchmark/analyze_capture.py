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

"""Compare isolated-access GPIO pulse widths with simultaneous DWT samples."""
import argparse
import configparser
import csv
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from analyze import FIELDS, clock_registers, require, stats


CASES = ("register", "global", "stack_pointer", "tls", "cached_tls_pointer",
         "guarded_tls", "current_waiter", "increment_global", "increment_tls")
RATE = 12_000_000
CPU_HZ = 72_000_000


def uart_rows(path, build_type):
    lines = path.read_text().splitlines()
    require(lines[0] == f"TLS benchmark {build_type} STM32F103C8 HSE 8MHz PLL x9 72MHz; "
            "flash 2WS; prefetch on; LTO off", "Wrong firmware")
    require(lines[1] == ",".join(FIELDS), "Missing CSV header")
    clock_registers(lines[2])
    require(lines[-1] == "RESULT PASS two static tasks; checksums and TLS isolation verified",
            "Incomplete or failed UART run")
    waiters = {}
    records = []
    for line in lines[3:-1]:
        if line.startswith("WAITER,"):
            _, task, address = line.split(",")
            task = int(task, 16)
            require(task not in waiters, "Duplicate waiter record")
            waiters[task] = int(address, 16)
        else:
            records.append(line)
    require(set(waiters) == {1, 2} and all(waiters.values()) and waiters[1] != waiters[2],
            "Missing or non-distinct waiter addresses")
    rows = list(csv.DictReader(records, fieldnames=FIELDS))
    for row in rows:
        require(set(row) == set(FIELDS)
                and None not in row.values(), "Bad CSV row")
        for key in ("task", "iterations", "sample", "cycles", "checksum"):
            row[key] = int(row[key], 16)
        identity = 0x110 + row["task"] * 0x10
        case, count = row["case"], row["iterations"]
        initial = (7 if case in ("global", "increment_global")
                   else waiters[row["task"]] if case == "current_waiter"
                   else identity + 100 if case == "guarded_tls" else identity)
        expected = count * initial
        if case.startswith("increment_"):
            expected += count * (count - 1) // 2
        require(row["checksum"] == expected % (2**32), "Wrong checksum")
        require(row["kind"] == "LOGIC" and row["mode"] == "calls" and row["cycles"] > 0,
                "Unexpected record type or cycles")
    expected_order = [(task, case, count, sample) for task in (1, 2) for case in CASES
                      for sample in range(5) for count in (64, 256)]
    actual_order = [(r["task"], r["case"], r["iterations"], r["sample"])
                    for r in rows]
    require(actual_order == expected_order,
            "Missing, duplicate or reordered UART sample")
    return rows


def edges(samples, channel):
    level = (samples >> channel) & 1
    positions = np.flatnonzero(level[1:] != level[:-1]) + 1
    return positions[level[positions] == 1], positions[level[positions] == 0]


def pulses(rises, falls):
    result = []
    for rise in rises:
        index = np.searchsorted(falls, rise, side="right")
        if index < len(falls):
            result.append((int(rise), int(falls[index])))
    return result


def logic_windows(path):
    with ZipFile(path) as session:
        config = configparser.ConfigParser()
        config.read_string(session.read("metadata").decode())
        device = config["device 1"]
        require(device["samplerate"] == "12 MHz" and device["unitsize"] == "2",
                "Expected 12 MHz, 16-bit logic data")
        require(all(device[f"probe{i + 1}"] == f"D{i}" for i in range(16)),
                "Expected all 16 channels in original order")
        names = sorted((n for n in session.namelist() if n.startswith("logic-1-")),
                       key=lambda n: int(n.rsplit("-", 1)[1]))
        samples = np.frombuffer(b"".join(session.read(n)
                                for n in names), dtype="<u2")
    candidates = []
    for bank, window_channel, phase_channel in (("low", 10, 11), ("high", 0, 1)):
        phase_rises, phase_falls = edges(samples, phase_channel)
        gates = [(a, b) for a, b in pulses(phase_rises, phase_falls)
                 if 0.020 * RATE < b - a < 0.050 * RATE]
        if len(gates) != 1:
            continue
        start, end = gates[0]
        rises, falls = edges(samples, window_channel)
        calibration = sorted(int(e) for e in np.concatenate(
            (rises, falls)) if start < e < end)
        require(len(calibration) == 32, "Expected 32 calibration edges")
        tick_intervals = np.diff(calibration) * 1e6 / RATE
        require(all(800 < value < 1200 for value in tick_intervals),
                "Unexpected tick period")
        require(not np.any((rises > end) & (
            rises > falls[-1])), "Truncated final pulse")
        windows = [(a, b) for a, b in pulses(rises, falls) if a > end]
        candidates.append(({"mux_select": bank, "window_channel": f"D{window_channel}",
                            "phase_channel": f"D{phase_channel}", "sample_count": len(samples),
                            "tick_interval_us": stats(list(tick_intervals))}, windows))
    require(len(candidates) == 1, "Cannot uniquely identify the mux bank")
    return candidates[0]


def analyze(directory, build_type):
    sessions = sorted(directory.glob("logic-run-*.sr"))
    require(len(sessions) == 3, "Expected three complete logic sessions")
    events, pairs, runs = [], [], []
    for path in sessions:
        index = path.stem.removeprefix("logic-run-")
        rows = uart_rows(directory / f"serial-run-{index}.log", build_type)
        routing, windows = logic_windows(path)
        require(len(windows) == len(rows),
                "GPIO pulse count does not match UART records")
        run = path.stem
        runs.append({"session": path.name, "windows": len(windows), **routing})
        for row, (start, end) in zip(rows, windows):
            events.append({"run": run, **row, "start_sample": start, "end_sample": end,
                           "width_samples": end - start, "logic_us": (end - start) * 1e6 / RATE,
                           "dwt_us": row["cycles"] * 1e6 / CPU_HZ})
        for offset in range(0, len(rows), 2):
            short, long = rows[offset:offset + 2]
            a, b = windows[offset:offset + 2]
            logic_ns = ((b[1] - b[0]) - (a[1] - a[0])) * 1e9 / RATE / 192
            cycles = (long["cycles"] - short["cycles"]) / 192
            dwt_ns = cycles * 1e9 / CPU_HZ
            # The separate 1 kHz phase measures the MCU/FX2 clock ratio.
            tick_scaled_dwt_ns = dwt_ns * \
                routing["tick_interval_us"]["median"] / 1000
            require(abs(logic_ns - dwt_ns) < 0.02 * dwt_ns + 1,
                    "Logic/DWT slopes disagree by more than 2% plus 1 ns")
            pairs.append({"run": run, "task": short["task"], "case": short["case"],
                          "sample": short["sample"], "logic_ns_per_call": logic_ns,
                          "dwt_cycles_per_call": cycles, "dwt_ns_per_call": dwt_ns,
                          "difference_ns": logic_ns - dwt_ns,
                          "tick_scaled_dwt_ns_per_call": tick_scaled_dwt_ns,
                          "tick_scaled_difference_ns": logic_ns - tick_scaled_dwt_ns,
                          "inferred_cpu_hz": cycles * 1e9 / logic_ns})
    cases = {}
    for case in CASES:
        selected = [p for p in pairs if p["case"] == case]
        cases[case] = {key: stats([p[key] for p in selected])
                       for key in ("logic_ns_per_call", "dwt_cycles_per_call",
                                   "dwt_ns_per_call", "difference_ns", "inferred_cpu_hz",
                                   "tick_scaled_dwt_ns_per_call", "tick_scaled_difference_ns")}
    summary = {"build_type": build_type, "sample_rate_hz": RATE, "cpu_hz_nominal": CPU_HZ,
               "runs": runs, "cases": cases,
               "slope_definition": "(width_at_256 - width_at_64) / 192; includes isolated accessor calls and loop",
               "sampling_uncertainty_ns_per_call_bound": 2 * 1e9 / RATE / 192,
               "tick_scaling_definition": "DWT nominal ns multiplied by the separately captured median tick interval / 1000 us; both then use the uncalibrated FX2 timebase",
               "clock_calibration": "FX2 independent clock is uncalibrated"}
    return summary, events, pairs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument(
        "--build-type", choices=("MinSizeRel", "Release"), required=True)
    args = parser.parse_args()
    summary, events, pairs = analyze(args.directory, args.build_type)
    outputs = {"comparison.json": json.dumps(summary, indent=2) + "\n"}
    for name, rows in (("events.csv", events), ("pairs.csv", pairs)):
        stream = io.StringIO()
        writer = csv.DictWriter(
            stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
        outputs[name] = stream.getvalue()
    for name in outputs:
        require(not (args.directory / name).exists(),
                f"Refusing to overwrite: {name}")
    for name, text in outputs.items():
        (args.directory / name).write_text(text, encoding="utf-8")
    for case, values in summary["cases"].items():
        print(case, "DWT ns:", values["dwt_ns_per_call"]["median"],
              "logic ns:", values["logic_ns_per_call"]["median"])


if __name__ == "__main__":
    main()
