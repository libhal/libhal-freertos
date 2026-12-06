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

"""Validate benchmark UART captures and extract cycle distributions."""
import argparse
import csv
import io
import json
from pathlib import Path
import statistics


CASES = (
    "register", "global", "function_static", "stack_pointer", "tls",
    "function_tls", "cached_tls_pointer", "guarded_tls", "current_waiter",
    "increment_global", "increment_stack", "increment_tls", "increment_guarded_tls",
)
FIELDS = ("kind", "task", "case", "mode",
          "iterations", "sample", "cycles", "checksum")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def stats(values):
    return {"count": len(values), "min": min(values),
            "median": statistics.median(values), "max": max(values)}


def parse(path, build_type):
    lines = path.read_text().splitlines()
    require(lines[0] == f"TLS benchmark {build_type} STM32F103C8 HSI 8MHz; "
            "flash 0WS; prefetch off; LTO off", f"Wrong firmware: {path}")
    require(lines[1] == ",".join(FIELDS), f"Missing CSV header: {path}")
    require(lines[-1] == "RESULT PASS two static tasks; checksums and TLS isolation verified",
            f"Incomplete or failed run: {path}")
    rows = list(csv.DictReader(lines[2:-1], fieldnames=FIELDS))
    unique = set()
    for row in rows:
        require(set(row) == set(FIELDS)
                and None not in row.values(), "Bad CSV row")
        for key in ("task", "iterations", "sample", "cycles", "checksum"):
            row[key] = int(row[key], 16)
        key = tuple(row[k] for k in FIELDS[:6])
        require(key not in unique, f"Duplicate sample: {key}")
        unique.add(key)
        require(row["cycles"] > 0, "Nonpositive elapsed cycles")
    expected = set()
    for task in (1, 2):
        expected.update(("TIMER", task, "barriers", "empty", 0, s)
                        for s in range(5))
        expected.update(("COLD", task, case, "calls", 1, 0)
                        for case in ("guarded_tls", "current_waiter"))
        for case in CASES:
            modes = ("calls",) if case == "current_waiter" else (
                "calls", "batch")
            expected.update(("BENCH", task, case, mode, n, s)
                            for mode in modes for n in (64, 256) for s in range(5))
    require(unique == expected, f"Missing or unexpected samples: {path}")
    waiters = {r["task"]: r["checksum"] for r in rows
               if r["kind"] == "COLD" and r["case"] == "current_waiter"}
    require(waiters[1] != waiters[2] and all(
        waiters.values()), "Waiters are not distinct")
    for row in rows:
        identity = 0x110 + row["task"] * 0x10
        n = row["iterations"]
        if row["kind"] == "TIMER":
            expected_sum = 0
        else:
            case = row["case"]
            initial = (7 if case in ("global", "function_static", "increment_global")
                       else waiters[row["task"]] if case == "current_waiter"
                       else identity + 100 if "guarded_tls" in case else identity)
            expected_sum = n * initial
            if case.startswith("increment_"):
                expected_sum += n * (n - 1) // 2
        require(row["checksum"] == expected_sum %
                (2**32), f"Wrong checksum: {row}")
    return rows


def analyze(directory, build_type):
    logs = sorted(directory.glob("serial-run-*.log"))
    require(len(logs) == 3, "Expected three complete hardware runs")
    all_rows = []
    for path in logs:
        all_rows.extend({"run": path.stem, **row}
                        for row in parse(path, build_type))
    measurements = []
    for case in CASES:
        for mode in ("calls", "batch"):
            selected = [r for r in all_rows if r["kind"] == "BENCH"
                        and r["case"] == case and r["mode"] == mode]
            if not selected:
                continue
            pairs = {}
            for row in selected:
                key = (row["run"], row["task"], row["sample"])
                pairs.setdefault(key, {})[row["iterations"]] = row["cycles"]
            slopes = [(pair[256] - pair[64]) / 192 for pair in pairs.values()]
            require(min(slopes) >= 0, "Negative per-operation slope")
            measurements.append({"case": case, "mode": mode,
                                 "cycles_per_operation_slope": stats(slopes),
                                 "raw_cycles_at_64": stats([p[64] for p in pairs.values()]),
                                 "raw_cycles_at_256": stats([p[256] for p in pairs.values()])})
    summary = {
        "build_type": build_type, "cpu_hz_nominal": 8_000_000,
        "runs": len(logs), "tasks_per_run": 2, "samples_per_task_per_length": 5,
        "iterations": [64, 256],
        "slope_definition": "(cycles_at_256 - cycles_at_64) / 192; includes loop and, for calls, indirect call overhead",
        "timer_reference_cycles": stats([r["cycles"] for r in all_rows if r["kind"] == "TIMER"]),
        "cold_calls_raw_cycles": {case: stats([r["cycles"] for r in all_rows
                                               if r["kind"] == "COLD" and r["case"] == case])
                                  for case in ("guarded_tls", "current_waiter")},
        "measurements": measurements,
    }
    stream = io.StringIO()
    writer = csv.DictWriter(
        stream, fieldnames=["run", *FIELDS], lineterminator="\n")
    writer.writeheader()
    writer.writerows(all_rows)
    return summary, stream.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument(
        "--build-type", choices=("MinSizeRel", "Release"), required=True)
    args = parser.parse_args()
    summary, raw = analyze(args.directory, args.build_type)
    outputs = {"summary.json": json.dumps(
        summary, indent=2) + "\n", "raw.csv": raw}
    for name in outputs:
        require(not (args.directory / name).exists(),
                f"Refusing to overwrite: {name}")
    for name, text in outputs.items():
        (args.directory / name).write_text(text, encoding="utf-8")
    for row in summary["measurements"]:
        print(row["case"], row["mode"], row["cycles_per_operation_slope"])


if __name__ == "__main__":
    main()
