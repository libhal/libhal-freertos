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

"""Extract HALbord marker timings from run_logic.py's sigrok sessions."""
import argparse
import configparser
import csv
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np


def require(condition, message):
    if not condition:
        raise ValueError(message)


def edges(samples, channel):
    level = (samples >> channel) & 1
    positions = np.flatnonzero(level[1:] != level[:-1]) + 1
    return positions[level[positions] == 1], positions[level[positions] == 0]


def pulses(rises, falls):
    result = []
    for rise in rises:
        following = falls[falls > rise]
        require(len(following) > 0, "Capture ended during a marker pulse")
        fall = following[0]
        require(not np.any((rises > rise) & (rises < fall)), "Unpaired edge")
        result.append((int(rise), int(fall)))
    return result


def analyze(path):
    with ZipFile(path) as session:
        metadata = configparser.ConfigParser()
        metadata.read_string(session.read("metadata").decode())
        device = metadata["device 1"]
        require(device["samplerate"] == "12 MHz", "Expected 12 MHz capture")
        require(device["unitsize"] == "2", "Expected 16-bit samples")
        for channel in range(16):
            require(device[f"probe{channel + 1}"] == f"D{channel}",
                    "Expected all 16 channels in their original order")
        chunks = sorted((name for name in session.namelist()
                         if name.startswith("logic-1-")),
                        key=lambda name: int(name.rsplit("-", 1)[1]))
        samples = np.frombuffer(b"".join(session.read(name) for name in chunks),
                                dtype="<u2")

    rate = 12_000_000
    candidates = []
    for bank, irq_channel, task_channel in (("low", 10, 11), ("high", 0, 1)):
        irq_rises, irq_falls = edges(samples, irq_channel)
        task_rises, task_falls = edges(samples, task_channel)
        task_pulses = pulses(task_rises, task_falls)
        gates = [(start, end) for start, end in task_pulses
                 if 0.020 * rate < end - start < 0.050 * rate]
        if len(gates) == 1:
            candidates.append((bank, irq_channel, task_channel,
                               irq_rises, irq_falls, task_pulses, gates[0]))
    require(len(candidates) == 1, "Cannot uniquely identify the mux bank")
    bank, irq_channel, task_channel, rises, falls, task_pulses, gate = candidates[0]
    start, end = gate
    tick_edges = sorted(int(edge) for edge in np.concatenate((rises, falls))
                        if start < edge < end)
    require(len(tick_edges) == 32, "Expected 32 tick-boundary edges")
    irq_pulses = [(a, b) for a, b in pulses(rises, falls) if a > end]
    task_pulses = [(a, b) for a, b in task_pulses if a > end]
    require(len(irq_pulses) == 32, "Expected 32 ISR pulses")
    require(len(task_pulses) == 64, "Expected 64 task wakeup pulses")

    events = []

    def record(kind, index, first, last):
        events.append({"event": kind, "index": index,
                       "start_sample": first, "end_sample": last,
                       "samples": last - first,
                       "microseconds": (last - first) * 1e6 / rate})

    for index, (a, b) in enumerate(zip(tick_edges, tick_edges[1:]), 1):
        require(0.0008 * rate < b - a < 0.0012 *
                rate, "Unexpected tick period")
        record("tick_interval", index, a, b)
    for index, (entry, exit_) in enumerate(irq_pulses, 1):
        # Commands alternate task-context notification, then ISR notification.
        resumed = task_pulses[index * 2 - 1][0]
        previous = task_pulses[index * 2 - 2][1]
        require(previous < entry < exit_ < resumed,
                "ISR markers do not match alternating task wakeups")
        require(resumed - entry < 0.001 * rate, "ISR wakeup exceeded one tick")
        record("isr_marker_width", index, entry, exit_)
        record("isr_entry_to_task", index, entry, resumed)
        record("isr_exit_to_task", index, exit_, resumed)

    measurements = {}
    for kind in sorted({event["event"] for event in events}):
        values = [event["microseconds"]
                  for event in events if event["event"] == kind]
        measurements[kind] = {"count": len(values), "min_us": min(values),
                              "median_us": float(np.median(values)),
                              "max_us": max(values)}
    return {"session": path.name, "sample_rate_hz": rate,
            "sample_count": len(samples), "mux_select": bank,
            "isr_channel": f"D{irq_channel}", "task_channel": f"D{task_channel}",
            "isr_pulses": len(irq_pulses), "task_pulses": len(task_pulses),
            "measurements": measurements}, events


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    sessions = sorted(args.directory.glob("logic-run-*.sr"))
    require(bool(sessions), "No sigrok sessions found")
    # Analyze everything before writing any output, so a bad run fails the set.
    results = [(path, *analyze(path)) for path in sessions]
    outputs = {args.directory / "measurements.json": json.dumps(
        [summary for _, summary, _ in results], indent=2) + "\n"}
    for path, _, events in results:
        stream = io.StringIO()
        writer = csv.DictWriter(stream, fieldnames=list(events[0]),
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(events)
        outputs[path.with_suffix(".csv")] = stream.getvalue()
    for path in outputs:
        require(not path.exists(), f"Refusing to overwrite: {path}")
    for path, content in outputs.items():
        path.write_text(content, encoding="utf-8")
    print(outputs[args.directory / "measurements.json"], end="")


if __name__ == "__main__":
    main()
