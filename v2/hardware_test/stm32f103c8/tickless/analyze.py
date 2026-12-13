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

"""Measure tick and WFI GPIO intervals in a HALbord sigrok capture."""
import argparse
import configparser
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np


def edges(samples, channel):
    changes = np.diff(((samples >> channel) & 1).astype(np.int8))
    return np.flatnonzero(changes == 1) + 1, np.flatnonzero(changes == -1) + 1


def pulses(rises, falls):
    return [(int(a), int(falls[i])) for a in rises
            if (i := np.searchsorted(falls, a, side="right")) < len(falls)]


def summary(values):
    return {"count": len(values), "min_us": float(np.min(values)),
            "median_us": float(np.median(values)), "max_us": float(np.max(values))}


def analyze(path):
    with ZipFile(path) as archive:
        metadata = configparser.ConfigParser()
        metadata.read_string(archive.read("metadata").decode())
        device = metadata["device 1"]
        assert device["samplerate"] == "12 MHz"
        assert device["unitsize"] == "2"
        chunks = sorted((p for p in archive.namelist() if p.startswith("logic-1-")),
                        key=lambda p: int(p.rsplit("-", 1)[1]))
        samples = np.frombuffer(b"".join(archive.read(p) for p in chunks), dtype="<u2")
    rate = 12_000_000
    choices = []
    for bank, tick, sleep in (("primary/low", 10, 11), ("secondary/high", 0, 1)):
        rises, falls = edges(samples, tick)
        sleep_rises, sleep_falls = edges(samples, sleep)
        windows = pulses(sleep_rises, sleep_falls)
        if not windows:
            continue
        periods = np.diff(rises) * 1e6 / rate
        regular = (periods > 900) & (periods < 1100)
        changes = np.diff(np.r_[False, regular, False].astype(np.int8))
        runs = [(int(a), int(b)) for a, b in zip(np.flatnonzero(changes == 1),
                                                np.flatnonzero(changes == -1))
                if b-a >= 30]
        if len(runs) == 1:
            a, b = runs[0]
            baseline = rises[a:b+1]
            # Capture begins before reset; discard the previous run's windows.
            windows = [(start, end) for start, end in windows if start > baseline[-1]]
            choices.append((bank, tick, sleep, rises, falls, windows,
                            periods[a:b], baseline))
    assert len(choices) == 1, "Cannot identify one valid mux bank"
    bank, tick, sleep, rises, falls, windows, periods, baseline = choices[0]
    widths = np.array([(b-a) * 1e6 / rate for a, b in windows])
    long = widths[(widths > 10_000) & (widths < 17_000)]
    early = widths[(widths > 100) & (widths < 800)]
    assert len(long) >= 2, "Missing long tick-suppressed sleeps"
    assert len(early) >= 8, "Missing sub-tick interrupt wakeups"
    inside = sum(int(np.count_nonzero((rises > a) & (rises < b))) for a, b in windows)
    assert inside == 0, "Tick ISR ran inside a PRIMASK-protected WFI window"
    result = {"capture": path.name, "samplerate_hz": rate,
              "sample_count": len(samples), "mux_bank": bank,
              "tick_channel": tick, "sleep_channel": sleep,
              "baseline_start_sample": int(baseline[0]),
              "baseline_end_sample": int(baseline[-1]),
              "periodic_tick": summary(periods), "long_wfi_window": summary(long),
              "subtick_wfi_window": summary(early), "complete_wfi_windows": len(windows),
              "tick_isrs_inside_wfi_windows": inside}
    path.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
    # Export a small event table, retaining the original .sr as raw evidence.
    with path.with_suffix(".csv").open("w") as output:
        output.write("event,start_sample,end_sample,microseconds\n")
        for a, b in pulses(rises, falls):
            output.write(f"tick,{a},{b},{(b-a)*1e6/rate:.6f}\n")
        for a, b in windows:
            output.write(f"wfi,{a},{b},{(b-a)*1e6/rate:.6f}\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path, nargs="+")
    args = parser.parse_args()
    for path in args.captures:
        print(json.dumps(analyze(path), indent=2))


if __name__ == "__main__":
    main()
