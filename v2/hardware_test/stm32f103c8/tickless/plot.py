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

"""Plot the periodic-to-tickless transition from analyzed capture events."""
import argparse
import csv
import json
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "tickless-matplotlib"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    metadata = json.loads(args.capture.with_suffix(".json").read_text())
    with args.capture.with_suffix(".csv").open() as source:
        rows = list(csv.DictReader(source))
    rate = metadata["samplerate_hz"]
    origin = metadata["baseline_end_sample"] - 32 * metadata["periodic_tick"]["median_us"] * rate / 1e6
    events = {name: [] for name in ("tick", "wfi")}
    for row in rows:
        start = (int(row["start_sample"]) - origin) * 1000 / rate
        end = (int(row["end_sample"]) - origin) * 1000 / rate
        if end >= 0 and start < 70:
            events[row["event"]].append((max(0, start), end - max(0, start)))
    figure, axes = plt.subplots(2, 1, figsize=(10, 3.5), sharex=True)
    for axis, name, color in zip(axes, ("tick", "wfi"), ("#a23a2d", "#247ba0")):
        if name == "tick":
            axis.vlines([start for start, _ in events[name]], 0, 1,
                        color=color, linewidth=0.8)
        else:
            axis.broken_barh(events[name], (0, 1), facecolors=color)
        axis.set_ylim(-0.05, 1.05)
        axis.set_yticks([])
        axis.set_ylabel("Tick ISR entry" if name == "tick" else "WFI window", rotation=0, ha="right", va="center")
        axis.grid(axis="x", alpha=0.2)
        axis.spines[["top", "right", "left"]].set_visible(False)
    axes[0].set_title("Normal ticks followed by a tickless 32-tick wait", loc="left", pad=18)
    axes[0].text(16, 1.08, "Normal ticking", ha="center", color="#a23a2d")
    axes[0].text(49, 1.08, "Tickless wait", ha="center", color="#247ba0")
    axes[-1].set_xlim(0, 70)
    axes[-1].set_xlabel("Time (ms), measured by the 12 MHz logic analyzer")
    figure.tight_layout()
    figure.savefig(args.output, dpi=160)
    plt.close(figure)


if __name__ == "__main__":
    main()
