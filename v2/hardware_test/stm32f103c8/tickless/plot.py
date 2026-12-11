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

"""Compare periodic ticks and bounded tickless sleep, with a wake-gap zoom."""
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
    build = json.loads((args.capture.parent.parent / "build.json").read_text())
    with args.capture.with_suffix(".csv").open() as source:
        rows = list(csv.DictReader(source))
    rate = metadata["samplerate_hz"]
    events = {name: [(int(row["start_sample"]), int(row["end_sample"]))
                     for row in rows if row["event"] == name]
              for name in ("tick", "wfi")}
    baseline = [start for start, _ in events["tick"]
                if metadata["baseline_start_sample"] <= start <= metadata["baseline_end_sample"]][-32:]
    windows = events["wfi"][:2]
    assert len(baseline) == 32 and len(windows) == 2
    origin = windows[0][0]
    # This fixture's first finite wait consists of two bounded WFI windows.
    # End at its first tick ISR, excluding UART reporting and later test cases.
    deadline = next(start for start, _ in events["tick"] if start >= windows[-1][1])
    ticks = [start for start, _ in events["tick"] if origin <= start <= deadline]
    assert len(ticks) == 1
    milliseconds = lambda sample: (sample - origin) * 1000 / rate
    gap_start, gap_end = windows[0][1], windows[1][0]
    gap_us = (gap_end - gap_start) * 1e6 / rate
    red, blue = "#a23a2d", "#247ba0"
    figure, axes = plt.subplots(3, 1, figsize=(11, 8),
                                gridspec_kw={"height_ratios": [1, 1.6, 1.1]},
                                layout="constrained")
    for axis in axes:
        axis.grid(axis="x", alpha=0.2)
        axis.spines[["top", "right", "left"]].set_visible(False)

    periodic_origin = baseline[0] - rate / 2000
    axes[0].vlines([(sample - periodic_origin) * 1000 / rate for sample in baseline],
                   0, 1, color=red, linewidth=1)
    axes[0].set(title="A. Periodic ticking: 32 consecutive scheduler tick ISR entries",
                xlim=(0, 33), ylim=(-0.05, 1.1), yticks=[],
                xlabel="Time within periodic excerpt (ms)", ylabel="Tick ISR entry")

    for index, (start, end) in enumerate(windows, 1):
        a, b = milliseconds(start), milliseconds(end)
        axes[1].broken_barh([(a, b-a)], (0, 0.45), facecolors=blue)
        axes[1].text((a+b)/2, 0.22, f"WFI {index}: {b-a:.2f} ms",
                     ha="center", va="center", color="white")
    axes[1].vlines([milliseconds(sample) for sample in ticks], 0.65, 1,
                   color=red, linewidth=1.5)
    axes[1].annotate("1 scheduler tick ISR\nat the deadline",
                     xy=(milliseconds(deadline), 0.8), xytext=(25.5, 1.17),
                     ha="center", color=red, arrowprops={"arrowstyle": "->", "color": red})
    axes[1].annotate("Bounded timer wake;\nprocessing gap enlarged in C",
                     xy=(milliseconds(gap_start), 0.45), xytext=(16, 1.17),
                     ha="center", arrowprops={"arrowstyle": "->"})
    axes[1].set(title="B. Tickless 32-tick wait: two bounded sleeps, one scheduler tick ISR",
                xlim=(-0.25, 33), ylim=(-0.05, 1.65),
                yticks=[0.22, 0.82], yticklabels=["WFI marker\n(D11 high)", "Tick ISR entry\n(D10 rising)"],
                xlabel="Time from first tickless WFI marker (ms)")

    axes[2].step([-5, 0, gap_us, gap_us+5], [1, 0, 1, 1],
                 where="post", color=blue, linewidth=2)
    axes[2].axvspan(0, gap_us, color="#e6e6e6")
    axes[2].text(gap_us/2, 0.55, f"{gap_us:.2f} µs awake\naccount time + rearm\nno scheduler tick ISR",
                 ha="center", va="center")
    axes[2].set(title="C. Intermediate wake: the CPU briefly processes, then sleeps again",
                xlim=(-5, gap_us+5), ylim=(-0.1, 1.25),
                yticks=[0, 1], yticklabels=["Low / processing", "High / around WFI"],
                xlabel="Time from end of first WFI marker (µs)")
    run = args.capture.stem.removeprefix("logic-run-")
    figure.suptitle(f"STM32F103C8 • {build['clock_hz']/1e6:g} MHz / {build['tick_bits']}-bit ticks • "
                    f"run {run} • {rate/1e6:g} MHz logic analyzer\n"
                    "Red lines mark ISR entry only; blue marks GPIO high around WFI",
                    fontsize=12)
    figure.savefig(args.output, dpi=160)
    plt.close(figure)


if __name__ == "__main__":
    main()
