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

"""Plot four actual GPIO windows from the first isolated-access capture."""
import argparse
import csv
import json
from pathlib import Path
from zipfile import ZipFile

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    output = args.directory / "isolated-read-windows.png"
    if output.exists():
        parser.error(f"Refusing to overwrite: {output}")
    summary = json.loads((args.directory / "comparison.json").read_text())
    run = summary["runs"][0]
    rate = summary["sample_rate_hz"]
    channel = int(run["window_channel"].removeprefix("D"))
    session_path = args.directory / run["session"]
    with ZipFile(session_path) as session:
        chunks = sorted((n for n in session.namelist() if n.startswith("logic-1-")),
                        key=lambda n: int(n.rsplit("-", 1)[1]))
        samples = np.frombuffer(b"".join(session.read(n)
                                for n in chunks), dtype="<u2")
    with (args.directory / "events.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    figure, axes = plt.subplots(4, 1, figsize=(10, 5.2), sharex=True,
                                layout="constrained")
    figure.suptitle(f"Isolated accessor calls: captured GPIO windows\n"
                    f"STM32F103C8, 72 MHz · {summary['build_type']} · 12 MHz FX2", fontsize=13)
    selections = (("global", 64), ("tls", 64), ("global", 256), ("tls", 256))
    for axis, (case, count) in zip(axes, selections):
        row = next(r for r in rows if r["run"] == session_path.stem
                   and r["task"] == "1" and r["sample"] == "0"
                   and r["case"] == case and int(r["iterations"]) == count)
        start, end = int(row["start_sample"]), int(row["end_sample"])
        lo, hi = start - int(3e-6 * rate), end + int(3e-6 * rate)
        times = (np.arange(lo, hi) - start) * 1e6 / rate
        levels = (samples[lo:hi] >> channel) & 1
        axis.step(times, levels, where="post", linewidth=1.7,
                  color="#d66a24" if case == "tls" else "#276baa")
        width = (end - start) * 1e6 / rate
        axis.text(width + 4, 0.65, f"{width:.2f} µs", fontsize=10)
        axis.set_ylabel(f"{case.upper()}\n{count} calls", rotation=0,
                        ha="right", va="center", fontsize=10)
        axis.set_ylim(-0.15, 1.4)
        axis.set_yticks([])
        axis.grid(axis="x", alpha=0.2)
        axis.spines[["top", "right", "left"]].set_visible(False)
    axes[-1].set_xlim(-3, 210)
    axes[-1].set_xlabel(
        "Microseconds from each window's rising edge (windows aligned for comparison)")
    figure.savefig(output, dpi=160)
    print(output)


if __name__ == "__main__":
    main()
