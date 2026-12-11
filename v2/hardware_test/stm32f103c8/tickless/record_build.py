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

"""Record exact firmware, package and source identities for a flashed test."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--graph", type=Path, required=True)
    parser.add_argument("--firmware", type=Path, required=True)
    parser.add_argument("--flash-log", type=Path, required=True)
    parser.add_argument("--output-directory", type=Path, required=True)
    args = parser.parse_args()
    assert "Verification OK" in args.flash_log.read_text(), "Flash was not verified"
    nodes = json.loads(args.graph.read_text())["graph"]["nodes"]
    options = nodes["0"]["options"]
    packages = {}
    archives = {}
    compiler = None
    for node in nodes.values():
        ref = node.get("ref")
        if not ref or not node.get("package_id") or not node.get("prev"):
            continue
        name = ref.split("/", 1)[0]
        if name not in ("freertos", "libhal-freertos", "libhal", "libhal-util", "llvm-toolchain"):
            continue
        full = f"{ref}:{node['package_id']}#{node['prev']}"
        packages[name] = full
        if name in ("freertos", "libhal-freertos", "llvm-toolchain"):
            folder = Path(subprocess.check_output(["conan", "cache", "path", full], text=True).strip())
            if name == "llvm-toolchain":
                compiler = subprocess.check_output([str(folder / "bin/clang++"), "--version"], text=True).splitlines()[0]
            else:
                archives[name] = digest(next((folder / "lib").glob("*.a")))
    source = Path(__file__).parent
    result = {"target": "STM32F103C8", "build_type": "MinSizeRel",
              "clock_hz": int(options["clock_mhz"]) * 1_000_000,
              "tick_bits": int(options["tick_bits"]), "tick_hz": 1000,
              "compiler": compiler, "packages": packages,
              "archive_sha256": archives,
              "firmware_bytes": args.firmware.stat().st_size,
              "firmware_sha256": digest(args.firmware), "flash_verified": True,
              "source_sha256": {name: digest(source / name) for name in ("main.cpp", "conanfile.py", "CMakeLists.txt")}}
    assert result["firmware_bytes"] <= 65536
    args.output_directory.mkdir(parents=True, exist_ok=True)
    (args.output_directory / "build.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
