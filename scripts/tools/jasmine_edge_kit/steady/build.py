"""Build the two C++17 helpers. No model files, camera or GPU are needed."""

import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent


def library_path(name):
    default = HERE.parents[3] / "outputs" / "jasmine_steady" / "native"
    root = Path(os.environ.get("JASMINE_STEADY_NATIVE", default)).expanduser().resolve()
    filename = f"steady_{name}.dll" if os.name == "nt" else f"_steady_{name}.so"
    return root / filename


def main():
    compiler = os.environ.get("CXX", "g++")
    flags = ["-std=c++17", "-O3", "-ffp-contract=off"]
    if os.name == "nt":
        flags.extend(["-shared", "-static-libgcc", "-static-libstdc++"])
    elif sys.platform == "darwin":
        flags.extend(["-fPIC", "-dynamiclib"])
    else:
        flags.extend(["-fPIC", "-shared"])
    for name in ("fastfuse", "fastcolor"):
        output = library_path(name)
        output.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(
            [compiler, *flags, str(HERE / f"{name}.cpp"), "-o", str(output)], check=True
        )
        print(output)


if __name__ == "__main__":
    main()
