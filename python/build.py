"""Build the native simulator with a system C++17 compiler."""
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
CPP = ROOT / "cpp"
MAC = sys.platform == "darwin"
LIBRARY = ROOT / ("_hl_sim.dylib" if MAC else "_hl_sim.so")


def build():
    cxx = os.environ.get("CXX") or shutil.which("clang++") or shutil.which("g++")
    if not cxx:
        raise SystemExit("Install clang++ or g++ with C++17 support, then run python build.py")
    flags = ["-Wall", "-Wextra", "-O3", "-std=c++17", "-fPIC", "-pthread", "-DNDEBUG", "-DEIGEN_MPL2_ONLY",
             "-DEIGEN_DONT_VECTORIZE", "-ffp-contract=off", "-I.", "-Icore",
             "-Icore/sensors", "-isystem", "eigen"]
    # Group small sources to avoid repeatedly parsing the Eigen headers.
    groups = [["sim_api.cpp", "core/world/*.cpp"], ["core/physics/*.cpp"],
              ["planner.cpp"], ["tracking.cpp"], ["target_tracking/*.cpp"],
              ["racing.cpp"], ["exploration.cpp"], ["autonomous_exploration/*.cpp"],
              ["core/sensors/**/*.cpp"]]
    with tempfile.TemporaryDirectory(dir=ROOT) as temp:
        def compile_group(index):
            source = Path(temp) / f"group{index}.cpp"
            obj = source.with_suffix(".o")
            source.write_text("".join(f'#include "{path.relative_to(CPP).as_posix()}"\n'
                                      for pattern in groups[index]
                                      for path in sorted(CPP.glob(pattern))))
            subprocess.run([cxx, *flags, "-c", source, "-o", obj], cwd=CPP, check=True)
            return obj

        jobs = int(os.environ.get("HL_JOBS", min(os.cpu_count() or 2, 8)))
        with ThreadPoolExecutor(max_workers=jobs) as pool:
            objects = list(pool.map(compile_group, range(len(groups))))
        output = Path(temp) / LIBRARY.name
        link = ["-dynamiclib", "-Wl,-install_name,@rpath/" + LIBRARY.name] if MAC else ["-shared", "-pthread"]
        subprocess.run([cxx, *link, *objects, "-o", output], check=True)
        output.replace(LIBRARY)
    print(f"Built {LIBRARY.name}", flush=True)


if __name__ == "__main__":
    build()
