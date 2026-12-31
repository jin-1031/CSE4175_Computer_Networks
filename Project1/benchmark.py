"""Run the MP1 simulator against deterministic input files. Python 3.9+."""
import argparse
import csv
import itertools
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time


def sample(kind, size):
    if kind == "binary":
        return random.Random(17).randbytes(size)
    if kind == "text":
        return (b"network test 01\n" * (size // 16 + 1))[:size]
    # Valid 8-bit grayscale PGM with a one-row raster of exactly size bytes.
    for width in range(size - 32, size):
        header = f"P5\n{width} 1\n255\n".encode()
        if len(header) + width == size and width > 0:
            return header + bytes(i % 256 for i in range(width))
    raise ValueError("choose a larger PGM size")


def run(args, root, src, ber, seed, exe):
    dst = root / "out.rx"
    dst.unlink(missing_ok=True)
    cmd = [str(args.sim.resolve()), str(exe.resolve()), "--input", str(src),
           "--output", str(dst), "--ber", str(ber), "--seed", str(seed),
           "--max_bytes", str(max(1000, 100 * src.stat().st_size))]
    start = time.perf_counter()
    try:
        p = subprocess.run(cmd, capture_output=True, timeout=args.timeout, cwd=root)
    except subprocess.TimeoutExpired:
        return dict(status="timeout")
    log = (p.stdout + p.stderr).decode(errors="replace")
    stat = dict(line.split(": ", 1) for line in log.splitlines() if ": " in line)
    ok = (p.returncode == 0 and stat.get("status") == "SUCCESS" and
          dst.exists() and src.read_bytes() == dst.read_bytes())
    if not ok:
        print(log[-500:], file=sys.stderr)
    return dict(status="ok" if ok else "failed", cost=stat.get("cost"),
                frames=stat.get("frames_total"), naks=stat.get("frames_naked"),
                seconds=round(time.perf_counter() - start, 6))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", type=Path, default=Path("netsim"))
    parser.add_argument("--sender", type=Path, default=Path("sender"))
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--sizes", nargs="+", type=int, default=[96, 4096, 65536, 262144])
    parser.add_argument("--seeds", nargs="+", type=int, default=[13, 71, 997])
    parser.add_argument("--ber", nargs="+", type=float, default=[0, 1e-7, 1e-5, 1e-4, 1e-3])
    parser.add_argument("--timeout", type=float, default=15)
    args = parser.parse_args()
    writer = csv.DictWriter(sys.stdout, "format size seed ber version status cost frames naks seconds".split())
    writer.writeheader()
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        for kind, size in itertools.product(["text", "binary", "pgm"], args.sizes):
            src = root / ("input." + kind)
            src.write_bytes(sample(kind, size))
            for seed, ber in itertools.product(args.seeds, args.ber):
                for label, exe in [("baseline", args.baseline), ("current", args.sender)]:
                    if not exe:
                        continue
                    result = run(args, root, src, ber, seed, exe)
                    writer.writerow(dict(format=kind, size=size, seed=seed, ber=ber,
                                         version=label, **result))
                    failures += result["status"] != "ok"
    return int(failures > 0)


if __name__ == "__main__":
    sys.exit(main())
