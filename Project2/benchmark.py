"""Generate MP2 scenarios and measure forwarding, drops, TTL and packet revisits."""
import argparse
import csv
import itertools
from pathlib import Path
import random
import subprocess
import sys
import tempfile

CHANGES = dict(stable=None, increase=40, decrease=1, create=2, disconnect=-1)


def scenario(n, topology, traffic, change, seed):
    if not 6 <= n <= 100:
        raise ValueError("generated topologies require 6..100 nodes")
    rng = random.Random(seed)
    edges = {}
    # Ring plus second-neighbor chords for the partial mesh.
    for step in range(1, 2 if topology == "ring" else 3):
        for i in range(n):
            key = tuple(sorted((i, (i + step) % n)))
            edges[key] = rng.randint(2, 9)
    edges[0, 1] = 5
    lines = [f"NODES {n}"] + [f"EDGE {u} {v} {w}" for (u, v), w in sorted(edges.items())]
    at = 20 * n
    events = []
    if change != "stable":
        v = n // 2 if change == "create" else 1
        events.append((at, f"LINK 0 {v} {CHANGES[change]}"))
    for i in range(60):
        a, b = rng.sample(range(n), 2)
        if i % 5 == 0:
            a, b = n - 1, 1
        offset = i - 30 if traffic == "burst" else (i - 30) * n // 3
        events.append((at + offset, f"PKT {a} {b}"))
    lines += [f"T {t} {event}" for t, event in sorted(events)]
    return "\n".join(lines) + "\n"


def stress_cases():
    yield "early", "NODES 3\nEDGE 0 1 4\nEDGE 1 2 4\nT 1 PKT 0 2\n"
    # Maintain connectivity but move the exit before the packet reaches it.
    lines = ["NODES 3", "EDGE 0 1 5", "EDGE 1 2 1", "T 100 PKT 0 2"]
    for i in range(12):
        t = 102 + 5 * i
        lines += [f"T {t} LINK {i % 2} 2 1", f"T {t} LINK {1 - i % 2} 2 -1"]
    yield "flap", "\n".join(lines) + "\n"


def cases(args):
    if args.stress:
        for name, data in stress_cases():
            yield (3, "path", "single", name, 0), data, "1"
        return
    for params in itertools.product(args.nodes, ["ring", "mesh"], ["burst", "spread"],
                                    CHANGES, args.seeds):
        yield params, scenario(*params), "60"


def observer(source):
    """Instrument a temporary copy only. Never expose hop history to the router."""
    edits = [
        ("struct Event {", "struct Event { std::bitset<100> visited;"),
        ("int64_t accumulated_cost) {",
         "int64_t accumulated_cost, std::bitset<100> visited = {}) {"),
        ("nxt->ttl_remaining = ttl_after_call;",
         "nxt->ttl_remaining = ttl_after_call; nxt->visited = visited; nxt->visited.set(at);"),
        ("forward_packet(at, dst, ttl_after, e->path_cost_so_far);",
         'if (e->visited.test(at)) fprintf(stderr, "REVISIT\\n");'
         " forward_packet(at, dst, ttl_after, e->path_cost_so_far, e->visited);"),
    ]
    for before, after in edits:
        if source.count(before) != 1:
            raise ValueError("unsupported simulator version, use --plain")
        source = source.replace(before, after)
    return "#include <bitset>\n" + source


def measure(exe, case, timeout, plain):
    try:
        p = subprocess.run([exe, "--scenario", case], capture_output=True,
                           timeout=timeout, text=True)
    except subprocess.TimeoutExpired:
        return {"status": "timeout"}
    log = p.stderr + p.stdout
    stat = dict(line.split(": ", 1) for line in log.splitlines() if ": " in line)
    fields = ("status", "packets_total", "packets_delivered", "packets_dropped",
              "path_cost_total", "control_bytes_total", "cost")
    result = {key: stat.get(key) for key in fields}
    result.update(ttl=log.count("TTL exhausted"),
                  revisits=None if plain else log.count("REVISIT"))
    if not result["status"] or (p.returncode and result["status"] == "SUCCESS"):
        result["status"] = "error"
        print(log[-400:], file=sys.stderr)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--lib", type=Path, default=Path("netsim2_lib.cc"))
    parser.add_argument("--router", type=Path, default=Path(__file__).with_name("router.cc"))
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--nodes", type=int, nargs="+", default=[6, 20, 50, 100])
    parser.add_argument("--seeds", type=int, nargs="+", default=[13, 71, 997])
    parser.add_argument("--stress", action="store_true")
    parser.add_argument("--plain", action="store_true")
    parser.add_argument("--timeout", type=float, default=10)
    parser.add_argument("--reject-revisits", action="store_true")
    args = parser.parse_args()
    if args.plain and args.reject_revisits:
        parser.error("--reject-revisits needs observation")
    fields = ("nodes topology traffic change seed version status packets_total "
              "packets_delivered packets_dropped ttl revisits path_cost_total control_bytes_total cost")
    writer = csv.DictWriter(sys.stdout, fields.split())
    writer.writeheader()
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        lib = args.lib
        if not args.plain:
            lib = root / "observed.cc"
            lib.write_text(observer(args.lib.read_text()))
        builds = {}
        for version, src in [("baseline", args.baseline), ("current", args.router)]:
            if src:
                exe = root / version
                subprocess.run(["g++", "-O2", "-I", args.lib.parent, src, lib, "-o", exe], check=True)
                builds[version] = exe
        case = root / "case.scn"
        for params, data, expected in cases(args):
            case.write_text(data)
            for version, exe in builds.items():
                result = measure(exe, case, args.timeout, args.plain)
                writer.writerow(dict(zip(fields.split(), params), version=version, **result))
                failed = (result["status"] != "SUCCESS" or result["packets_delivered"] != expected
                          or result["packets_dropped"] != "0" or result["ttl"] != 0
                          or (args.reject_revisits and result["revisits"] != 0))
                failures += int(failed)
    return int(failures > 0)


if __name__ == "__main__":
    sys.exit(main())
