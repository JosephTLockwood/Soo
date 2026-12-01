"""Reference (numpy) against the Rust kernel on sliced corpus programs: time and output.

    python compare_kernel.py OUT_DIR GCODE_DIR [--only name,name]

For each GCODE_DIR/<part>.gcode runs time_gcode.py twice, back to back and alone (one process at
a time): without the kernel, then with it. Prints one row per part (seconds, ratio, whether the
whole ProgramView and the KRL preview are the same) and writes OUT_DIR/summary.md. Exit code 1
when any output differs or the kernel was not used.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("gcode_dir")
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    out = Path(a.out)
    names = sorted(p.stem for p in Path(a.gcode_dir).glob("*.gcode"))
    if a.only:
        names = [n for n in names if n in a.only.split(",")]
    rows, bad = [], 0
    head = f"| {'part':24s} | {'moves':>6s} | {'chains':>6s} | {'numpy s':>8s} | {'kernel s':>8s} | {'faster':>6s} | same view | same KRL |"
    print(head, flush=True)
    for name in names:
        rec = {}
        for mode, flag in (("ref", ["--no-kernel"]), ("kernel", [])):
            subprocess.run([sys.executable, str(HERE / "time_gcode.py"), str(out / mode), a.gcode_dir, "--only", name, *flag],
                           check=True, stdout=subprocess.DEVNULL)
            rec[mode] = json.loads((out / mode / f"{name}.json").read_text())
        r, k = rec["ref"], rec["kernel"]
        same_view, same_krl = r["view_sha256"] == k["view_sha256"], r["krl_sha256"] == k["krl_sha256"]
        bad += not (same_view and same_krl and k["kernel"] and not r["kernel"])
        row = (f"| {name:24s} | {r['moves']:6d} | {r['planner']['chains'] or 0:6d} | {r['analysis_s']:8.1f} | {k['analysis_s']:8.1f} | "
               f"{r['analysis_s'] / max(k['analysis_s'], 1e-9):5.1f}x | {'yes' if same_view else 'NO':9s} | {'yes' if same_krl else 'NO':8s} |")
        rows.append((row, r["analysis_s"], k["analysis_s"]))
        print(row, flush=True)
    tr, tk = sum(r[1] for r in rows), sum(r[2] for r in rows)
    total = f"| {'all ' + str(len(rows)):24s} | {'':6s} | {'':6s} | {tr:8.1f} | {tk:8.1f} | {tr / max(tk, 1e-9):5.1f}x | {'':9s} | {'':8s} |"
    print(total)
    sep = "|" + "|".join("-" * (len(c)) for c in head.split("|")[1:-1]) + "|"
    (out / "summary.md").write_text("\n".join([head, sep, *[r[0] for r in rows], total]) + "\n")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
