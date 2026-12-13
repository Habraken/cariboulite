"""Compare measured reciprocal HiF links at 1 MS/s and 0 dBm requested TX."""
import csv
import json
from pathlib import Path
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator, FuncFormatter
import numpy as np

root = Path(__file__).resolve().parents[3]
out = Path(__file__).resolve().parent
measurements = []
sources = {}
summary = []
boards = (1, 2, 3, 4)
board4_runs = {"rx": "pi0-board4-rx-matrix-20261213T124234Z",
               "tx": "pi0-board4-tx-matrix-20261213T133958Z"}
for board in boards:
    for role in ("rx", "tx"):
        if board == 2:
            folder = root / "docs/baselines" / f"20261123-pi0-board2-{role}-frequency-rate-sweep"
            source = folder / "results.csv"
        elif board == 4:
            folder = (root / "docs/baselines/board4-qualification-20261212/full" /
                      f"board4-{role}-matrix" / board4_runs[role])
            verification = json.loads((folder / "matrix-verification.json").read_text())
            assert verification["passed"] and verification["matrix_points"] == 1376
            source = folder / "results.csv"
        else:
            folder = root / ("docs/baselines/board1-qualification-20261209" if board == 1
                             else "docs/baselines/board3-qualification-20261212/full")
            matches = list((folder / f"board{board}-{role}-matrix").glob("pi0-*/results.csv"))
            assert len(matches) == 1
            source = matches[0]
        plan = json.loads(source.with_name("plan.json").read_text())
        attenuation = plan["attenuation_db_nominal"]
        sources[f"{board}-{role}"] = str(source.relative_to(root))
        with source.open() as handle:
            rows = [row for row in csv.DictReader(handle) if row["phase"] == "matrix"
                    and int(row["sample_rate_hz"]) == 1000000]
        assert len(rows) == 172
        assert len({int(row["frequency_hz"]) for row in rows}) == 172
        assert {float(row["tx_power_dbm"]) for row in rows} == {0.0}
        for row in rows:
            measurements.append(dict(
                board=board, dut_role=role, attenuation_db=attenuation,
                frequency_hz=int(row["frequency_hz"]),
                rssi_dbm=float(row["rssi_mean_dbm"]),
                sinad_db=float(row["sinad_mean_db"]) if row["sinad_mean_db"] else None,
                sinad_valid_fraction=float(row["sinad_valid_fraction"]),
                transport_clean=row["transport_clean"].lower() == "true"))
        group = [row for row in measurements if row["board"] == board and row["dut_role"] == role]
        summary.append(dict(board=board, dut_role=role, attenuation_db=attenuation,
                            median_rssi_dbm=statistics.median(row["rssi_dbm"] for row in group),
                            median_sinad_db=statistics.median(row["sinad_db"] for row in group
                                                             if row["sinad_db"] is not None),
                            valid_sinad=sum(row["sinad_db"] is not None for row in group),
                            flagged=sum(not row["transport_clean"] for row in group)))
with (out / "comparison-1Msps-0dBm.csv").open("w") as handle:
    writer = csv.DictWriter(handle, fieldnames=measurements[0].keys())
    writer.writeheader()
    writer.writerows(measurements)

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10})
fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True, constrained_layout=True)
colors = {1: "#0072B2", 2: "#D55E00", 3: "#009E73", 4: "#CC79A7"}
for col, role in enumerate(("rx", "tx")):
    for board in boards:
        group = sorted((row for row in measurements
                        if row["board"] == board and row["dut_role"] == role),
                       key=lambda row: row["frequency_hz"])
        hz = [row["frequency_hz"] / 1e6 for row in group]
        label = f"#{board}    {group[0]['attenuation_db']} dB link"
        for axis, key in zip(axes[:, col], ("rssi_dbm", "sinad_db")):
            values = [row[key] if row[key] is not None else np.nan for row in group]
            axis.plot(hz, values, ".-", ms=3, lw=0.8, alpha=0.85,
                      color=colors[board], label=label)
            flagged = [row for row in group if not row["transport_clean"] and row[key] is not None]
            if flagged:
                axis.scatter([row["frequency_hz"] / 1e6 for row in flagged],
                             [row[key] for row in flagged], s=65,
                             facecolors="none", edgecolors=colors[board])
    axes[0, col].set_title("Original TX → reconstruction RX" if role == "rx"
                          else "Reconstruction TX → original RX", fontsize=12)
    axes[0, col].legend(fontsize=9)
    axes[1, col].set_xlabel("Requested RF frequency (MHz)")
    for axis in axes[:, col]:
        axis.grid(alpha=0.22)
        axis.set_xscale("log")
        axis.set_xlim(30, 6000)
        axis.xaxis.set_major_locator(FixedLocator([30, 50, 100, 200, 500, 1000, 2000, 4000, 6000]))
        axis.xaxis.set_major_formatter(FuncFormatter(lambda value, position: f"{value:g}"))
        axis.grid(which="minor", alpha=0.08)
axes[0, 0].set_ylabel("Receiver RSSI (dBm)")
axes[1, 0].set_ylabel("Estimated SINAD (dB)")
fig.suptitle("Reciprocal HiF frequency sweeps · 1 MS/s · 0 dBm requested TX", fontsize=16)
fig.supxlabel("Measured link results. #2 used 10 dB more attenuation. Missing SINAD creates gaps.\n"
              "Open circles mark transport flags. Different sessions used each board's recorded settings.",
              fontsize=9)
fig.savefig(out / "comparison-1Msps-0dBm.png", dpi=180)

groups = {(board, role): {r["frequency_hz"]: r for r in measurements
                         if r["board"] == board and r["dut_role"] == role}
          for board in boards for role in ("rx", "tx")}
differences = {}
for board in (3, 4):
    for role in ("rx", "tx"):
        a, b = groups[1, role], groups[board, role]
        assert set(a) == set(b)
        for key in ("rssi_dbm", "sinad_db"):
            values = [b[hz][key] - a[hz][key] for hz in a
                      if a[hz][key] is not None and b[hz][key] is not None
                      and a[hz]["transport_clean"] and b[hz]["transport_clean"]]
            differences[f"board{board}_minus_board1_{role}_{key}"] = {
                "paired_points": len(values), "median_difference": statistics.median(values)}
(out / "summary.json").write_text(json.dumps(dict(sources=sources, summary=summary,
                                                paired_differences=differences), indent=2) + "\n")
print(json.dumps(dict(summary=summary, paired_differences=differences), indent=2))
