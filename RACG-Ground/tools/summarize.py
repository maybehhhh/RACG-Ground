#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Yuqi Shi
"""只读racg_evaluate的CSV并汇总；不重新推理、不选择最高分协议。

逐帧均值与micro分别报告。core/api时间用全部处理帧（含无GT sweeps），
精度只用有GT帧，不能把关键帧自身时间当作连续处理的摊销成本。
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import statistics


def read(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def ratio(a, b):
    return 100.0 * a / b if b else None


def metrics(c):
    tp, fp, tn, fn = (c[k] for k in ("tp", "fp", "tn", "fn"))
    giou, niou = ratio(tp, tp + fp + fn), ratio(tn, tn + fp + fn)
    return dict(precision=ratio(tp, tp + fp), recall=ratio(tp, tp + fn),
                f1=ratio(2 * tp, 2 * tp + fp + fn), ground_iou=giou, nonground_iou=niou,
                miou=(giou + niou) / 2 if giou is not None and niou is not None else None,
                accuracy=ratio(tp + tn, tp + fp + tn + fn))


def percentile(values, q):
    values = sorted(values)
    if not values: return None
    position = q * (len(values) - 1); lo, hi = math.floor(position), math.ceil(position)
    return values[lo] + (values[hi] - values[lo]) * (position - lo)


def timing(rows):
    out = {}
    for key in ("core_ms", "api_ms", "read_ms", "scoring_ms"):
        values = [float(r[key]) for r in rows]
        out[key] = dict(mean=statistics.fmean(values), median=statistics.median(values),
                        p95=percentile(values, .95), p99=percentile(values, .99), maximum=max(values))
    out["core_hz"] = 1000 / out["core_ms"]["mean"] if out["core_ms"]["mean"] else None
    out["api_hz"] = 1000 / out["api_ms"]["mean"] if out["api_ms"]["mean"] else None
    return out


def aggregate(frame_rows, count_rows):
    result = dict(calls=len(frame_rows), labeled_frames=sum(int(r["labeled"]) for r in frame_rows),
                  points=sum(int(r["points"]) for r in frame_rows), timing=timing(frame_rows), protocols={})
    grouped = defaultdict(list)
    for row in count_rows: grouped[row["protocol"]].append(row)
    for name, rows in sorted(grouped.items()):
        totals = {k: sum(int(r[k]) for r in rows) for k in ("tp", "fp", "tn", "fn", "ignored")}
        per_frame = [metrics({k: int(r[k]) for k in totals}) for r in rows]
        means, defined = {}, {}
        for metric in metrics(totals):
            values = [r[metric] for r in per_frame if r[metric] is not None]
            means[metric] = statistics.fmean(values) if values else None; defined[metric] = len(values)
        result["protocols"][name] = dict(frames=len(rows), counts=totals, micro_pct=metrics(totals),
                                          frame_mean_pct=means, defined_frames=defined)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, required=True, help="Same output-prefix used by racg_evaluate")
    parser.add_argument("--dataset", choices=["semantic_kitti", "nuscenes"], required=True)
    parser.add_argument("--output", type=Path, help="Defaults to PREFIX_summary.json")
    args = parser.parse_args()
    prefix = str(args.prefix)
    frames = read(Path(prefix + "_frames.csv")); counts = read(Path(prefix + "_confusion.csv"))
    if not frames: raise ValueError("Frame CSV is empty")
    keys = [(r["seq"], r["frame"]) for r in frames]
    if len(set(keys)) != len(keys): raise ValueError("Duplicate frame identity")
    lookup = dict(zip(keys, frames))
    expected = {"official_valid", "official_roi60", "all_valid", "roi60_valid", "all_labels"} if args.dataset == "semantic_kitti" else {"all_valid", "roi60_valid", "benchmark16_valid", "benchmark16_roi60", "all_labels"}
    seen = set(); per_frame_protocols = defaultdict(set)
    for row in counts:
        key = (row["seq"], row["frame"]); identity = key + (row["protocol"],)
        if key not in lookup or not int(lookup[key]["labeled"]) or identity in seen or row["protocol"] not in expected:
            raise ValueError("Unexpected/duplicate confusion row")
        values = [int(row[k]) for k in ("tp", "fp", "tn", "fn", "ignored")]
        if min(values) < 0 or sum(values) != int(lookup[key]["points"]): raise ValueError("Confusion rows do not conserve original points")
        seen.add(identity); per_frame_protocols[key].add(row["protocol"])
    for row in frames:
        if int(row["labeled"]) not in (0, 1): raise ValueError("Invalid labeled flag")
        if int(row["labeled"]) and per_frame_protocols[(row["seq"], row["frame"])] != expected: raise ValueError("Missing scored protocol")
        for key in ("core_ms", "api_ms", "read_ms", "scoring_ms"):
            if not math.isfinite(float(row[key])) or float(row[key]) < 0: raise ValueError("Invalid timing")
    sequences = {}
    for sequence in dict.fromkeys(r["seq"] for r in frames):
        sequences[sequence] = aggregate([r for r in frames if r["seq"] == sequence], [r for r in counts if r["seq"] == sequence])
    result = dict(dataset=args.dataset, primary_protocol="official_valid" if args.dataset == "semantic_kitti" else "all_valid",
                  units=dict(metrics="percent", timings="milliseconds"), all=aggregate(frames, counts), sequences=sequences,
                  notes=["Frame mean averages defined per-frame metrics; micro sums integer counts first.",
                         "Timings cover all calls, including unlabeled frames; GT never enters inference.",
                         "The primary binary ground protocol is a declared evaluation choice, not an official ground leaderboard.",
                         "No ROI cropping is applied to the primary score. ROI scores are separate diagnostics."])
    macro = {}
    for protocol in expected:
        rows = [v["protocols"][protocol]["frame_mean_pct"] for v in sequences.values() if protocol in v["protocols"]]
        if rows:
            macro[protocol] = {k: statistics.fmean(v[k] for v in rows if v[k] is not None) if any(v[k] is not None for v in rows) else None for k in rows[0]}
    result["sequence_macro_of_frame_means_pct"] = macro
    output = args.output or Path(prefix + "_summary.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(output.name + ".part")
    temporary.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(output)
    primary = result["all"]["protocols"].get(result["primary_protocol"])
    print(json.dumps(dict(calls=len(frames), labeled_frames=result["all"]["labeled_frames"],
                          primary_frame_mean_pct=primary["frame_mean_pct"] if primary else None,
                          core_mean_ms=result["all"]["timing"]["core_ms"]["mean"],
                          api_mean_ms=result["all"]["timing"]["api_ms"]["mean"], summary=str(output)), ensure_ascii=False))


if __name__ == "__main__":
    main()
