#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Yuqi Shi
"""从用户已有SemanticKITTI原始文件生成连续帧TSV；不下载或修改数据。

输出无表头四列：seq、六位frame、scan路径、label路径或'-'。
默认要求逐点GT完整；主程序评测所有原始点，GT不参与推理。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

# 官方带逐点标签的00–10各完整序列长度；避免把截短末尾误当完整序列。
EXPECTED_FRAMES = {"00": 4541, "01": 1101, "02": 4661, "03": 801, "04": 271,
                   "05": 2761, "06": 1101, "07": 1101, "08": 4071, "09": 1591, "10": 1201}


def field(value: str) -> str:
    if any(c in value for c in "\t\r\n"):
        raise ValueError("TSV fields must not contain tabs or newlines")
    return value


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True, help="Dataset root containing sequences/, or sequences/ itself")
    parser.add_argument("--sequences", nargs="+", required=True, help="Sequence IDs, e.g. 01 04 07 08")
    parser.add_argument("--output", type=Path, required=True, help="New manifest path; existing outputs are refused")
    parser.add_argument("--relative", action="store_true", help="Write paths relative to the output manifest directory")
    parser.add_argument("--allow-unlabeled", action="store_true", help="Use '-' for absent labels; scans still run and update state")
    parser.add_argument("--allow-partial", action="store_true", help="Allow a contiguous prefix shorter than the known official length")
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError(f"Refusing to overwrite output: {args.output}")
    root = args.root.resolve()
    sequence_root = root / "sequences" if (root / "sequences").is_dir() else root
    sequences = []
    for text in args.sequences:
        if not text.isdigit() or not 0 <= int(text) <= 21:
            raise ValueError(f"Expected KITTI sequence IDs 00..21: {text}")
        name = f"{int(text):02d}"
        if name in sequences:
            raise ValueError(f"Duplicate sequence: {name}")
        sequences.append(name)
    output = args.output.resolve()
    entries, inventory = [], []
    for sequence in sequences:
        directory = sequence_root / sequence
        scans = sorted((directory / "velodyne").glob("*.bin"))
        if not scans:
            raise ValueError(f"No native raw .bin scans found: {directory / 'velodyne'}")
        if any(not p.stem.isdigit() or len(p.stem) != 6 for p in scans):
            raise ValueError(f"Expected six-digit scan filenames: {sequence}")
        indices = [int(p.stem) for p in scans]
        if indices != list(range(len(scans))):
            raise ValueError(f"Scans are not contiguous from 000000; no frames are silently skipped: {sequence}")
        expected = EXPECTED_FRAMES.get(sequence)
        if expected is not None and not args.allow_partial and len(scans) != expected:
            raise ValueError(f"{sequence}: expected {expected} scans, found {len(scans)}; obtain the complete sequence or explicitly use --allow-partial")
        if expected is not None and len(scans) > expected:
            raise ValueError(f"{sequence}: too many scans for the official sequence")
        scan_names = {p.stem for p in scans}
        orphan_labels = [p for p in (directory / "labels").glob("*.label") if p.stem not in scan_names]
        if orphan_labels:
            raise ValueError(f"Label has no matching scan: {orphan_labels[0]}")
        points = 0; labeled = 0
        for scan in scans:
            size = scan.stat().st_size
            if not size or size % 16:
                raise ValueError(f"Expected non-empty float32 XYZI file: {scan}")
            label = directory / "labels" / f"{scan.stem}.label"
            label_field = "-"
            if label.is_file():
                if label.stat().st_size != size // 4:
                    raise ValueError(f"Raw uint32 point-label count differs from scan: {label}")
                label_field = str(label.resolve()); labeled += 1
            elif not args.allow_unlabeled:
                raise ValueError(f"Missing point label: {label}; use --allow-unlabeled only for intentional inference-only frames")
            scan_field = str(scan.resolve())
            if args.relative:
                import os
                scan_field = os.path.relpath(scan.resolve(), output.parent)
                if label_field != "-": label_field = os.path.relpath(Path(label_field), output.parent)
            entries.append([field(sequence), field(scan.stem), field(scan_field), field(label_field)])
            points += size // 16
        inventory.append(dict(sequence=sequence, calls=len(scans), labeled_frames=labeled, points=points,
                              complete_official_sequence=expected is not None and len(scans) == expected))
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(output.name + ".part")
    temporary.write_text("".join("\t".join(row) + "\n" for row in entries), encoding="utf-8")
    temporary.replace(output)
    print(json.dumps(dict(manifest=str(output), calls=len(entries), sequences=inventory), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
