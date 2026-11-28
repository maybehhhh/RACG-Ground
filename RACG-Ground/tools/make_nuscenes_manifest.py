#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Yuqi Shi
"""从本地官方nuScenes元数据生成LIDAR_TOP清单；不下载、不转换坐标、不使用MOS。

默认只列关键帧。--continuous严格展开首末关键帧之间的sample_data next链，
无GT sweeps标为'-'但仍参与后续算法状态更新。大JSON用标准库流式解码。
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path


def records(path):
    """按顶层数组逐记录读取，不将GB级sample_data.json整体装入内存。"""
    decoder = json.JSONDecoder()
    with path.open(encoding="utf-8") as stream:
        buffer = stream.read(1 << 20); position = 0; started = False
        while True:
            while position < len(buffer) and buffer[position].isspace(): position += 1
            if not started:
                if position >= len(buffer) or buffer[position] != "[":
                    raise ValueError(f"Expected a JSON array: {path}")
                position += 1; started = True
            while position < len(buffer) and (buffer[position].isspace() or buffer[position] == ","):
                position += 1
            if position < len(buffer) and buffer[position] == "]": return
            if position >= len(buffer):
                buffer = stream.read(1 << 20); position = 0
                if not buffer: raise ValueError(f"Unexpected JSON end: {path}")
                continue
            try:
                value, end = decoder.raw_decode(buffer, position)
            except json.JSONDecodeError:
                tail = stream.read(1 << 20)
                if not tail: raise
                buffer = buffer[position:] + tail; position = 0
                continue
            position = end
            if not isinstance(value, dict): raise ValueError(f"Expected JSON object records: {path}")
            yield value


def indexed(path):
    result = {}
    for row in records(path):
        token = row["token"]
        if token in result: raise ValueError(f"Duplicate metadata token: {path}: {token}")
        result[token] = row
    return result


def payload_path(root, filename):
    relative = Path(filename)
    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError(f"Metadata filename must be relative to --root: {filename}")
    return (root / relative).resolve()


def tsv_field(value):
    if any(c in value for c in "\t\r\n"):
        raise ValueError("TSV fields cannot contain tabs/newlines")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True, help="nuScenes dataset root containing metadata, samples/, sweeps/ and lidarseg/")
    parser.add_argument("--version", choices=["v1.0-trainval", "v1.0-mini", "v1.0-test"], default="v1.0-trainval")
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--scenes", nargs="+", help="Explicit scene names, e.g. scene-0001 scene-0002")
    selection.add_argument("--split", choices=["train", "val", "test", "mini_train", "mini_val"], help="Official split names from the optional installed nuscenes-devkit")
    parser.add_argument("--continuous", action="store_true", help="Include every LIDAR_TOP sweep between the first and last keyframes")
    parser.add_argument("--allow-unlabeled", action="store_true", help="Allow keyframes without lidarseg GT, e.g. the official test set")
    parser.add_argument("--relative", action="store_true", help="Write paths relative to the output manifest directory")
    parser.add_argument("--output", type=Path, required=True, help="New four-column TSV path; existing outputs are refused")
    args = parser.parse_args()
    if args.output.exists(): raise ValueError(f"Refusing to overwrite output: {args.output}")
    root = args.root.resolve(); metadata = root / args.version; output = args.output.resolve()
    scene_table = indexed(metadata / "scene.json")
    by_name = {r["name"]: r for r in scene_table.values()}
    if len(by_name) != len(scene_table): raise ValueError("Duplicate scene names in metadata")
    if args.split:
        try:
            from nuscenes.utils.splits import create_splits_scenes
        except ImportError as exc:
            raise RuntimeError("--split requires the optional nuscenes-devkit; install it or pass explicit --scenes") from exc
        names = list(create_splits_scenes(verbose=False)[args.split])
    else:
        names = list(args.scenes)
    if len(names) != len(set(names)): raise ValueError("Duplicate selected scene names")
    absent = sorted(set(names) - set(by_name))
    if absent: raise ValueError(f"Scenes do not exist in {args.version}: {', '.join(absent[:10])}")
    names.sort()
    selected_scenes = {by_name[name]["token"] for name in names}
    samples = {}
    for row in records(metadata / "sample.json"):
        if row["scene_token"] in selected_scenes:
            if row["token"] in samples: raise ValueError("Duplicate sample token")
            samples[row["token"]] = row
    sensors = indexed(metadata / "sensor.json")
    calibration = indexed(metadata / "calibrated_sensor.json")
    lidar_calibrations = {token for token, row in calibration.items() if sensors[row["sensor_token"]]["channel"] == "LIDAR_TOP"}
    if not lidar_calibrations: raise ValueError("No LIDAR_TOP calibrated sensor found")
    labels = {}
    label_metadata = metadata / "lidarseg.json"
    if label_metadata.is_file():
        for row in records(label_metadata):
            token = row["sample_data_token"]
            if token in labels: raise ValueError("Duplicate lidarseg sample_data_token")
            labels[token] = row["filename"]
    elif not args.allow_unlabeled:
        raise ValueError("Missing lidarseg.json; detection/MOS annotations cannot replace raw lidarseg GT")
    scans, key_by_sample = {}, {}
    for row in records(metadata / "sample_data.json"):
        if row["sample_token"] not in samples or row["calibrated_sensor_token"] not in lidar_calibrations:
            continue
        if not args.continuous and not row["is_key_frame"]: continue
        token = row["token"]
        if token in scans: raise ValueError("Duplicate LIDAR_TOP sample_data token")
        scans[token] = {k: row[k] for k in ("token", "sample_token", "timestamp", "filename", "is_key_frame", "prev", "next")}
        if row["is_key_frame"]:
            if row["sample_token"] in key_by_sample: raise ValueError("Multiple LIDAR_TOP keyframes for one sample")
            key_by_sample[row["sample_token"]] = scans[token]
    entries, scene_summary = [], []
    for name in names:
        scene = by_name[name]; current = scene["first_sample_token"]; previous = ""; chain = []; visited = set()
        while current:
            if current in visited or current not in samples: raise ValueError(f"Broken/cyclic sample chain: {name}")
            visited.add(current); row = samples[current]
            if row["scene_token"] != scene["token"] or row["prev"] != previous: raise ValueError(f"Invalid sample scene/prev link: {name}")
            if current not in key_by_sample: raise ValueError(f"Missing LIDAR_TOP keyframe metadata: {name}: {current}")
            chain.append(key_by_sample[current]); previous = current; current = row["next"]
        if len(chain) != scene["nbr_samples"] or previous != scene["last_sample_token"]:
            raise ValueError(f"Sample chain does not match scene first/last/count: {name}")
        if any(a["timestamp"] >= b["timestamp"] for a, b in zip(chain, chain[1:])):
            raise ValueError(f"Non-increasing keyframe timestamps: {name}")
        if args.continuous:
            expanded = []; token = chain[0]["token"]; last = chain[-1]["token"]; seen = set(); prev = None
            while True:
                if token in seen or token not in scans: raise ValueError(f"Missing/cyclic continuous LIDAR_TOP link: {name}: {token}")
                seen.add(token); scan = scans[token]
                if samples[scan["sample_token"]]["scene_token"] != scene["token"]:
                    raise ValueError(f"Continuous chain crossed a scene boundary: {name}")
                if prev is not None and (scan["prev"] != prev["token"] or scan["timestamp"] <= prev["timestamp"]):
                    raise ValueError(f"Broken continuous prev/time link: {name}")
                expanded.append(scan)
                if token == last: break
                if not scan["next"] or scan["timestamp"] >= chain[-1]["timestamp"]:
                    raise ValueError(f"Continuous chain did not reach the last keyframe: {name}")
                prev = scan; token = scan["next"]
            if [r["token"] for r in expanded if r["is_key_frame"]] != [r["token"] for r in chain]:
                raise ValueError(f"Continuous chain omits/reorders a keyframe: {name}")
        else:
            expanded = chain
        labeled_count = 0; point_count = 0
        for index, scan in enumerate(expanded):
            path = payload_path(root, scan["filename"])
            if not path.is_file() or not path.stat().st_size or path.stat().st_size % 20:
                raise ValueError(f"Missing/invalid float32 XYZI+ring scan; no frame is silently skipped: {path}")
            points = path.stat().st_size // 20; point_count += points; label_field = "-"
            label_filename = labels.get(scan["token"]) if scan["is_key_frame"] else None
            if label_filename:
                label = payload_path(root, label_filename)
                if not label.is_file() or label.stat().st_size != points:
                    raise ValueError(f"Raw lidarseg uint8 label length differs from scan: {label}")
                label_field = str(label); labeled_count += 1
            elif scan["is_key_frame"] and not args.allow_unlabeled:
                raise ValueError(f"Missing raw lidarseg GT for keyframe: {name}: {scan['token']}")
            scan_field = str(path)
            if args.relative:
                scan_field = os.path.relpath(path, output.parent)
                if label_field != "-": label_field = os.path.relpath(Path(label_field), output.parent)
            entries.append([tsv_field(name), f"{index:06d}", tsv_field(scan_field), tsv_field(label_field)])
        scene_summary.append(dict(scene=name, calls=len(expanded), keyframes=len(chain), labeled_frames=labeled_count,
                                  points=point_count, first_timestamp_us=chain[0]["timestamp"], last_timestamp_us=chain[-1]["timestamp"]))
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(output.name + ".part")
    temporary.write_text("".join("\t".join(row) + "\n" for row in entries), encoding="utf-8")
    temporary.replace(output)
    print(json.dumps(dict(manifest=str(output), version=args.version, continuous=args.continuous,
                          scenes=scene_summary, calls=len(entries)), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
