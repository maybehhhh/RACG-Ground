# Command-line tools and data layouts

Build `racg_run_bin` and `racg_evaluate` with the default `RACG_BUILD_TOOLS=ON`. Each executable supports `--help`. Python tools require Python 3.8+; their normal explicit-sequence/scene workflows and CSV summarization use the standard library only.

## Dataset layout

SemanticKITTI example:

```text
data/semantic_kitti/
  sequences/
    08/
      velodyne/000000.bin
      labels/000000.label
```

nuScenes example:

```text
data/nuscenes/
  v1.0-trainval/
    scene.json
    sample.json
    sample_data.json
    sensor.json
    calibrated_sensor.json
    lidarseg.json
  samples/LIDAR_TOP/
  sweeps/LIDAR_TOP/
  lidarseg/v1.0-trainval/
```

These are layout examples, not bundled data. Keep raw single-scan files and original semantic annotations; do not substitute temporally aggregated clouds, remapped MOS labels, or completed voxel labels.

## Manifest generators

`tools/make_kitti_manifest.py` accepts `--root`, `--sequences`, `--output`, and optional `--relative`. It checks the known full sequence lengths and binary scan/label sizes. Use `--allow-partial` only for an explicitly reported contiguous prefix. `--allow-unlabeled` represents missing GT with `-`; it does not skip scans.

`tools/make_nuscenes_manifest.py` accepts `--root`, `--version`, `--output`, and either explicit `--scenes` or an official `--split`. It reads metadata and matches lidarseg through sample-data identity. `--continuous` includes all LiDAR sweeps between the first and last keyframes of each scene. Without that option, only keyframes are listed. The tool checks chronology, scene ownership, and input sizes; it does not aggregate scans or apply coordinate transforms.

The explicit scene-name mode does not require the SDK. Official split-name selection uses the optional installed `nuscenes-devkit`, for example:

```bash
python3 tools/make_nuscenes_manifest.py \
  --root data/nuscenes --version v1.0-trainval \
  --split val --continuous --relative \
  --output manifests/nuscenes_val_continuous.tsv
```

For a dataset version without GT, `--allow-unlabeled` permits unannotated keyframes. Such input can be segmented and timed, but cannot produce ground-truth precision or recall.

Generated TSV columns are `seq`, `frame`, `scan`, `label`, without a header. Paths written by `--relative` are relative to the output manifest directory. The evaluator also accepts an optional exact header `seq<TAB>frame<TAB>scan<TAB>label`. `--data-root DIR` overrides the base directory for relative scan/label paths; otherwise the manifest directory is the base. Use fixed-width frame IDs, keep each sequence contiguous, and list scans in chronological order.

## Single-frame output

`racg_run_bin --input scan.bin --output mask.bin --dataset semantic_kitti --threads 4` produces an original-order uint8 mask, with 1 for ground. Add `--baseline` to disable refinement. No GT is loaded. Using separate invocations starts a fresh state each time; this differs from keeping an instance alive over a sequence.

## Evaluation output

`racg_evaluate` requires `--manifest` and `--output-prefix`. Select `--dataset semantic_kitti` or `--dataset nuscenes`, set `--threads`, and optionally add `--baseline` or `--save-predictions`.

Each independent sequence starts with five reset warmup calls; the state is reset again before its first formally recorded frame. Every listed scan then updates the same instance state in order. GT is read only after segmentation, and only for rows whose label is not `-`.

| File suffix | Contents |
| --- | --- |
| `_frames.csv` | One row per processed scan, including unlabeled sweeps: identity, points, predicted ground count, read/core/API/scoring milliseconds. |
| `_confusion.csv` | Per-labeled-frame TP/FP/TN/FN/ignored counts for five named protocols. |
| `_class_counts.csv` | Counts and predicted-ground counts by raw semantic class, both all-point and reference ROI. |
| `_sequences.csv` | Per-sequence/per-protocol metrics, defined-frame counts, and core/API timing summaries. |
| `_predictions/` | Optional masks for every input scan, organized by sequence and frame. |

Undefined ratios are left blank in CSV rather than fabricated as 0% or 100%. Defined-frame counts make that visible in per-sequence means. All metrics are percentages; timing is milliseconds. Existing result files are refused, so select a new output prefix for each run.

## Summarize a completed run

```bash
python3 tools/summarize.py \
  --prefix outputs/sequence08 --dataset semantic_kitti
```

The default output is `outputs/sequence08_summary.json`; `--output` selects another path. The script reads the frame and confusion CSVs only. It checks identity, expected protocols, timing values, and point-count conservation; keeps per-frame means and pooled-point micro metrics separate; and summarizes core/API timing over all processed scans, including unlabeled sweeps. Undefined JSON metrics are `null`. Raw-class CSVs remain available for separate independent reconstruction audits.

The summarizer does not run the model, alter predictions, or choose the best-scoring protocol. Primary protocols and comparison conditions are fixed in [evaluation.md](evaluation.md).
