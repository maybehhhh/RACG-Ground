# Evaluation protocols and reference measurements

## Scope of the numbers

The measurements below were made with a frozen research prototype **before** the v0.1.0 library/API refactor. They document the tested algorithm configuration and input streams. They are not new timings of this refactored release; benchmark the release on your own machine before making a deployment claim.

The source configuration was held fixed for the complete-sequence tests. It included the optional local-plane refinement. SemanticKITTI and nuScenes used the same inference constants; dataset-specific labels were used only for scoring.

Hardware: **Intel Core Ultra 7 270K Plus**, **4 OpenMP threads**. The reference build used g++ 13.3, PCL 1.14.0, Eigen 3.4, C++17, `-O3`, `-march=native`, and `-ffp-contract=off`, without fast-math. These were desktop measurements, not an isolated real-time operating system benchmark.

## Inputs and labels

| Dataset | Input | Ground raw IDs | Primary ignored raw IDs |
| --- | --- | --- | --- |
| SemanticKITTI | Little-endian float32, N-by-4 XYZI | 40, 44, 48, 49, 60, 72 | 0, 1, 52, 99 |
| nuScenes | Little-endian float32, N-by-5; use XYZI and discard the fifth ring field | 24, 25, 26, 27 | 0 |

SemanticKITTI labels are uint32; use the lower 16 bits as the semantic ID and discard the upper instance bits. nuScenes-lidarseg labels are uint8, one label per point. Match nuScenes annotations by `lidarseg.sample_data_token`, not by guessing a filename correspondence. The official raw names for IDs 24–27 are driveable surface, other flat, sidewalk, and terrain.

Primary scoring covers all original points with valid GT, including points outside the algorithm's preprocessing window. Those excluded from inference remain non-ground predictions. A 60 m / height-window scoring protocol is only a separately named sensitivity analysis.

These are declared binary ground-versus-non-ground protocols. They are not official multiclass SemanticKITTI or nuScenes leaderboard scores, even where an output protocol is named `official_valid`.

For an optional nuScenes 16-class-challenge sensitivity analysis, ignore raw IDs **0, 1, 5, 7, 8, 10, 11, 13, 19, 20, 29, 31**. Raw 30 is vegetation and remains valid; raw 29 is static.other and is ignored. This sensitivity analysis is separate from the primary ground-versus-non-ground protocol.

## Complete input streams tested

**SemanticKITTI:** full sequences 01, 04, 07, and 08, with 1101, 271, 1101, and 4071 frames respectively. All **6544 frames / 783,090,066 points** were processed in sequence order. Some every-fifth-frame samples from these same scenes had previously been used for development. These complete streams test temporal continuity and additional frames; they are not entirely independent held-out environments.

**nuScenes:** all **150 official validation scenes**, with **6019 annotated keyframes / 208,978,400 annotated-frame points**. Within each scene's first-to-last keyframe time boundary, **58,501 scans / 2,031,236,224 points** were processed, including **52,482 unannotated sweeps**. EMA state was updated on every scan, while accuracy was scored only on annotated keyframes. There was no cross-scene state, future-point aggregation, coordinate rotation, height shift, or intensity normalization.

All metadata-listed scans in those nuScenes intervals were available. The metadata itself has timing variation: median adjacent interval 49.788 ms, maximum 149.857 ms, with 220 intervals over 75 ms. This is a complete metadata-defined stream, not a claim of a perfectly uniform 20 Hz capture clock.

## Aggregate results

Precision, recall, and F1 below are computed **per annotated frame, then averaged equally over frames**. The listed F1 is the mean of per-frame F1, not F1 recomputed from the mean precision and recall. Micro metrics pooled over points are recorded separately in [reference_results.json](reference_results.json).

| Reference stream | Annotated frames | Precision % | Recall % | F1 % | Full segmentation mean ms | P95 ms | Maximum ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| SemanticKITTI 01/04/07/08 | 6544 | 93.0769 | 95.7268 | 94.2946 | 6.2675 | 8.9753 | 14.5958 |
| nuScenes validation, continuous state updates | 6019 | 94.0948 | 95.7920 | 94.8343 | 1.8000 | 2.5266 | 12.2179 |

The complete-call timer includes preprocessing, polar statistics, confidence gates, radial filtering, all local-plane fitting/filtering/recovery, and construction of the two output point clouds in the tested prototype. It excludes disk I/O, GT loading, scoring, original-index recovery, prediction hashing, and CSV writing. nuScenes timing uses **all 58,501 calls**, not only the 6019 annotated calls. P95 values in the public aggregate are linearly interpolated percentiles.

The observed maxima were below the tested streams' nominal 100 ms / 50 ms scan budgets. This does not establish a hard real-time guarantee or end-to-end sensor-to-result latency. The nuScenes and SemanticKITTI scans also contain substantially different point counts, so their throughput ratio is not an algorithmic speedup comparison.

## Interpretation and audit

These tests do not establish a universal precision/recall threshold. In particular, recall was below 96% on both complete-stream aggregates. Conditions such as steep terrain, sparse distant ground, occlusion, sensor placement, and the input frame schedule can change performance.

The nuScenes validation set includes Boston and three Singapore locations. Night/rain description keywords were used only for reporting fixed groups, not for selecting favorable scenes. In this set, the 15 night-keyword scenes coincide with the Hollandvillage group, so the difference cannot be attributed to lighting alone. Absence of a keyword does not prove daytime or dry weather.

The development evaluation checked sequence identities, scan/label sizes, time ordering, per-frame count conservation, and per-class reconstruction of all scoring protocols. Sample saved masks were independently checked against raw labels and prediction hashes. An early auxiliary 16-class ignore-list error was corrected from per-class counts; its original record was retained, and primary scores, predictions, and timings did not change.

## Reproduce responsibly

1. Download datasets from their official providers under their own terms. No data is included in this package.
2. Keep each scene contiguous and chronological. Reset instance state at scene boundaries.
3. For nuScenes continuous evaluation, include unlabeled sweeps in the input schedule and mark them unscored. Report keyframe-only evaluation as a different state-history condition.
4. Freeze parameters before evaluating new sequences. Record the baseline/refinement mode, compiler, thread count, hardware, input format, frame schedule, ground IDs, ignored IDs, and scoring domain.
5. Report complete-call and end-to-end timing separately. Re-measure the refactored release rather than reusing the prototype's timing as its own.

Format references: [SemanticKITTI](https://www.semantic-kitti.org/dataset.html), [nuScenes point loader](https://github.com/nutonomy/nuscenes-devkit/blob/master/python-sdk/nuscenes/utils/data_classes.py#L224), [nuScenes metadata schema](https://github.com/nutonomy/nuscenes-devkit/blob/master/docs/schema_nuscenes.md), [nuScenes raw label mapping](https://www.nuscenes.org/tutorials/nuscenes_lidarseg_panoptic_tutorial.html), and [official fine-to-coarse class mapping](https://github.com/nutonomy/nuscenes-devkit/blob/master/python-sdk/nuscenes/eval/lidarseg/utils.py#L140).
