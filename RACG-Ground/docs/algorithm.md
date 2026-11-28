# Algorithm and implementation scope

RACG-Ground v0.1.0 provides a geometry-based ground segmentation baseline and an optional local-plane refinement. Refinement is enabled by default; the command line's `--baseline` option disables it.

## Baseline path

1. Filter points by the configured radial and height limits, retaining their original indices.
2. Collect low-height and dispersion statistics in a polar grid, then merge radial bins into adaptive cells.
3. Estimate cell confidence from vertical dispersion, upward extent, and lateral height differences. Smooth frame-level roughness and sparsity to adapt the confidence thresholds.
4. Build a robust ground-height path along each sector, using local seeds and lateral consistency.
5. Classify individual points with confidence gates and asymmetric height criteria.

The baseline is derived from the author's standalone C++ prototype. The paper describes the method, but not every implementation constant and engineering choice. This package does **not** claim an exact reproduction of every published equation or the paper's reported benchmark numbers.

## Optional local-plane refinement

The refinement uses only the current input point cloud:

- Partition XY into 1.5 m cells and retain a low-height observation per occupied cell.
- Gather observations in a 5-by-5 neighborhood. Fit a local height plane with a low-quantile initialization and up to four robust least-squares iterations.
- Reject unstable or overly steep fits. Keep the baseline decision where no valid plane is available.
- Use plane residuals to remove inconsistent ground predictions. Permit limited recovery of missed ground only when both the local plane and the baseline radial path support it.

The reference configuration keeps baseline ground within a plane residual of -0.45 to +0.35 m. Recovery requires a residual of -0.30 to +0.08 m and a height at most 0.15 m above the radial path. These are engineering choices in the enhanced implementation, not additional parameters claimed to have appeared in the paper.

Independent occupied-cell fitting and point correction can run in parallel. A converged inlier set permits early termination after the quantile-initialization step. Each local fit preserves a fixed accumulation order. The implementation uses a small numerical plane solver; changes in compiler or floating-point instructions can still affect boundary cases.

## State and sequence boundaries

Temporal state consists of smoothed roughness and sparsity statistics. It belongs to the segmenter instance. Reset that state at every independent sequence or scene boundary; each worker processing an independent sequence should own its own instance. The local point cloud is never formed by accumulating previous or future scans.

Supplying every fifth frame, only 2 Hz keyframes, or a continuous 20 Hz stream produces different state histories. Record the input schedule with reported results.

## Input and output conventions

Coordinates are meters in the sensor frame, with positive Z pointing up. Preserve the input order. The ground decision corresponds to each original input point; filtered-out points are classified as non-ground, rather than removed from primary all-point evaluation. The output clouds normally contain only prefiltered points. In the inherited empty-window case, `non_ground` contains the full input, `ground` is empty, and the full mask is zero.

The reference operating limits are a horizontal radius greater than 0.1 m and at most 60 m, and Z from -20 m to +1.5 m. These limits belong to the algorithm's preprocessing. A separate evaluation ROI must not be silently substituted for the primary evaluation protocol.

No semantic class, annotation, frame identity, or reference prediction is an input to the segmenter.
