# Third-party notices

The MIT license in [LICENSE](LICENSE) covers this project's software and documentation. It does not relicense external dependencies, datasets, or the paper. Paper coauthorship is recorded in [CITATION.cff](CITATION.cff); it does not imply a copyright claim over each coauthor's software.

This source distribution does not bundle the following libraries, their binaries, or dataset contents. Install dependencies separately and retain their upstream notices when redistributing them.

| Component | Use | Upstream license / notice |
| --- | --- | --- |
| Point Cloud Library (PCL) | Point types and point cloud containers; `common` component | [PCL license](https://github.com/PointCloudLibrary/pcl/blob/pcl-1.14.0/LICENSE.txt), BSD 3-Clause |
| Eigen | Linear algebra types and operations, including headers used by PCL | [Eigen licensing](https://libeigen.gitlab.io/docs/TopicLicense.html), primarily MPL-2.0; consult the installed version's notices |
| OpenMP implementation | CPU parallel execution | Supplied by the compiler toolchain; runtime licensing depends on that toolchain. See, for example, [GCC runtime licensing](https://www.gnu.org/licenses/gcc-exception-3.1.html) or [LLVM OpenMP licensing](https://github.com/llvm/llvm-project/blob/main/openmp/LICENSE.TXT). |
| Python | Optional manifest generation and result reporting, using its standard library | [Python license](https://docs.python.org/3/license.html) |
| nuScenes devkit, optional | Official scene-split selection with `--split`; not needed with explicit `--scenes` | [Upstream license](https://github.com/nutonomy/nuscenes-devkit/blob/master/LICENSE) |

No nuScenes SDK code or SemanticKITTI SDK code is bundled. Dataset readers implement the documented binary layouts; evaluation conventions are described in [docs/evaluation.md](docs/evaluation.md).

## Datasets and publication

- Obtain KITTI and SemanticKITTI data from their providers. The [SemanticKITTI dataset page](https://www.semantic-kitti.org/dataset.html) specifies its separate data license and citation requirements, and links to the original KITTI benchmark.
- Obtain nuScenes and nuScenes-lidarseg from the [official dataset site](https://www.nuscenes.org/), subject to the provider's terms. Its files and annotations are not included here.
- The [RACG-Ground paper](https://doi.org/10.1109/LRA.2026.3723329) is cited by DOI. No publication PDF or original paper figures are redistributed in this package. Project-generated comparison figures and a demo preview are included; their separate attribution and reuse conditions are documented in [MEDIA_NOTICE.md](MEDIA_NOTICE.md).

The public reference result file contains aggregate numerical measurements only. It contains no point clouds, per-point labels, scene tokens, credentials, or machine-specific file paths.
