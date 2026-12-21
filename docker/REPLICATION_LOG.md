---
venue: RAL
year: 2022
repo: url-kaist__TRAVEL
url: https://github.com/url-kaist/TRAVEL
commit: 95dc2fb
paper: "TRAVEL: Traversable Ground and Above-Ground Object Segmentation Using Graph Representation of 3D LiDAR Scans"
languages: C++ (header-only, Eigen), Python (pybind11 bindings)
ros: none (repo has a ROS 2 Humble/Jazzy wrapper, not built here)
upstream_docker: Dockerfile broken (dockerfiles/base, ROS Noetic for the old ROS 1 'docker' branch; apt fails with snapshots.ros.org 403)
replication_files: Dockerfile, docker/run_demo.sh, docker/eval_rellis.py, docker/fetch_rellis.py
base_image: ubuntu:22.04
gpu_required: "no"
data: downloaded RELLIS-3D Ouster OS1-64 scans + point labels, 273 scans (every 50th frame of sequences 00000-00004, 683 MB) via HTTP range requests from Hugging Face; paper's SemanticKITTI (registration) and CARLA / rough-terrain data (unreleased) not used
demo: pytest smoke tests, C++ run_travel_kitti on one scan, then TGS + AOS on every labelled RELLIS-3D scan with ground precision / recall / F1 / accuracy (paper Table III statistics), a RANSAC baseline and timing
run_command: docker build -t osrr/url-kaist__travel:demo . && docker run --rm -v <data>/rellis_ds50:/data:ro osrr/url-kaist__travel:demo
result: partial
result_detail: "RELLIS-3D 273/273 scans segmented (deterministic over 2 runs): ground P 70.6 / R 89.2 / F1 75.4 / Acc 81.4 % (RANSAC baseline 69.1 / 76.3 / 69.6 / 78.0); pre-set criterion P,R >= 80 FAIL on precision; 84% of false-ground points (55-scan diagnosis) are RELLIS 'bush' (bush not scored: P 94.5 / R 89.2 / F1 91.4); TGS 50 ms mean (34 ms median) per scan with 3 CPUs; pytest 7 passed; no paper comparison possible (paper SemanticKITTI P 90.0 / R 96.7 / F1 93.1)"
fixes: no working upstream Docker - new ubuntu:22.04 Dockerfile building core, example, regression harness and travel_seg wheel; pybind11 pinned to v2.13.6 via FETCHCONTENT_SOURCE_DIR_PYBIND11 (upstream fetches GIT_TAG master); new RELLIS-3D range-request fetcher and evaluator (repo has no evaluation script); AOS set to Ouster OS1-64 geometry (64 x 2048, +-16.6 deg)
image_size: 619 MB
build_minutes: 2
work_minutes: 70
date: "2026-12-20"
---

## Summary

TRAVEL's header-only C++ core, its standalone CLI example, the regression harness and the Python bindings
(`travel_seg`) build from this checkout in a 619 MB `ubuntu:22.04` image in under two minutes. The default
`docker run` runs the repository's pytest smoke tests (7 passed), the C++ example on one scan, and then segments
every labelled scan of a RELLIS-3D subset (Ouster OS1-64, off-road, freely downloadable) with the repository's
KITTI-default ground parameters, scoring traversable-ground precision, recall, F1 and accuracy against the
RELLIS-3D point labels.

On 273 scans TRAVEL gives P 70.6 / R 89.2 / F1 75.4 %, above a single-plane RANSAC baseline (69.1 / 76.3 /
69.6) but below the pass criterion set before the first run (mean P and R at least 80 %), so the demo prints
`[demo] RESULT: FAIL`. 84 % of the false-ground points (in a 55-scan diagnosis) carry the RELLIS-3D label "bush" (low vegetation), which is
an ontology question as much as an algorithm one: with bush left out of scoring, P 94.5 / R 89.2 / F1 91.4. None
of the paper's datasets could be used (SemanticKITTI needs registration and was excluded by instruction; the CARLA
sample and the authors' rough-terrain dataset are not released), so no number can be compared with the paper.
Result: **partial**.

## Repository

- HEAD 95dc2fb (2026-05-19, "Update pip installation part"); a 2026 refactor of the 2022 code: `cpp/travel/`
  header-only core (`tgs.hpp` traversable ground segmentation on the tri-grid field, `aos.hpp` above-ground
  object segmentation on the range image), `cpp/examples/run_travel_kitti.cpp`, `cpp/tests/regression_kitti.cpp`
  (bit-compare against the committed `cpp/tests/data/kitti00_000000_gold.bin`), `python/` (pybind11 +
  scikit-build-core, published on PyPI as `travel-seg`), `ros/` (ROS 2 wrapper). The ROS 1 code is at tag `v0.1`.
- Default parameters (KITTI-tuned): `ros/config/kitti_params.yaml`, mirrored in `python/travel_seg/_config.py`.
- `dockerfiles/base` + `run.sh`: an upstream ROS Noetic Dockerfile from 2022 that clones the `docker` branch
  (last commit 6a7e93a, 2022-06-27) and runs `roslaunch travel run.launch`.
- No evaluation script for ground precision/recall, no bundled scans. The only released data is the `test-data-v1`
  release asset `kitti00_000000.bin` (one KITTI scan, the regression fixture).
- Paper (arXiv 2206.03190): evaluates on CARLA, SemanticKITTI (all sequences) and the authors' own rough-terrain
  dataset. The abstract says the dataset would be made public at the GitHub page; neither the README (current or
  `v0.1`) nor the releases link it.

## Steps

1. Read the paper (arXiv 2206.03190). Target: Table III, traversable ground segmentation,
   TRAVEL ("Proposed") on SemanticKITTI: P 90.0, R 96.7, F1 93.1 (σ 4.3), accuracy 93.9 (σ 3.7), T 19 ms; on CARLA
   96.6 / 97.2 / 96.7. Table IV (USE/OSE object metrics) needs instance labels.
2. Triage: classic geometric method, CPU only, no network. Data: SemanticKITTI needs registration and the
   instructions for this run exclude KITTI data, including the one-scan fixture; CARLA sample and rough-terrain
   data are unreleased. Chosen substitute: RELLIS-3D (Jiang et al., ICRA 2021), Ouster OS1-64 scans in
   SemanticKITTI format with per-point semantic labels (updated 2021-06-14), on Hugging Face without registration.
   Its 8-scan example archive (24 MB) has the old, sparse labels (scan 000000: 123 820 of 131 072 points void), so
   the 14 GB scan archive and the 174 MB label archive are read member by member with HTTP range requests
   (`remotezip`): every 50th frame of the five sequences, 273 scans, 683 MB (`docker/fetch_rellis.py`).
3. **Pass criterion, set before the first run:** all scans load and are segmented, and the mean ground precision
   and mean recall over scans are both at least 80 % (below the paper's SemanticKITTI 90.0 / 96.7 because the
   sensor, the terrain and the label ontology differ and the ground parameters are KITTI defaults). Ground truth
   "ground" = RELLIS-3D dirt, grass, water, asphalt, concrete, puddle, mud (1, 3, 6, 10, 23, 31, 33); void (0) not
   scored; only points with 1 m <= r <= 80 m (TRAVEL's range limits) are scored; (0,0,0) no-return points are
   dropped before segmenting. AOS gets the OS1-64 geometry (64 rings, 2048 columns, -16.6 to +16.6 deg), which
   describes the sensor; all ground (TGS) parameters stay at the repository defaults.
4. Upstream Docker: `docker build -f dockerfiles/base` (legacy builder with `--cpuset-cpus 0-2`, so catkin used
   3 jobs) fails at the first `apt-get update`:
   `E: Failed to fetch http://snapshots.ros.org/noetic/final/ubuntu/dists/focal/InRelease 403 Forbidden`.
   It also targets the old ROS 1 `docker` branch with a GUI launch, not this code, so it was left as is.
5. New `Dockerfile` (`ubuntu:22.04`, as in the upstream CI): apt Eigen/cmake/python; pybind11 cloned at v2.13.6
   and passed as `FETCHCONTENT_SOURCE_DIR_PYBIND11` (upstream `python/CMakeLists.txt` fetches `GIT_TAG master`);
   pip pins numpy 1.26.4, scikit-build-core 0.10.7, pytest 8.3.3, remotezip 0.12.3; core built with
   `-DTRAVEL_BUILD_EXAMPLES=ON -DTRAVEL_BUILD_TESTS=ON`, `cmake --build -j3`, `MAKEFLAGS=-j3`,
   `CMAKE_BUILD_PARALLEL_LEVEL=3`; wheel built with `pip install --no-build-isolation ./python`. Non-root user
   `travel`. Built first time without errors in 82 s (build log line `-- pybind11 v2.13.6` confirms the pin).
   All containers ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`.
6. `docker/eval_rellis.py`: per-scan P/R/F1/accuracy, mean and σ as in Table III, single-plane RANSAC baseline
   (100 iterations, 0.2 m), AOS cluster counts, timing; CSV to `$OUT_DIR`. `docker/run_demo.sh` wraps pytest, the
   C++ example (scan symlinked as `velodyne/000000.bin`, the layout `KittiLoader` expects), the optional KITTI
   regression (only if the fixture is mounted) and the evaluation, and prints one `[demo] RESULT:` line.
   pyflakes and bandit report nothing on `docker/*.py`.
7. Run 0 (default command, no mount: the demo fetched every 500th scan, 30 scans): P 74.0 / R 89.0 / F1 78.2,
   FAIL (run 0 log; that image predates the supplementary bush line).
8. Diagnosis on 55 scans of the subset: false-ground points by class: bush 615 597, tree 100 003, rubble 6 378,
   person 5 769, others < 1 200; missed ground: grass 166 706, concrete 1 795. A supplementary score with bush not
   scored was added to the evaluator (printed separately, not part of the criterion); the criterion was not changed.
9. Runs 1 and 2 on the 273-scan subset: identical accuracy numbers, FAIL.

## Result

Run 2 (excerpt of the console log):

```
[demo] step 1: pytest python/tests
7 passed in 0.49s
[demo] pytest: OK
[demo] step 2: C++ run_travel_kitti on one scan
[TGS] frame 0 in=131072 ground=42614 nonground=35914 time=0.009328s
[AOS] labeled points=20980
[demo] run_travel_kitti: OK (/data/00000/velodyne/000000.bin)
[demo] step 3: KITTI regression skipped (fixture not mounted at /fixtures/kitti00_000000.bin)
[demo] step 4: ground segmentation evaluation on /data
[demo] scans evaluated: 273 (failed to load: 0); sequences: 00000,00001,00002,00003,00004
[demo]            P mean   R mean   F1 mean (std)   Acc mean (std)   time ms
[demo] TRAVEL      70.6     89.2    75.4 (19.8)     81.4 (11.2)     TGS 77.8 + AOS 20.0
[demo] RANSAC      69.1     76.3    69.6 (25.2)     78.0 (14.0)
[demo] TRAVEL, bush not scored (supplementary): P 94.5  R 89.2  F1 91.4 (8.3)
[demo] AOS clusters per scan: mean 113.6
[demo] criterion: mean P >= 80.0 and mean R >= 80.0, all scans loaded
[demo] evaluation: FAIL (P 70.6, R 89.2, F1 75.4, 273 scans)
[demo] RESULT: FAIL (P 70.6, R 89.2, F1 75.4, 273 scans) (earlier steps ok: yes)
```

Run 1 gave the same accuracy line and `TGS 85.4 + AOS 20.2` ms.

Per sequence (from run 2's `per_scan.csv`, mean over scans):

| Sequence | Scans | P | R | F1 | P, bush not scored |
| --- | --- | --- | --- | --- | --- |
| 00000 | 57 | 66.5 | 84.3 | 71.0 | 81.4 |
| 00001 | 47 | 50.0 | 95.7 | 63.4 | 97.3 |
| 00002 | 83 | 62.9 | 88.8 | 69.5 | 98.0 |
| 00003 | 44 | 91.8 | 90.4 | 90.8 | 98.0 |
| 00004 | 42 | 91.9 | 88.5 | 90.0 | 98.8 |

Paper vs this run (not comparable: different data):

| | Data | P % | R % | F1 % (σ) | Acc % (σ) | TGS time |
| --- | --- | --- | --- | --- | --- | --- |
| Paper Table III, Proposed | SemanticKITTI, all sequences | 90.0 | 96.7 | 93.1 (4.3) | 93.9 (3.7) | 19 ms |
| Paper Table III, RANSAC [7] | SemanticKITTI | 82.7 | 94.0 | 87.2 (15.4) | 88.4 (13.0) | 83 ms |
| This run, TRAVEL (KITTI defaults) | RELLIS-3D, 273 scans | 70.6 | 89.2 | 75.4 (19.8) | 81.4 (11.2) | 50 ms mean, 34 ms median (C++ timer), 3 CPUs |
| This run, RANSAC baseline (own) | RELLIS-3D, 273 scans | 69.1 | 76.3 | 69.6 (25.2) | 78.0 (14.0) | - |

TGS C++ timer (`tgs_core_ms` in the CSV): mean 49.9 ms, median 34.4 ms; Python wall time incl. bindings 77.8 ms;
AOS 20.0 ms; 77 487 valid points per scan on average. The CLI example timed TGS on one scan at 9.3 ms.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/url-kaist__TRAVEL.git
cd url-kaist__TRAVEL
docker build --progress=plain -t osrr/url-kaist__travel:demo .
# quick: the container downloads every 500th RELLIS-3D scan (30 scans) itself
docker run --rm osrr/url-kaist__travel:demo
# full subset used in this log (273 scans, 683 MB; needs python3 + pip install remotezip)
python3 docker/fetch_rellis.py <data>/rellis_ds50 --stride 50
docker run --rm -v <data>/rellis_ds50:/data:ro osrr/url-kaist__travel:demo
```

Optional: `-e OUT_DIR=/out -v <out>:/out` keeps `per_scan.csv`; `-v <file>:/fixtures/kitti00_000000.bin:ro` (the
authors' `test-data-v1` release asset) adds the bit-identical KITTI regression test.

## Limitations / notes

- **No paper comparison.** None of the paper's three datasets was used: SemanticKITTI needs registration and was
  excluded by the instructions for this run; the CARLA sample and the rough-terrain dataset are not released.
  RELLIS-3D differs in sensor (Ouster OS1-64, ±16.6° vs HDL-64E), terrain (off-road) and ontology.
- **Criterion FAIL on precision.** The label "bush" accounts for 615 597 of the 730 347 (84 %) false-ground
  points in the 55-scan diagnosis. Whether low vegetation should count as traversable ground depends on the
  application; the paper's own definition for SemanticKITTI is not checked here. The bush-excluded score is
  supplementary and was added after the first FAIL; the criterion was not changed.
- Ground parameters were not tuned for the OS1-64; better numbers may be possible with tuning (not tried).
- AOS (object segmentation) ran on every scan (113.6 clusters per scan on average), but Table IV's USE/OSE need
  instance labels, which RELLIS-3D does not have (instance bits are 0), so the object step is not evaluated.
- The KITTI regression test (`regression_kitti` against the committed gold dump) is built and wired into the
  demo but was not run: its input is a KITTI scan.
- The ROS 2 wrapper (`ros/`) was not built; the upstream CI builds it on `ros:humble` / `ros:jazzy`.
- Timings come from a shared host with `--cpus=3`; the bimodal TGS times (about 30 ms vs about 100 ms wall)
  were not investigated.
- RELLIS-3D is published under CC BY-NC-SA 3.0; the scripts download it at run time, and it is not copied into
  the image or this repository.

## Reviewer note (2026-12-20)

Checked: the logs of runs 1 and 2 both show `7 passed` and `[demo] RESULT: FAIL (P 70.6, R 89.2, F1 75.4, 273 scans)`; the criterion (mean P and R at least 80 %) is in the log's step 3 and was not changed after the FAIL. The bush-excluded score is supplementary only.

The result stays `partial` (at best, given stand-in data): the code builds and runs on a public off-road dataset, but none of the paper's datasets was used (SemanticKITTI needs registration, the CARLA and rough-terrain sets were not released), so no paper number was compared; the pre-set criterion fails on precision with the KITTI default parameters; Table IV (AOS instance segmentation) was not evaluated. The authors' one-scan KITTI test fixture was deliberately not downloaded (KITTI rule).
