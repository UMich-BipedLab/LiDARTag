---
venue: RAL
year: 2021
repo: UMich-BipedLab__LiDARTag
url: https://github.com/UMich-BipedLab/LiDARTag
commit: 906c78d
paper: "LiDARTag: A Real-Time Fiducial Tag System for Point Clouds"
languages: C++, MATLAB
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/synth_tag_eval.py, docker/eval_logs.py, docker/fetch_cartographer.sh, docker/launch/synth_headless.launch, docker/launch/cartographer_headless.launch
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: downloaded Google Cartographer Deutsches Museum bag b3-2016-04-05-15-51-36 (253 MB, public); synthetic VLP-32C scans of a tag; the authors' LiDARTag bags and mocap data are gone (all Google Drive links 404)
demo: synthetic positive control (1.22 m diamond tag, simulated VLP-32C, Table I distances, face-on and 45 deg) plus false-positive test on both VLP-16 lasers of a Cartographer bag with the authors' cartographer.launch; prints [demo] RESULT
run_command: docker build -t osrr/umich-bipedlab__lidartag:demo . && docker/fetch_cartographer.sh <data> && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=21 -v <data>:/data:ro osrr/umich-bipedlab__lidartag:demo
result: partial
result_detail: "Authors' tag bags/mocap unavailable (Drive 404), so Table I not reproducible. Cartographer bag (Table V/III): 0 false positives in 559+560 accumulated scans; rejected clusters/scan (horizontal laser) 62.62 min return, 1.41 plane outliers, 0.66 boundary points vs Table III 65.76/1.90/0.35. Synthetic VLP-32C control: tag found in 68/140 scans, 66 correct ID, rotation error median 0.39 deg (paper 0.34-0.44), translation median 64 mm (paper 0.5-6.9 mm), 4.2 ms/scan median; 2 identical runs"
fixes: ROS apt source snapshots.ros.org 403 -> packages.ros.org with current key; NLopt 2.7.0 from source (Ubuntu 18.04 libnlopt-dev has no NLoptConfig.cmake); upstream cartographer.launch lacks coa_tunable/tagsize_tunable so the node silently falls back to hard-coded 32-beam defaults on /velodyne_points - added in a wrapper launch; outputs_path overridden (upstream points to non-existent matlab/paper_data dirs); poses read from the node's tag_size*pose.txt logs because the LiDARTagPose topic is never filled (_tagToRobot call commented out)
image_size: 2.68 GB
build_minutes: 6
work_minutes: 105
date: "2026-12-20"
---

## Summary

LiDARTag builds on ROS Melodic in Docker (CPU only, `--cpus=3`, 3 build jobs) and
runs headless. The paper's own data (quantitative bags with motion-capture
ground truth for Table I, the qualitative bags, and `paper_data` for
`genTable.m`) is no longer downloadable: every Google Drive folder linked in
the README, in issue #13 and in the sister calibration repositories returns
HTTP 404 (issue #23 reports the same). The Table I pose and decoding numbers
therefore cannot be checked against the authors' data.

What could be run:

1. **False-positive test, paper Table V and Table III** (public data the paper
   used): one 30.5 s Google Cartographer Deutsches Museum 3D bag
   (b3-2016-04-05-15-51-36, two VLP-16 lasers) with the authors'
   `cartographer.launch` parameters (80-message accumulation, ring estimation).
   0 detections in 559 + 560 processed accumulated scans (run 1; 559 + 559 in run 2)
   (paper: 0 in about 350 thousand scans from 3 longer bags). The per-step
   rejection counts match Table III's Cartographer row closely.
2. **Synthetic positive control** (my own, not in the paper), so that the 0 FP
   result is not just a detector that never fires: simulated 32-beam ULTRA
   Puck scans of a 1.22 m tag16h6 tag mounted as a diamond, at the Table I
   distances, face-on and turned by 45°, with 1 cm Gaussian range noise. The
   tag was detected in 68/140 scans, 66 of them with the correct ID. Rotation
   error was in the paper's range. Translation error was about 10x the
   paper's, from a systematic offset of about 6 cm along the tag's vertical
   axis. Per-scan time was 4.2 ms median, 6.1 ms mean (about 164 Hz; paper
   102-115 Hz).

The result is **partial**: the headline Table I experiment could not be run
because the authors' data is gone. The positive control is synthetic, and its
translation error is far from the paper's.

## Repository

- C++ ROS 1 catkin package `lidartag` (about 10.5 k lines in `src/`), with the
  `LiDARTag_msgs` dependency in a separate repository (pinned to `ea8488d879`,
  2020-04-01).
- Function dictionaries for the RKHS decoder in `lib/0..3` (tag sizes 0.61,
  0.81, 1.22 and 0.16 m; tag16h6 IDs 0-8).
- MATLAB in `matlab/` (table generation from `paper_data`, dictionary
  building). It was not needed, and the data it reads is unavailable.
- No Dockerfile upstream. The README targets ROS Melodic / Ubuntu 18.04.

## Steps

1. Read the paper (bundled `LiDARTag.pdf`). Targets:
   Table I (pose and ID accuracy against mocap, 1.22 m tag at 2-14 m), Table II
   (timing, 102-115 Hz on i7-9750H), Table III (rejections per step), and
   Table V (0 false positives on Cartographer and H3D).
2. Data search: the README folders `16bJx…`, `1k-p3q2…`, `1rWCRs…`, `19w13u…`,
   the issue #13 replacement `1_4_JP1s…`, the `release_v1` branch folder
   `1MwA2d…`, and the four Drive folders of `extrinsic_lidar_camera_calibration`
   and `automatic_lidar_camera_calibration` all return 404 (curl and gdown).
   The `ROS2` branch and the tier4 fork link the same dead folders, and a web
   search found no mirror. Honda H3D requires a request or licence. The
   Cartographer bucket is public: 3 of the 5 `backpack_3d/with_intensities`
   bags I tried are 403. Of the two that are available,
   `b3-2016-04-05-15-51-36.bag` is 253 MB, so that one was used.
3. **Pass criteria.** Cartographer: 0 detections, as in Table V; this was fixed
   from the paper before the bag run. Synthetic control: tag detected in ≥ 25%
   of scans, and ≥ 90% of the detections with the correct ID. **Disclosure:**
   this threshold was chosen after the exploratory synthetic runs below (σ =
   5 mm gave 55.7% detection, σ = 10 mm gave 48.6%). It only shows that the
   detector fires and decodes, and is not a paper number.
4. Build (`ros:melodic-perception-bionic`):
   - `apt-get update` failed with `snapshots.ros.org … 403 Forbidden`. Fix:
     remove the image's ROS lists, use `packages.ros.org` and the current
     `ros.key` (dearmored).
   - `CMake Error at LiDARTag/CMakeLists.txt:26 (find_package)`: NLopt.
     Ubuntu 18.04's libnlopt-dev 2.4.2 has no CMake config. Fix: NLopt
     v2.7.0 from source (old-style cmake, since CMake 3.10 lacks `-S/-B`).
   - catkin build with `MAKEFLAGS=-j3 catkin_make -j3` then succeeded in
     about 60 s. Upstream `-march=native` was kept, so the binary is tied to
     the build CPU.
5. First synthetic runs:
   - The node published nothing on `LiDARTagPose`. The topic is under the
     private namespace, and its filling function `_tagToRobot()` is commented
     out (`lidartag.cc:1949`, `:2013`), so it is always empty.
   - Switched to `/LiDARTag/lidar_tag/LiDARTagDetectionArray` (one per scan,
     used to keep publisher and detector in step). Pose and ID come from the
     node's own `tag_size1.220000pose.txt`.
   - Axis-aligned square tag: all clusters were rejected at "minimum return".
     The left and right edges of a square never link (the linkage τ is
     0.2157 m). The paper (Sec. III) advises against square orientation, so
     the tag was rolled 45° into a diamond, and clusters then reached pose
     estimation.
   - Decoded ID was 2 for pattern 0 until the pattern was mirrored (the
     template's normal faces the sensor). With the mirror, ID 0 was decoded
     correctly.
   - With zero range noise the node logged an improper rotation matrix
     (det = -1) for every scan. With noise it logged proper rotations. The
     evaluator flags det < 0 as `improper` (none occurred in the final runs).
6. Cartographer runs: the node printed `Subscribe to /velodyne_points` and
   `Use 32-beam LiDAR` despite the launch file. `cartographer.launch` lacks
   `coa_tunable` and `tagsize_tunable`, so `_getParameters()` fails its
   all-or-nothing check and silently uses hard-coded defaults
   (`lidartag.cc:611-615`, "use hard-coded parameters"). Fix: the wrapper
   launch adds both, with the values from `LiDARTag_master.launch`. The node
   then estimated 16 rings (`Estimate Ring List Size: 16`, vertical laser 15)
   and processed the bag.
7. Final runs: two complete runs of the default container command, 184 s
   each.

## Result

Run 1 (run 2 is identical apart from timing: same synthetic seed, and 559/559
vs 559/560 processed scans):

```
[synth]  yaw  dist  frames  detected  correct_id  trans_err_mm(mean)  rot_err_deg(mean)
[synth]    0  2.15     10         0           0                  -                  -
[synth]    0  4.29     10         6           6              66.29              0.117
[synth]    0  5.90     10         3           3              76.59              0.152
[synth]    0  7.97     10         3           3              75.27              0.439
[synth]    0 10.12     10         7           7              72.94              0.903
[synth]    0 12.14     10         2           2              53.13              1.677
[synth]    0 13.87     10         5           5              46.20              0.465
[synth]   45  2.15     10         2           0             135.34              0.566
[synth]   45  4.29     10         5           5              79.23              0.237
[synth]   45  5.90     10         5           5              70.74              0.473
[synth]   45  7.97     10         7           7              64.09              0.654
[synth]   45 10.12     10         7           7              57.00              1.005
[synth]   45 12.14     10         6           6              40.79              0.661
[synth]   45 13.87     10        10          10              44.21              0.898
[synth] total scans 140, detected 68 (48.6%), correct ID 66, extra detections 0
[synth] translation error mm: mean 62.59 median 63.96; rotation error deg: mean 0.627 median 0.387
[synth] node time per scan (timing_all.txt, 140 scans): mean 6.06 ms (165.1 Hz), median 4.16 ms
[fp] horizontal_laser_3d: processed scans 559, ..., PoI/scan 755.4, clusters/scan 64.7, remaining clusters (detections) 0, logged poses 0, time/scan mean 1.03 ms median 1.01 ms
[fp] horizontal_laser_3d: rejected clusters per scan (cf. paper Table III): min return 62.62, max return 0.00, plane fitting 0.00, plane outliers 1.41, boundary points 0.66, ..., pose optimization 0.00, decoding failure 0.00
[fp] vertical_laser_3d: processed scans 560, ..., PoI/scan 327.3, clusters/scan 37.9, remaining clusters (detections) 0, logged poses 0, time/scan mean 0.76 ms median 0.73 ms
[fp] vertical_laser_3d: rejected clusters per scan (cf. paper Table III): min return 37.04, ..., plane outliers 0.46, boundary points 0.46, ...
[demo] RESULT: PASS (synthetic: 68/140 detected, 66 correct ID; Cartographer: horizontal_laser_3d: 0 FP; vertical_laser_3d: 0 FP;)
```

Paper vs this replication:

| Quantity | Paper | Here | Source |
| --- | --- | --- | --- |
| False positives, Cartographer | 0 in ~350 k scans, 3 bags (Table V) | 0 in 559 + 560 accumulated scans (run 1), 1 bag, 2 runs | the run logs, `[fp]` lines |
| Rejections/scan, Cartographer: min return / max return / plane fitting / boundary / pose / decoding | 65.76 / 0 / 1.90 / 0.35 / 0 / 0 (Table III) | horizontal 62.62 / 0 / 1.41 (plane outliers) / 0.66 / 0 / 0 | the run log |
| Wrong-ID ratio | 0.20 % face-on, 0.28 % at 45° (Table I, real data) | 2/68 detections (both at 2.15 m, 45°), synthetic | synth.csv |
| Translation error, median | 2.81 mm face-on, 0.52 mm at 45° (Table I) | 64 mm (synthetic, systematic ~6 cm offset along the tag's vertical axis) | the run log |
| Rotation error, median | 0.44° face-on, 0.34° at 45° (Table I) | 0.39° (synthetic) | the run log |
| Detection rate | not reported per scan (Table I lists 35-137 scans per pose) | 48.6% of synthetic scans (0% at 2.15 m face-on) | the run log |
| Time per scan | 8.7-9.8 ms, 102-115 Hz on i7-9750H (Table II, ~52 k points) | 4.2 ms median / 6.1 ms mean on synthetic 53 k-point scans, 3 CPUs | timing_all.txt |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/UMich-BipedLab__LiDARTag.git
cd UMich-BipedLab__LiDARTag
docker build -t osrr/umich-bipedlab__lidartag:demo .
docker/fetch_cartographer.sh <data>          # 253 MB public bag
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=21 \
  -v <data>:/data:ro osrr/umich-bipedlab__lidartag:demo
```

Add `-e LIDARTAG_OUT=/out -v <out>:/out` to keep the node's logs (`synth/`,
`horizontal_laser_3d/`, `vertical_laser_3d/`: stats.txt, timing_all.txt,
pose files, synth.csv). Use `-e RANGE_SIGMA=0.005` for the 5 mm noise variant.

## Limitations / notes

- **Table I was not reproduced**: the authors' bags and mocap data are 404 on
  Google Drive, and no mirror was found. Honda H3D (the other part of Table V)
  needs a request or licence and was not used.
- The Cartographer test used 1 bag of 30.5 s at 0.5x playback. Each processed
  "scan" is an 80-message accumulation, as in the authors' launch file. The
  first scans are consumed by the node's LiDAR analysis step and are not
  evaluated. About 16 of the ~575 accumulations per laser are missing in total;
  are they dropped by the 50-message subscriber queue? Not checked. The
  "pc size" column of stats.txt only counts the last accumulated message, so
  it is not reported as points per scan.
- The synthetic scene is my own: ray-cast VLP-32C elevation table, 0.2°
  azimuth, ground plane, wall at 30 m, a floating board, intensities 180/10,
  and Gaussian range noise 1 cm (5 mm variant: 78/140 detected, 71 correct ID,
  translation 61.6 mm median).
- The tag frame convention of the node is not documented. The rotation error
  is therefore the smallest geodesic angle over the 24 axis relabellings,
  which cannot detect a frame that is consistently relabelled. ID decoding
  covers the in-plane 90° ambiguity.
- Is the ~6 cm translation offset caused by the sparse upper rings of the
  ULTRA Puck letting the L1 box cost slide the template, a sensor height or
  geometry the authors avoided, or an artefact of my simulator? Not
  determined. In the paper the LiDAR was on a Cassie robot, with unknown tag
  height.
- At 2.15 m face-on the diamond's top vertex is above the top beam (15°),
  which violates the paper's "topmost beam above 3/4 of the tag" rule, so
  0 detections there is expected.
- With zero noise the node logs an improper "rotation" (det = -1). This is
  worth reporting upstream.
- The upstream `cartographer.launch` silently falls back to hard-coded
  defaults (missing `coa_tunable`/`tagsize_tunable`). Anyone running it as is
  gets a 32-beam detector listening on `/velodyne_points`. This is worth
  reporting upstream.
- The CPU-only path is the only path: no GPU code.

## Reviewer note (2026-12-20)
Checked the run log.

- **Cartographer bag:** 0 detections (false positives) on both lasers, from 559 and 560 accumulated scans. Rejections per scan for horizontal_laser_3d were min return 62.62, plane outliers 1.41 and boundary points 0.66. Table III of the paper gives 65.76, 1.90 and 0.35. The 1.41 figure is the "plane outliers" column, not "plane fitting" (0.00).
- **Synthetic positive control:** 68/140 detected, 66 with the correct ID. Median rotation error is 0.39°. Median translation error is 64 mm, about 10x the paper's.
- **Why partial:**
  - The paper's tag bags and mocap ground truth are gone (Drive 404), so Table I was not reproduced.
  - The synthetic scene and its pass thresholds are our own, and those thresholds were set after exploratory runs (disclosed).
  - Only the 0-false-positive check comes from the paper.
- **Finding:** upstream cartographer.launch lacks coa_tunable/tagsize_tunable.
