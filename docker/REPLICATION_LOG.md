---
venue: ICRA
year: 2025
repo: ZikangYuan__semi_elastic_lio
url: https://github.com/ZikangYuan/semi_elastic_lio
commit: 8d1c70b
paper: Semi-Elastic LiDAR-Inertial Odometry
languages: C++
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/fetch_data.py, docker/play.py, docker/run_demo.sh, docker/evaluate.py, docker/headless.launch
base_image: ros:melodic-ros-core-bionic
gpu_required: "no"
data: "downloaded 9.5 GB: NCLT 2013-01-10, UTBM 2019-01-31 and 2019-04-18 (bags without images), KAIST urban08 (authors' bag); all complete, with their ground truth"
demo: "default: utbm_3 only; the results below: the authors' node with their config for each dataset on four complete sequences of the paper, scored with the ATE of Table II"
run_command: docker build -t semielastic:demo . && python3 docker/fetch_data.py <data> && docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out semielastic:demo
result: success
result_detail: "ATE, runs / paper: NCLT 2013-01-10 0.91, 0.92 / 0.92 m; UTBM 2019-01-31 22.86, 22.86 / 18.58 m; UTBM 2019-04-18 10.91, 10.57 / 10.16 m; KAIST urban08 3.62, 3.64, 3.62 / 3.44 m; every run within the limit of 1.25 x paper; at least 99.8 % of the scans have a pose; 4 of 28 sequences run; Table III not reproduced as a table: only its elastic variant was tried, on two sequences, and it diverged on both, as in the paper"
fixes: "Ceres 1.14 from source and CMake 3.11.2 (Ubuntu 18.04 has 1.13 and 3.10); headless launch; a player that sends the data up to 3 times faster than real time and waits for the node (rosbag play works too); NCLT sweeps made in memory with the same values as the authors' slow converter; own evaluation script, as upstream has none"
image_size: 2.3 GB
build_minutes: 16
work_minutes: 198
date: "2026-12-24"
---

## Summary

Semi-Elastic-LIO is a LiDAR-inertial odometry node for ROS 1. For each sweep it optimises the state at the begin and at the end; a soft "logical constraint" ties the begin state to the end of the last sweep.

The node ran without changes to its code or configs on four complete sequences of the paper, from three of its four datasets. All four errors are within the limit of 1.25 times the paper that was fixed before the first run: 0.91 and 0.92 m on NCLT (paper 0.92), 3.62 to 3.64 m on KAIST urban08 (3.44), 10.57 and 10.91 m on UTBM 3 (10.16), and 22.86 m on UTBM 2 (18.58). The last one is the weakest, 23 % above the paper and just below its limit of 23.22 m.

Only 4 of the 28 sequences were run. Table III, which compares the method with a "traditional" and an "elastic" variant, was not reproduced as a table. The elastic variant can be selected in the config; on urban08 and utbm_3 it diverged, as the paper reports. We found no option for the traditional one. See Limitations.

On urban08 most of the error comes from the first seconds of driving: the estimate stands still while the car covers about 43 m. See the reviewer note.

## Repository

- `src/lioOptimization.cpp`: node, buffers, map, output of `pose.txt`. `src/optimize.cpp`: ICP with Ceres. `src/lidarFactor.cpp`, `src/imuFactor.cpp`: analytic factors, including the logical constraint. `src/initialization.cpp`: static or motion initialisation.
- `config/` has one file for each dataset (for KAIST, one for each sequence); `tools/nclt_to_rosbag.py` converts NCLT.
- No Docker files, evaluation script, tests or reference trajectories upstream. The README links ground truth for the datasets and one KAIST bag.

## Steps

1. **Target.** Table II, column "Ours" (the same values as "semi-elastic" in Table III): RMSE of the ATE. Sequences with a public, open download, together under 10 GB:

   | name | paper name | source | size | content |
   |---|---|---|---|---|
   | nclt_16 | nclt 16 | NCLT server, 2013-01-10 | 2.97 GB | raw LiDAR, IMU and ground truth, 1026 s |
   | utbm_2 | utbm 2 | UTBM server, 2019-01-31, without images | 1.63 GB | 9590 scans, 95989 IMU messages, 960 s |
   | utbm_3 | utbm 3 | UTBM server, 2019-04-18 (12:03 local time), without images | 1.14 GB | 7188 scans, 71937 IMU messages, 719 s |
   | urban08 | kaist 2 | authors' Google Drive, `kaist_1.bag` | 3.77 GB | 3051 scans, 30800 IMU messages, 308 s |

   The numbering of the authors' bag differs from the paper. `kaist_1.bag` lasts 5:07, the duration of urban 08 ("kaist 2") in Table I; urban 07 lasts 9:16. The sizes were compared with the servers, the counts come from the bag indexes, and `gzip -t` accepts the NCLT archive.
2. **Pass criterion, written before the first build and run.** For every sequence: poses for at least 97 % of the scans, and ATE at most 1.25 times the paper (nclt_16 1.15 m, utbm_2 23.22, utbm_3 12.70, urban08 4.30). ATE: RMSE of the position after a rigid alignment without scale. It was not changed.
3. **Evaluator.** `docker/evaluate.py` was written for this replication. It gives 0 for a rotated and shifted copy of the ground truth and the expected values for a known noise and a known scale error. On the poses of our runs it agrees with evo (see Result).
4. **Build.** Ubuntu 18.04 as in the README. `FetchContent` needs CMake 3.11, although `CMakeLists.txt` asks for 3.0.2; the README asks for Ceres 1.14 and apt has 1.13. Both are installed separately. The node compiles without changes.
5. **Player.** On our loaded machine the node needed up to about 175 ms for a scan, more than the 100 ms between scans. We first thought that it then loses scans, because its subscriber queue holds 20. That was wrong: see the reviewer note. `docker/play.py` sends the same messages in the same order as `rosbag play`, but waits while it is more than 1.5 s of data ahead of the last odometry. Every scan was processed, except the last five or six of each sequence, which wait in the buffers of the node for later messages.
6. **NCLT conversion.** `tools/nclt_to_rosbag.py` read 1.1 to 1.2 MB/s here, so the whole day would have taken over an hour. `play.py` computes the same messages with NumPy while it reads the archive. For the first 201 sweeps (4 852 596 points) and all 96 629 IMU messages, every value and time stamp that the node uses is identical to a bag made with the authors' tool. Ours has 18 more IMU messages (0.2 s) at the very end, and no IMU orientation, which the node does not use.
7. **Runs.** Run 1 was urban08 alone; run 2 was the four sequences in four containers. Between runs only the player changed (its queue size, then its reaction to a stalled node). Run 3 used the final image: one container started with the default command for all four sequences. At the load of that hour it would have passed the 60 minutes that this machine allows for a run, so it was stopped after the second sequence, and a second container did the other two in the same output folder. The evaluator of the image then scored all four. The default command has therefore not been seen to finish in one go here, only in two halves (49 and 29 minutes).
8. **Extra: weight of the logical constraint** (`BETA`, not in the criterion). See Limitations. The first run with the weight 1000000 hung, and the player then waited 60 s for each further message. Now it gives up after 120 s and the demo ends with FAIL (tested with the same weight).

**Time:** 198 minutes of work by the clock.

## Result

Run 3, output of the evaluator for the four sequences (the default command of this branch runs only utbm_3):

```
[demo] nclt_16: ATE 0.92 m, paper 0.92, limit 1.15: ok
[demo] nclt_16: 7769 poses for 7775 scans (99.9%), 7742 scored, largest gap 0.26 s; horizontal ATE 0.77 m
[demo] utbm_2: ATE 22.86 m, paper 18.58, limit 23.22: ok
[demo] utbm_2: 9582 poses for 9590 scans (99.9%), 3082 scored, largest gap 0.11 s; horizontal ATE 22.67 m
[demo] utbm_3: ATE 10.57 m, paper 10.16, limit 12.70: ok
[demo] utbm_3: 7180 poses for 7188 scans (99.9%), 2344 scored, largest gap 0.11 s; horizontal ATE 10.42 m
[demo] urban08: ATE 3.62 m, paper 3.44, limit 4.30: ok
[demo] urban08: 3044 poses for 3051 scans (99.8%), 2897 scored, largest gap 0.10 s; horizontal ATE 3.40 m
[demo] RESULT: PASS
```

| ATE (m) | paper, Table II | run 1 | run 2 | run 3 | limit |
|---|---|---|---|---|---|
| nclt_16 | 0.92 | - | 0.91 | 0.92 | 1.15 |
| utbm_2 | 18.58 | - | 22.86 | 22.86 | 23.22 |
| utbm_3 | 10.16 | - | 10.91 | 10.57 | 12.70 |
| urban08 (kaist 2) | 3.44 | 3.62 | 3.64 | 3.62 | 4.30 |

The same poses with other tools (run 2):

| ATE (m) | this evaluator | evo 1.38.3, `evo_ape tum -a` | evaluator of our SR-LIO replication |
|---|---|---|---|
| nclt_16 | 0.91 | 0.914 | 0.914 |
| utbm_2 | 22.86 | 22.854 | 22.799 |
| utbm_3 | 10.91 | 10.913 | 10.898 |
| urban08 | 3.64 | 3.637 | 3.637 |

Review: a separate script (poses interpolated against the ground truth) gives 22.80, 10.90 and 3.64 m on the same poses of utbm_2, utbm_3 and urban08. A fourth run of urban08 with the final image
gave 3.62 m again.

evo used a time tolerance of 0.05 s for UTBM, whose ground truth has only about 3 poses per second (with its default of 0.01 s it keeps 483 of 2346 poses of utbm_3 and gives 10.30), and 0.01 s for the others.

## How to reproduce

```
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/ZikangYuan__semi_elastic_lio.git
cd ZikangYuan__semi_elastic_lio
docker build -t semielastic:demo .
python3 docker/fetch_data.py <data>       # utbm_3, 1.1 GB, can be resumed
mkdir -p <out>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out semielastic:demo
```

`<data>` and `<out>` are absolute paths. This runs utbm_3 (about 12 minutes here) and ends with `RESULT: PASS`.

All four sequences, with the original criterion:

```
python3 docker/fetch_data.py <data> nclt_16 utbm_2 utbm_3 urban08       # 9.5 GB
docker run --rm --user "$(id -u):$(id -g)" -e SEQUENCES="nclt_16 utbm_2 utbm_3 urban08" \
  -v <data>:/data:ro -v <out>:/out semielastic:demo
```

They hold 50 minutes of data; the player goes up to 3 times faster when the computer allows it. On our loaded machine they took 78 minutes. `-e MOTION=CONTINUOUS` selects the elastic variant, which diverges on urban08 and utbm_3 (`RESULT: FAIL`).

## Limitations / notes

- 4 of the 28 sequences were run, one of them a short NCLT day. ULHK, the other NCLT days, the baselines of Table II and the other KAIST sequences were not.
- **Spread.** The runs are not always bit-identical, perhaps because of the threads of Ceres (not confirmed). Runs 1 and 3 of urban08 and both runs of utbm_2 gave the same poses to the last digit; the others differ by up to 0.34 m in ATE (utbm_3).
- **Table III was not reproduced as a table.** An earlier version of this log said that the repository has only the semi-elastic method. That was wrong. `motion_compensation: CONTINUOUS` puts the point-to-plane residuals on both the begin and the end state, together with the IMU and the logical constraint, which is the "elastic" formulation of the paper (Fig. 1b) and of the authors' reply in issue #3. With it, urban08 and utbm_3 diverged (reviewer note); the paper reports a failure on both. We found no option for "traditional", where the begin state is fixed.
- With the weights of the logical constraint set to 0 on urban08 the node still finished, with an ATE of 3.68 m (semi-elastic: 3.62 and 3.64). This is none of the variants of the paper: only the IMU factor then touches the begin state, and the solver starts it at the end of the last sweep.
- **Endless loop far from the origin.** The voxel index is a `short`, and `for (short kxx = kx - n; kxx < kx + n + 1; ++kxx)` in `searchNeighbors()` (`src/optimize.cpp`) never ends when `kx` is 32766 or 32767 (`n` = 1). With voxels of 1 m this needs a point more than 32.7 km from the start along one axis, so it does not concern the sequences of the paper; it only shows after a divergence. We saw the node hang with the weight 1000000 near y = 32 700 m, and twice with the elastic variant. A small program with the same loop confirms it (reviewer note); no debugger was attached to the node.
- **Run time.** Table IV (57 to 61 ms per sweep on these datasets, 34 on urban08, on an i7-12700) was not checked: our 4-core i7-7700T ran other jobs at the same time, with a load average of up to 45.
- `rosbag play` at the original rate, as in the README, was tested later on urban08, with the same poses (reviewer note).
- `launch/lio_kaist.launch` loads `urban07.yaml`; we used `urban08.yaml`. The two files are identical, so this makes no difference for the public bag. (urban09 to urban17 have another extrinsic calibration.)

## Reviewer note (2026-12-24)

Checked on a second computer, with a new build of the same commit (still the head of `main`) and at most 3 CPU cores:

- **Repeated here:** urban08 (3.64 m, horizontal 3.39 m) and utbm_3 (10.69 and 10.91 m, horizontal 10.58 and 10.74 m; the second run with the image of the pull request branch), all within the limit. The numbers of nclt_16 and utbm_2 come from the first computer only.
- **ATE.** A separate script gives 3.637 m and, for the first run of utbm_3, 10.679 m. evo 1.38.3 (`evo_ape tum -a`) gives 3.637 m on urban08. On the two runs of utbm_3 it gives 10.69 and 10.91 m with a time tolerance of 0.05 s, and 10.15 and 10.30 m (paper: 10.16) with its default of 0.01 s, which keeps about a fifth of the ground truth poses. The paper does not give the options.
- **urban08: the estimate stands still when the car starts.** Between 11 and 21 s after the start of the bag the wheel encoder counts about 43 m (6.9 m/s at 20 s; the ground truth, which starts at 15 s, agrees), but the estimate moves by about 0.1 m. From 22 s on the speeds agree. The error is 35 m at the first scored pose; without the first 5 s of ground truth the ATE is 1.64 m instead of 3.64 m. It is the same with the unchanged `lio_kaist.launch` and `rosbag play` at 1x. The static initialisation is over at about 3 s, long before. The paper reports 3.44 m, so the authors may have the same effect; not confirmed, and the cause is open. With the elastic variant the estimate does move with the car at this point, before it diverges.
- **Corrected: late scans are not lost.** After every sweep the node moves all waiting messages to a buffer without a limit (`ros::spinOnce()` in `main()`, `lidar_buffer`), so the queue of 20 only matters if one sweep takes longer than 2 s. With the README commands (`rosbag play` at 1x), on three cores and on one, and also at 3x on one core, where the node was about 1570 scans behind at the end, it processed the same 3046 of 3051 sweeps and wrote byte-identical poses.
- **Corrected: `urban07.yaml` and `urban08.yaml` are identical** (urban06 too), so the unchanged `lio_kaist.launch` is right for the public bag.
- **Corrected: the elastic variant is in the code.** With `motion_compensation: CONTINUOUS` urban08 left the track from about 21 s on and was over 30 km away after 2 minutes; utbm_3 diverged too. Both then ended in the endless loop. This agrees with the "x" of Table III. That this setting is the one used for the table is our reading. The key `icp_options/distance` alone has no effect (byte-identical poses), because `initialValue()` sets it from `motion_compensation`.
- **Endless loop: confirmed** with a program that has the same loop and types: it does not end for an index of 32766 or 32767, that is for coordinates from 32766 m on, and also below -32769 m, where the conversion to `short` wraps around.
- **Threads.** The configs ask Ceres for 16 threads. In a container limited to 3 cores the node processed less than one sweep per second until `OMP_WAIT_POLICY=passive` was set, as `docker/run_demo.sh` does. This comes from the CPU limit, not from the code.
- **Pull request.** Its default demo runs utbm_3 only, because that is the smallest download. This was chosen after the results were known. `SEQUENCES="nclt_16 utbm_2 utbm_3 urban08"` gives the original criterion.
