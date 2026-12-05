# Buoy perception (Phase 2)

Status, 2026-12-05: the code and tests exist on the `buoy-detection` branch. Nothing is deployed, and none of it has run on the Jetson or on lake video yet. See [what is not covered yet](#not-covered-yet).

## What it does

The perception process finds colored buoys in the camera frames, measures how far away they are, and writes them to the boat map that the dashboard draws. It runs as its own process, `roboat-perception`. It only reads image files and writes one map file. It never imports server, serial, actuator or motor code, so a crash or a slow frame can't affect Pilot, STOP or motor output.

For each frame it:

1. Wraps the raw ZED frame in place (no decode), or decodes the JPEG (OAK preview, or a ZED exported with `--zed-export-encoding jpeg`).
2. Finds blobs of each color class in `config/buoy-colors.json` (HSV thresholds, then size, fill and shape filters). A ZED's left and right eyes are searched at the same time, on two worker threads per ZED.
3. Ranges each blob. On a ZED side-by-side frame it rectifies the blob centers of both eyes, matches them, and triangulates from the rectified disparity (see [Calibration](#calibration)). A blob seen in only one eye uses its known height if the class has `height_m`, and is otherwise left unranged. On a mono image (the OAK preview) it uses the known height, or the water plane when `--deck-above-water-m` is set.
4. Moves each ranged buoy from the camera into the boat frame with the mount in `sensor-mounts.json`.
5. Merges detections of the same color within 0.75 m across cameras, then writes the map.

Unranged detections still have a bearing, but they are not drawn on the map.

Each detection carries two distances. `depth_m` is the optical depth: the distance along the camera's axis. `range_m` is the straight-line distance from the lens (the left lens on a ZED) to the buoy, along the line of sight. They differ off axis: at 40° off axis, `range_m` is about 31 % longer than `depth_m`. Each detection also has `range_source`: `stereo` (calibrated stereo), `stereo_uncalibrated` (stereo without a calibration file or without OpenCV), `size`, or `water`.

In the boat map, `starboard_m`, `ahead_m`, `bearing_deg` and `range_m` are measured from the boat origin (the top-deck center) in the horizontal plane. The map's `range_m` is the horizontal distance from that origin to the buoy, so it is not the camera's `range_m`.

## How frames flow

```
roboat-live (server.py)
  ZED capture → --zed-frame-dir: every captured side-by-side frame, raw BGR (bgr24)
      → /run/roboat-frames/zed_front.rbf, zed_rear.rbf   (atomic replace, tmpfs)
roboat-perception (python -m roboat.perception.live)
  one thread per camera polls its .rbf file (or the OAK preview JPEG, capture time = file mtime)
      → wrap or decode, detect (both eyes at once), range, transform, fuse
      → /run/roboat-perception/boat-map.jsonl   (one boat_map record, rewritten after every frame)
roboat-live --map-observations reads that file → the dashboard boat map
```

- The export in `server.py` runs on its own single worker thread. It offers every captured frame and writes it raw, with no JPEG encode. While a write is still running, new frames are skipped and counted, so the newest frame always wins. Export failures are counted and never touch the preview or capture loop. Without `--zed-frame-dir`, the server behaves exactly as before.
- `--zed-export-fps 0` (default) exports every captured frame; 1 to 120 caps the rate. `--zed-export-encoding raw` (default) writes BGR pixels; `jpeg` writes a quality 90 JPEG, about a tenth of the size, for a slow disk or a remote reader.
- An `.rbf` file is `RBF1`, a 4-byte header length, a JSON header (camera, sequence, capture_seconds, width, height, layout, mode, source, encoding) and the payload ([`roboat/perception/frames.py`](../roboat/perception/frames.py)). `encoding` is `bgr24` (exactly width × height × 3 bytes of BGR rows) or `jpeg`, which is also the meaning when the field is absent. A raw HD720 side-by-side frame is 5.5 MB; the limit is 32 MiB.
- Each camera has its own thread. It checks its file every `--poll-s` (default 0.001 s) and processes a new frame at once, then rewrites the snapshot straight away. A frame is used once, and only while it is newer than `--max-age-s` (default 0.5 s). If one frame fails, that camera drops out of the map until its next good frame; the other cameras and threads carry on.
- A heartbeat at `--rate-hz` (default 10) rewrites the snapshot whenever no frame has. With no fresh camera, the snapshot is invalid with no objects, and the map shows it as stale or unavailable. SIGTERM stops the threads and exits cleanly.
- Each ZED has its own pool of two worker threads, kept for the life of the process. The left eye is detected on the camera's thread while the right eye runs on the pool. OpenCV releases the GIL, so the two eyes really run at once, and the results are the same as one after the other. Ranging then uses that camera's stereo rectifier (calibrated or fallback, see [Calibration](#calibration)).
- The startup log names the detector backend: `cuda` when OpenCV was built with CUDA and sees a GPU (color conversion, thresholds and morphology run there), otherwise `cpu`. Any CUDA error is logged once and the detector stays on the CPU for the rest of the run. The CUDA path has only been tested with a stand-in built on CPU OpenCV, never on a real GPU.
- Both directories are in `/run`, so frames never wear the NVMe. `/run/roboat-frames` is removed whenever roboat-live stops.
- `--log PATH` also appends a `buoy_detections` record per frame, with its latency, for evidence.

To run it by hand on the Jetson, with the frames the server is already exporting:

```
python3 -m roboat.perception.live --frames /run/roboat-frames --output /tmp/boat-map.jsonl --once
```

To time each stage on synthetic VGA and HD720 frames (no cameras needed), run the bench. It prints the backend, the median and 95th percentile milliseconds per stage, and the frames per second the raw path sustains on one camera. It uses the same rectifier as the live process; with no calibration file that is the pinhole fallback, so its ranges show as `stereo_uncalibrated`. It writes only a temporary frame file (in `/dev/shm` when it exists) and never touches hardware. `--resolution vga|hd720|all`, `--json` and `--dir` are also available.

```
python3 -m roboat.perception.bench --iterations 100
```

Laptop result, 2026-12-05 (Windows, 20 cores, OpenCV 5.1.0, CPU backend, 50 iterations; not the Jetson):

| Stage, median ms | VGA (1344×376) | HD720 (2560×720) |
| --- | --- | --- |
| Export: raw write | 1.2 | 2.5 |
| Export: JPEG encode and write | 1.8 | 4.4 |
| Read raw and wrap | 0.3 | 1.2 |
| Read JPEG and decode | 1.5 | 5.2 |
| Detect both eyes, one after the other | 5.2 | 22.7 |
| Detect both eyes at once | 3.4 | 17.1 |
| Raw file to observations | 4.0 (252 frames/s) | 19.9 (50 frames/s) |
| JPEG file to observations | 5.6 | 25.5 |

If the `--mounts` file does not exist yet (nobody has saved mounts in Pilot), it uses `config/sensor-mounts.json`, as the server does.

## Record a dataset

The recorder saves each new exported frame: JPEG frames unchanged, raw frames as lossless PNG. It only reads files, so it can run while Pilot is in use. It needs roboat-live running with `--zed-frame-dir`.

```
python3 -m roboat.perception.record --frames /run/roboat-frames --out ~/recordings/2026-12-lake-1 --duration-s 300
python3 -m roboat.perception.record --frames /run/roboat-frames --out ~/recordings/pool-front --camera zed_front --fps 5
```

- Frames are saved as `<out>/<camera>/<sequence>.png` (raw export) or `.jpg` (JPEG export), with one `camera_frame` record per frame in `<out>/index.jsonl`.
- `--fps` is how often it polls (default 5). It saves at most one frame per camera per poll and skips repeats.
- It stops after `--duration-s` or on Ctrl-C, and prints the counts.
- Write down the conditions for each run (sun, overcast, glare, waves, distance to each buoy). Measure buoy distances with a tape or the GPS where you can, for range checks.

## Label

1. Export the left-eye images, named so the label files match:
   ```
   python3 -m roboat.perception.replay ~/recordings/2026-12-lake-1 --export-left ~/labeling/lake-1
   ```
   Images are written as PNG, named `<camera>_<sequence>.png` for a recording and by their own stem for an image folder.
2. Label them in any tool that exports YOLO format, such as CVAT or Label Studio. Use one YOLO `.txt` per image with the same stem. An empty file means the image has no buoys. Images with no label file are timed but not scored.
3. Use the class order of `config/buoy-colors.json`: 0 red, 1 orange, 2 yellow, 3 green, 4 blue, 5 purple. If your tool uses another order, pass `--names FILE` with one class name per line.
4. For range checks, add a CSV with rows `image,box_index,range_m`. `box_index` counts the boxes in that image's label file from 0, in file order. `range_m` is the straight-line distance in meters from the camera's lens to the buoy's center: for a ZED, its left eye's lens (on your left when you stand behind the camera, looking where it looks); for the OAK, its color lens. Don't measure from the boat or the camera body. A tape to the near face of the buoy reads short by the buoy's radius, so add half its diameter. Replay compares this with the predicted `range_m`, which is the same quantity, so buoys far off the camera axis are scored correctly.

Keep some runs out of tuning entirely and use them only for the final held-out score.

## Replay and read the metrics

```
python3 -m roboat.perception.replay ~/recordings/2026-12-lake-1 --labels ~/labeling/lake-1-labels --ranges ranges.csv --output lake-1-metrics.json --annotate ~/review/lake-1
```

A folder of plain images is treated as mono unless you pass `--stereo`. `--camera` sets the mount for a folder (default `zed_front`). `--annotate` writes images with the boxes drawn, which is the fastest way to see what went wrong. Replay never touches live hardware.

The output is JSON from [`roboat/perception/metrics.py`](../roboat/perception/metrics.py):

| Field | Meaning | Phase 2 target |
| --- | --- | --- |
| `detection.precision`, `detection.recall` | Boxes matched at IoU ≥ 0.5, ignoring color | No false buoys on open water |
| `per_class` | Precision and recall for each color | — |
| `color_accuracy` | Share of matched boxes with the right color | ≥ 0.98 on held-out runs |
| `range.p95_abs_rel_error` | 95th percentile of \|predicted − true\| / true, comparing straight-line `range_m` with the CSV's `range_m` | ≤ 0.10 from 2 to 15 m |
| `latency_s.p95` | Decode, detect and range time per frame | ≤ 0.1 s frame to map |
| `acceptance` | `true`/`false` for each target, `null` when there is no data | All `true` |

- Range and latency checks use the 95th percentile, not the mean.
- Range compares the predicted straight-line `range_m` with the labeled `range_m`, never the optical depth, which would read 23 % short at 40° off axis. Ranges from every source are pooled. Use a calibration file, so that ZED ranges are `stereo` and not `stereo_uncalibrated`, before you trust the score.
- Replay latency is measured on the machine running replay. Only a run on the Jetson counts toward the 0.1 s target. The live `--log` records each frame's processing time and its age (capture to processing).

## Tune `config/buoy-colors.json`

The HSV ranges are untuned starting values (OpenCV hue 0–179, saturation and value 0–255). Tune them on recorded video, then score on held-out runs.

| Key | Effect |
| --- | --- |
| `classes[].hsv` | One or more `[[h, s, v], [h, s, v]]` low/high ranges. Red wraps around hue 0, so it has two. |
| `classes[].height_m` | Real buoy height. Set it only after measuring the buoy; it enables size ranging for that color. |
| `min_area_px` | Smallest blob kept. Raise it to drop speckle, lower it for distant buoys. |
| `min_fill` | Blob area over its bounding box. Raise it to drop ragged reflections. |
| `aspect_range` | Allowed height/width ratio. |
| `max_area_fraction` | Largest blob as a share of the image. |
| `ignore_above_fraction` | Ignore this top share of the image (sky, shore). |
| `morph_kernel_px` | Open/close kernel that cleans the mask. |
| `max_per_class` | Highest-scoring blobs kept per color in each image. |

Bump `version` when you change the values, and record the replay result that justified the change. The loader rejects unknown keys and bad values with a clear message.

## Calibration

Stereo ranging needs the factory calibration. At buoy ranges the true disparity is only a few pixels (about 6 px at 10 m with the 2.1 mm lens at HD). Each eye's own principal point, its lens distortion, and the small rotation between the eyes each move a blob by pixels. Raw `u_left − u_right` can turn 10 m into 6 m or 27 m.

- **With a calibration file and OpenCV** (ranges marked `stereo`): each ZED 2i has a factory calibration file, `SN<serial>.conf`. On a machine with the ZED SDK, it is in the SDK settings folder (`/usr/local/zed/settings/` on Linux). Pass it with `--zed-calibration zed_front=/path/SN12345.conf`, for both live and replay. The file's section is chosen by eye width (2K, FHD, HD or VGA). Perception reads both eyes (`LEFT_CAM_<res>` and `RIGHT_CAM_<res>`: fx, fy, cx, cy, k1, k2, p1, p2, k3) and `[STEREO]` (Baseline, TY and TZ in millimeters; RX, CV and RZ in radians). It runs `cv2.stereoRectify` once per camera and eye size. Each frame, it rectifies only the blob centers (`cv2.undistortPoints`), not whole images, so the cost per frame is negligible. Rows of a matched pair must agree within max(2 px, 0.5 % of the height) after rectification. The 3D point is rebuilt in the rectified left frame and rotated back into the left camera frame. Bearings of buoys seen in only one eye also use the undistorted left ray. The file's conventions follow Stereolabs' own code, which is cited in `load_zed_stereo_conf`: R = Rodrigues(RX, CV, RZ) and T = (−Baseline, TY, TZ), with X_right = R·X_left + T.
- **Without a file, or without OpenCV** (ranges marked `stereo_uncalibrated`): a pinhole fallback subtracts each eye's own principal point and uses its own focal length, but it ignores distortion and the rotation between the eyes. Without a file, both eyes use nominal 2.1 mm lens values (`--zed-lens 4mm` for the other lens): about 527 px focal length at HD and a 0.12 m baseline. These are spec values with no bench check. Expect large errors beyond a few meters (a 5 m buoy can read 26 m). These ranges go to the detection log only and are never drawn on the boat map, so the map shows no stereo-ranged ZED buoys until `--zed-calibration` is passed. Don't use them for scoring.
- The OAK uses a nominal pinhole from `--oak-hfov-deg` (default 127°), and its lens distortion is ignored. Its real field of view still needs checking.
- The calibrated rectifier is built on the first frame from each camera at each eye size, which takes about 10 ms once. Later frames reuse it.
- Stereolabs' tools disagree on one key name: `zed-opencv-calibration` writes `TY`/`TZ`, and `zed-open-capture` reads `ty_<res>`/`tz_<res>`. The loader accepts both. The effect is under a millimeter against the 120 mm baseline, but check which name a real factory file uses.
- On the Jetson, `cv2.undistortPointsIter` is used when the OpenCV build has it, and `cv2.undistortPoints` otherwise. Which one the Jetson's build has is not yet checked.
- **Bench checks pending:** these need a real `SN*.conf` and a recording. Check that the rectified rows of a matched buoy agree to within about 1 px; that catches gross errors only. Rows can't reveal a wrongly read rotation, because the main term (CV) is a yaw that changes disparity, not rows: the inverse reading still matches but roughly halves every range. So the acceptance check for the calibration convention is tape-measured distances at two or more ranges from 2 to 15 m, including buoys well off the axis. Do it before you trust the map.

## Not covered yet

- **Zebra and black buoys and the case** can't be found by color. They need the learned detector planned for later in Phase 2.
- **Calibrated stereo is verified only on synthetic data.** The rectification has been tested with points projected through a realistic calibration, but not yet with a real `SN*.conf` on lake video (see [Calibration](#calibration)).
- **Nothing is deployed.** The `roboat-perception` unit, the roboat-live drop-in change and the install script are files only. Deploying needs the owner's OK.
- **No field numbers yet.** The color, range and latency targets are unmeasured until there is recorded, labeled video. The HSV ranges are untuned.
- **Bench checks pending:** the bench and the live latency on the Jetson; Jetson CPU and memory-bandwidth load of exporting both ZEDs raw at full rate alongside the preview; whether the Jetson's OpenCV has CUDA (the GPU path has only been tested with a stand-in, not a real GPU); the OAK preview's real update rate (below about 2 Hz its frames will often be stale at the 0.5 s limit).
- **Laptop bench only.** See the table under [How frames flow](#how-frames-flow): HD720 raw file to observations is about 20 ms median (about 50 frames/s on one camera). The Jetson's cores are likely slower. If the Jetson CPU can't keep up with 60 fps HD720, perception processes the newest frame each time and skips the rest, so the detection rate falls below the camera rate. Capture, the preview and the export are unaffected.
- **Thread count is untuned.** OpenCV's own thread pool (20 threads on the laptop) plus two worker threads for each ZED may oversubscribe the Jetson's cores. `cv2.setNumThreads` is left at its default; tune it on the Jetson with the bench if needed.
- **The recorder is not full rate.** It polls (`--fps`, default 5) and saves raw frames as PNG, about 36 ms per HD720 frame.
- **Range scoring pools sources.** `metrics.summarize` scores `stereo`, `stereo_uncalibrated`, `size` and `water` ranges together. Score only runs with a calibration file.
- **Mounts are read at startup.** After saving new mounts in Pilot, restart `roboat-perception`.
