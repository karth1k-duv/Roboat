# Buoy perception (Phase 2)

Status, 2026-12-05: the code and tests exist on the `buoy-detection` branch. Nothing is deployed, and none of it has run on the Jetson or on lake video yet. See [what is not covered yet](#not-covered-yet).

## What it does

The perception process finds colored buoys in the camera frames, measures how far away they are, and writes them to the boat map that the dashboard draws. It runs as its own process, `roboat-perception`. It only reads image files and writes one map file. It never imports server, serial, actuator or motor code, so a crash or a slow frame can't affect Pilot, STOP or motor output.

For each frame it:

1. Wraps the raw ZED frame in place (no decode), or decodes the JPEG (OAK preview, or a ZED exported with `--zed-export-encoding jpeg`).
2. Finds blobs of each color class in `config/buoy-colors.json` (HSV thresholds, then size, fill and shape filters). A ZED's left and right eyes are searched at the same time.
3. Ranges each blob. On a ZED side-by-side frame it matches the left and right eye and uses stereo disparity. A blob seen in only one eye uses its known height if the class has `height_m`, and is otherwise left unranged. On a mono image (the OAK preview) it uses the known height, or the water plane when `--deck-above-water-m` is set.
4. Moves each ranged buoy from the camera into the boat frame with the mount in `sensor-mounts.json`.
5. Merges detections of the same color within 0.75 m across cameras, then writes the map.

Unranged detections still have a bearing, but they are not drawn on the map.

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
- The startup log names the detector backend: `cuda` when OpenCV was built with CUDA and sees a GPU (color conversion, thresholds and morphology run there), otherwise `cpu`. Any CUDA error is logged once and the detector stays on the CPU.
- Both directories are in `/run`, so frames never wear the NVMe. `/run/roboat-frames` is removed whenever roboat-live stops.
- `--log PATH` also appends a `buoy_detections` record per frame, with its latency, for evidence.

To run it by hand on the Jetson, with the frames the server is already exporting:

```
python3 -m roboat.perception.live --frames /run/roboat-frames --output /tmp/boat-map.jsonl --once
```

To time each stage on synthetic VGA and HD720 frames (no cameras needed), run the bench. It prints the backend, milliseconds per stage, and the frames per second the raw path sustains:

```
python3 -m roboat.perception.bench --iterations 100
```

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
4. For range checks, add a CSV with rows `image,box_index,range_m`. `box_index` counts the boxes in that image's label file from 0, in file order.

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
| `range.p95_abs_rel_error` | 95th percentile of \|predicted − true\| / true | ≤ 0.10 from 2 to 15 m |
| `latency_s.p95` | Decode, detect and range time per frame | ≤ 0.1 s frame to map |
| `acceptance` | `true`/`false` for each target, `null` when there is no data | All `true` |

- Range and latency checks use the 95th percentile, not the mean.
- Range compares the optical depth with the labeled range, so buoys far off the camera axis add a small bias.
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

- Each ZED 2i has a factory calibration file, `SN<serial>.conf`. On a machine with the ZED SDK it is in the SDK settings folder (`/usr/local/zed/settings/` on Linux). Pass it with `--zed-calibration zed_front=/path/SN12345.conf` (live and replay). The section is chosen by eye width (2K, FHD, HD or VGA), and the baseline comes from `[STEREO]`.
- Without a file, the ZEDs use nominal 2.1 mm lens values (`--zed-lens 4mm` for the other lens): about 527 px focal length at HD and a 0.12 m baseline. These are spec values with no bench check, so expect range error until the real files are used.
- The OAK uses a nominal pinhole from `--oak-hfov-deg` (default 127°). Its real field of view still needs checking.
- Lens distortion is ignored, and ZED frames are not rectified. Expect more error toward the image edges.
- Check ranges against tape-measured distances from 2 to 15 m before trusting the map.

## Not covered yet

- **Zebra and black buoys and the case** can't be found by color. They need the learned detector planned for later in Phase 2.
- **Distortion and rectification** are ignored (see above).
- **Nothing is deployed.** The `roboat-perception` unit, the roboat-live drop-in change and the install script are files only. Deploying needs the owner's OK.
- **No field numbers yet.** The color, range and latency targets are unmeasured until there is recorded, labeled video. The HSV ranges are untuned.
- **Bench checks pending:** the bench and the live latency on the Jetson; Jetson CPU and memory-bandwidth load of exporting both ZEDs raw at full rate alongside the preview; whether the Jetson's OpenCV has CUDA (the GPU path has only been tested with a stand-in, not a real GPU); the OAK preview's real update rate (below about 2 Hz its frames will often be stale at the 0.5 s limit).
- **Laptop bench, 2026-12-05 (not the Jetson):** HD720 side by side, raw file to observations about 20 ms median (about 50 frames/s on one camera); both eyes at once about 17 ms against 27 ms one after the other; VGA about 6 ms. If the Jetson CPU can't keep up with 60 fps HD720, perception processes the newest frame each time and skips the rest; capture, preview and the export are unaffected.
- **Mounts are read at startup.** After saving new mounts in Pilot, restart `roboat-perception`.
