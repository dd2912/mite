<p align="center">
  <img src="assets/mite-logo.png" alt="MITE" width="300">
</p>

<p align="center">
  <a href="https://github.com/dd2912/mite/stargazers"><img src="https://img.shields.io/github/stars/dd2912/mite?style=flat&amp;logo=github&amp;color=0969da" alt="GitHub stars"></a>
  <a href="https://github.com/dd2912/mite/forks"><img src="https://img.shields.io/github/forks/dd2912/mite?style=flat&amp;logo=github&amp;color=0969da" alt="GitHub forks"></a>
  <a href="assets/clones.json"><img src="https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fraw.githubusercontent.com%2Fdd2912%2Fmite%2Fmain%2Fassets%2Fclones.json&amp;query=%24.total&amp;label=clones&amp;color=0969da&amp;logo=git&amp;logoColor=white" alt="Recorded Git clones"></a>
  <a href="https://github.com/dd2912/mite/releases"><img src="https://img.shields.io/github/downloads/dd2912/mite/total?style=flat&amp;logo=github&amp;color=0969da" alt="Release asset downloads"></a>
  <a href="https://arxiv.org/abs/2612.25667"><img src="https://img.shields.io/badge/arXiv-2612.25667-b31b1b?logo=arxiv&amp;logoColor=white" alt="arXiv 2612.25667"></a>
  <a href="LICENSE"><img src="https://img.shields.io/github/license/dd2912/mite?color=2da44e" alt="Clear BSD License"></a>
</p>

<p align="center">
  <strong>Feature tracking for event cameras, driven by mutual information.</strong><br>
  C++17 &nbsp;·&nbsp; OpenCV &nbsp;·&nbsp; CPU execution &nbsp;·&nbsp; Native and Docker workflows
</p>

<p align="center">
  <a href="#quick-start">Quick start</a> &nbsp;·&nbsp;
  <a href="#run-with-docker">Docker</a> &nbsp;·&nbsp;
  <a href="#interactive-viewer">Viewer</a> &nbsp;·&nbsp;
  <a href="#use-your-own-recording">Your data</a> &nbsp;·&nbsp;
  <a href="#troubleshooting">Troubleshooting</a> &nbsp;·&nbsp;
  <a href="#citation">Citation</a>
</p>

MITE follows image features through a recorded event stream and estimates their pixel positions and in-plane rotations. Start with a reference image and a set of points, then process events in timestamp order.

- **Explore a recording:** click a feature in the interactive viewer and watch it move through the event stream.
- **Process recordings without a display:** track up to 16 features with the command-line runner.
- **Keep the results:** export timestamped tracks, or record the viewer as MP4 or AVI.
- **Use the C++ library:** integrate the tracker into an existing OpenCV application.

The included `shapes` example is ready to run. No GPU, camera connection, or camera SDK is required.

## Quick start

Clone the repository or download and extract the [MITE v1.0.0 source ZIP](https://github.com/dd2912/mite/releases/download/v1.0.0/mite-v1.0.0.zip). Run the following commands from the project root. Choose a [native build](#1-install-native-dependencies) for the interactive viewer, or [Docker](#run-with-docker) to run the command-line demo without installing a compiler or OpenCV on your host.

### 1. Install native dependencies

You need a C++17 compiler, CMake 3.20 or newer, and OpenCV 4 development files. The runner uses `core`, `imgproc`, and `imgcodecs`; the viewer also needs `highgui`, `videoio`, and a desktop display.

**Ubuntu 24.04 / Debian** ([OpenCV package](https://packages.ubuntu.com/noble/libopencv-dev)):

```sh
sudo apt-get update
sudo apt-get install -y build-essential cmake libopencv-dev
```

**Fedora** ([OpenCV package](https://packages.fedoraproject.org/pkgs/opencv/opencv-devel/)):

```sh
sudo dnf install -y gcc-c++ cmake opencv-devel
```

<details>
<summary>macOS with Homebrew</summary>

Install the Xcode Command Line Tools if you do not already have a C++ compiler, then install CMake and [OpenCV 4](https://formulae.brew.sh/formula/opencv@4):

```sh
xcode-select --install
brew install cmake opencv@4
```

When configuring the build, point CMake to the Homebrew OpenCV installation:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DOpenCV_DIR="$(brew --prefix opencv@4)/lib/cmake/opencv4"
```

Skip `xcode-select --install` if the tools are already installed. The Homebrew configuration command replaces the first command in the next step.

</details>

### 2. Build

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
```

This creates `build/mite_runner`, `build/mite_benchmark` and, when the GUI modules are available, `build/mite_viewer`. The provided `./compile.sh` is a shortcut for a Release build on Linux.

For a server or a machine without GUI support, configure with:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMITE_BUILD_VIEWER=OFF
cmake --build build --parallel 4
```

### 3. Run the included example

```sh
./build/mite_runner examples/shapes/events.txt \
  examples/shapes/seed_00000164.png output/native-demo examples/shapes/points.txt
```

The runner reads the recording, tracks the supplied point, and saves `output/native-demo/tracks.txt`. Inspect the first rows:

```sh
head -n 5 output/native-demo/tracks.txt
```

The first row is the initial point at the recording's first timestamp:

```text
0 7.298862000 143 45 0
```

Use a fresh output path for each run, such as `output/native-demo-2`. Existing track files are preserved.

To select a feature yourself, open the viewer and click a point in the seed image:

```sh
./build/mite_viewer examples/shapes
```

### Benchmark one track

From the repository root, run the Release build on the included `shapes` recording.

```sh
./build/mite_benchmark
```

For another recording, use `./build/mite_benchmark EVENTS.txt REFERENCE.png POINTS.txt` with exactly one `x y` pair in the points file. The entire event stream must fit in memory.

The benchmark preloads the events and feeds them to one track in order without playback delays. `T_p` measures wall time spent in the event loop, excluding file I/O, parsing, tracker construction and printing. `T_w` is the last input timestamp minus the first, using the original nanosecond timestamps. A ratio `T_w / T_p` of 100 means the tracker processed 100 seconds of recording per second of elapsed time.

## Run with Docker

Install [Docker Engine or Docker Desktop](https://docs.docker.com/engine/install/), start it, and check that `docker info` succeeds. Use Linux containers on Docker Desktop.

The [Dockerfile](Dockerfile) builds both executables in a separate build stage and packages the runtime libraries and included example. A local compiler, OpenCV installation, GPU, and display are unnecessary for the command-line workflow below. The first build downloads Ubuntu packages and needs an internet connection.

### Build the image

```sh
docker build -t mite:local .
docker run --rm mite:local --help
```

### Run the included example

**Linux / macOS shell:**

```sh
mkdir -p output
docker run --rm \
  --user "$(id -u):$(id -g)" \
  --mount "type=bind,source=$(pwd)/output,target=/output" \
  mite:local \
  /opt/mite/examples/shapes/events.txt \
  /opt/mite/examples/shapes/seed_00000164.png \
  /output/docker-demo /opt/mite/examples/shapes/points.txt
```

The [bind mount](https://docs.docker.com/engine/storage/bind-mounts/) puts results in `output/docker-demo/tracks.txt` on your host. Passing your user and group IDs keeps Linux output files owned by your user. The image otherwise defaults to an unprivileged numeric user.

On SELinux-enforcing hosts, including many Fedora installations, replace the `--mount` line with a labeled volume:

```sh
  --volume "$(pwd)/output:/output:Z" \
```

<details>
<summary>Windows PowerShell</summary>

Run this after building the image, using Docker Desktop with Linux containers:

```powershell
New-Item -ItemType Directory -Force output | Out-Null
docker run --rm `
  --mount "type=bind,source=$((Get-Location).Path)\output,target=/output" `
  mite:local `
  /opt/mite/examples/shapes/events.txt `
  /opt/mite/examples/shapes/seed_00000164.png `
  /output/docker-demo /opt/mite/examples/shapes/points.txt
```

</details>

### Run your own recording

Place `events.txt`, `reference.png`, and optionally `points.txt` in a local `data` directory:

```sh
mkdir -p output
docker run --rm \
  --user "$(id -u):$(id -g)" \
  --mount "type=bind,source=$(pwd)/data,target=/data,readonly" \
  --mount "type=bind,source=$(pwd)/output,target=/output" \
  mite:local /data/events.txt /data/reference.png /output/my-recording /data/points.txt
```

Omit `/data/points.txt` to select corners automatically. Container input paths start at `/data`; output paths start at `/output`. Use a new output subdirectory for each recording. On SELinux hosts, use `--volume "$(pwd)/data:/data:ro,Z"` and `--volume "$(pwd)/output:/output:Z"` instead of the two mounts.

The Docker examples run without a GUI. The image also contains `mite_viewer`, accessible with `--entrypoint mite_viewer`, but opening its window requires host display forwarding. Use the native build for the click-to-select workflow; these Docker commands do not configure desktop access.

## Interactive viewer

```text
mite_viewer INPUT_DIR [OUTPUT_DIR] [--speed FACTOR] [--record FILE.mp4]
```

Click once on the seed image to start tracking that point. The viewer displays signed event counts in successive 10 ms windows, with a crosshair at the tracked position and an outline showing the estimated rotation.

![MITE viewer showing positive and negative events, a tracked star, and its rotation outline](assets/viewer-preview.png)

*A viewer frame generated from the included `shapes` recording.*

| Action | Control |
|---|---|
| Choose the initial point | Left mouse click |
| Restart and choose another point | `R` |
| Toggle fullscreen | `F` |
| Quit or stop early | `Esc` or `Q`; closing the window also quits when OpenCV reports window visibility |
| Enlarge the display | Resize or maximize the window |

Playback defaults to **0.5x speed**. Pass `--speed 1` for original event timing. Processing can slow playback further; display speed does not change event timestamps or the tracker's event sequence.

Save track updates and a video of the viewer:

```sh
./build/mite_viewer examples/shapes output/viewer-demo \
  --speed 1 --record videos/viewer-demo.mp4
```

- `OUTPUT_DIR` enables `tracks.txt` export. Without it, no track file is written.
- `--record` enables video export independently of track saving. `.mp4` uses MPEG-4; `.avi` uses Motion JPEG. Encoding support depends on your OpenCV build.
- Video starts after point selection and ends at the recording's end, restart, or quit. It captures the full viewer canvas at 60 fps using actual presentation timing.
- The last frame stays visible until you restart or quit. Stopping early saves the tracking work completed so far.
- Restarted runs use `run_002`, `run_003`, and so on for tracks, and `_run_002`, `_run_003` for videos, skipping existing paths. Existing results are preserved.

## Use your own recording

The command-line runner accepts explicit file paths:

```text
mite_runner EVENTS.txt REFERENCE.png OUTPUT_DIR [POINTS.txt]
```

```sh
./build/mite_runner data/events.txt data/reference.png output/my-recording data/points.txt
```

Omit the points file to detect up to 16 separated corners automatically. Automatic selection requires an image at least 51 × 51 pixels and suitable image features. Supplied points are used in file order, with track IDs starting at zero.

### Event stream

`events.txt` contains one event per line:

```text
# timestamp_seconds x y polarity
0.000000000 120 90 1
0.000100000 121 90 0
0.000200000 122 91 -1
```

| Field | Requirement |
|---|---|
| Timestamp | Nonnegative decimal seconds, at most nine decimal places, in nondecreasing order |
| `x`, `y` | Integer pixel coordinates inside the reference image |
| Polarity | `1` for positive; `0` or `-1` for negative |

Blank lines and `#` comments are supported in the event file. Invalid rows report the input filename and line number. Events stream from disk rather than loading the whole recording into memory.

### Reference image and initial points

The reference image must represent the scene **at the start of the event file**, using the same pixel coordinates and sensor resolution. It is loaded as 8-bit grayscale. The command-line runner always starts at the first event.

An optional `points.txt` contains one integer `x y` pair per line, with 1–16 points:

```text
143 45
```

Blank lines are allowed in the points file; comments and additional columns are not. Point centers must lie inside the image. Tracking patches may cross the image border, where edge pixels are replicated.

### Viewer directory layout

The viewer takes a directory containing `events.txt` and one seed image:

```text
my-recording/
├── events.txt
└── reference.png
```

Supported image extensions are `.png`, `.jpg`, `.jpeg`, `.bmp`, `.pgm`, `.ppm`, `.tif`, and `.tiff`.

If there are multiple images, or the seed image is in a subdirectory, add an `images.txt` file with exactly one timestamp/path row:

```text
7.298862000 images/reference.png
```

The path is relative to the input directory. This selects the viewer's reference image and its timestamp; events before that image time are skipped. Without `images.txt`, the first event establishes the seed time.

## Track output

When track export is enabled, both executables write a headerless `tracks.txt` with five space-separated fields:

```text
track_id timestamp_seconds x y rotation_degrees
```

Example from the included recording:

```text
0 7.298862000 143 45 0
0 7.325587000 143 45 0
0 7.325970001 143 44 0
0 7.328080000 143 44 -1
```

Positions are in sensor pixels and rotations are in degrees. Output timestamps retain the event file's nanosecond precision and are written with nine decimal places. The file records the initial state, buffer initialization, and accepted pose updates. It is an update stream, so it does not contain one row for every event or display frame. Repeated timestamps can occur.

## C++ integration

Public headers are in [`include/mite`](include/mite). The CMake library target is `mite`.

```cpp
#include <mite/MiteTracker.hpp>

mite::MiteTracker tracker(reference_image, cv::Point(143, 45));
mite::Event event{144, 45, 100, 1}; // x, y, timestamp in microseconds, polarity

if (tracker.addEvent(event) & 1)
{
    const auto &state = tracker.state();
    // Use state.position, state.timestamp, and state.rotation_degrees.
}
```

For multiple features, pass a `std::vector<cv::Point>` to the constructor. `addEvent()` returns a bit mask identifying tracks whose buffers initialized or whose poses changed. Each track needs 191 locally admitted events to initialize its buffer.

Library events use integer **microseconds**, while text input/output uses decimal **seconds**. Direct callers must supply in-bounds coordinates, normalized polarity `-1` or `+1`, and nonnegative, nondecreasing timestamps. `EventReader` performs validation and conversion for text recordings; `MiteTracker::addEvent()` assumes its input is already valid.

<details>
<summary>Tracking model</summary>

MITE uses a fixed 51 × 51 reference patch with circular radius-25 support, 64 gradient labels, and three event states per pixel. Pose candidates cover neighboring one-pixel translations and ±1° rotations. Mutual-information scores are updated as events enter and leave each track's 191-event FIFO. An accepted move must improve the score by more than `max(1e-6, abs(current_score) * 0.02)`.

After a translation, candidates whose absolute pose is unchanged retain their histograms and FIFO state. Only newly introduced poses are rebuilt. Rotation changes rebuild all candidates because their gradient labels change.

</details>

## Troubleshooting

| Symptom | What to check |
|---|---|
| CMake cannot find OpenCV | Install development files, or set `-DOpenCV_DIR=/path/to/lib/cmake/opencv4` to the directory containing `OpenCVConfig.cmake`. |
| `mite_viewer` was not built | OpenCV must provide both `highgui` and `videoio`. Reconfigure with `-DMITE_BUILD_VIEWER=ON` after installing them. |
| The viewer cannot open a window | Run it in a local desktop session. The Docker quick start uses the command-line runner and needs no display. |
| The viewer prints the click prompt and immediately exits | Rebuild with the latest viewer fix. Some OpenCV GUI backends return `-1` for an unsupported visibility query; older MITE versions mistakenly treated this as a closed window. |
| OpenCV cannot report window visibility | The viewer can still run; use `Esc` or `Q` to quit. Fullscreen and close detection depend on the OpenCV GUI backend. |
| The output already exists | Choose a new output directory or video filename. Existing results are preserved. |
| No suitable corners were found | Supply a points file, or click a feature in the viewer. |
| Coordinates are outside the image | Verify that image dimensions, event coordinates, and initial points use the same sensor coordinate system. |
| MP4 encoding is unavailable | Try `--record videos/demo.avi`, or install an OpenCV build with the required video codecs. |
| Docker cannot connect to its daemon | Start Docker and confirm `docker info` works. Follow the [installation and user-access instructions](https://docs.docker.com/engine/install/) for your platform. |
| Docker cannot write output | Create the host output directory first. On Linux, pass `--user "$(id -u):$(id -g)"`; on SELinux hosts, use the labeled-volume example above. |

For command-line reference, run `./build/mite_runner --help` or `./build/mite_viewer --help`. Inside the container, use `docker run --rm mite:local --help` or `docker run --rm --entrypoint mite_viewer mite:local --help`.

## Repository layout

```text
assets/             README artwork
examples/shapes/    Runnable sample recording, reference image, and initial points
include/mite/       Tracker, event-reader, and viewer headers
src/                C++ library and executable implementations
CMakeLists.txt      Native build configuration
Dockerfile          Container build and runtime environment
```

Regression tests are opt-in with `-DBUILD_TESTING=ON` and require the `tests/` sources. Normal builds and the Docker image do not depend on those development fixtures.

## Citation

If you use MITE in your research, please cite [our paper](https://arxiv.org/abs/2612.25667).

```bibtex
@misc{dirnfeld2026mitemutualinformationtracking,
      title={{MITE}: Mutual Information Tracking with Event Cameras},
      author={David Dirnfeld and Xiangdong Xie and Erik Learned-Miller},
      year={2026},
      eprint={2612.25667},
      archivePrefix={arXiv},
      primaryClass={cs.CV},
      url={https://arxiv.org/abs/2612.25667},
}
```
