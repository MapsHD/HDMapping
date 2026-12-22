# Python tools

[Install uv](https://docs.astral.sh/uv/getting-started/installation/) and run the commands below from the
repository root. HDMapping uses uv for Python scripts, tests and CI so that each task uses the same
dependency versions locally and on the runners. The project requires Python 3.12 or newer. The root
`.python-version` selects 3.12 locally and in CI. uv can download this interpreter if needed.

By default, uv installs only the `dev` group in `.venv` and may replace an incompatible environment.
Use `uv run --isolated` for a temporary environment. The bag campaign and macOS packaging wrappers
already use temporary environments and leave existing environments untouched.

| Group | Purpose | Example |
| --- | --- | --- |
| `dev` | Python tests | `uv run --locked pytest` |
| `plots` | Histograms, RMS, uncertainty and [CSV/LAZ trajectories](../trajectories_plot/trajectories_plot_instruction.pdf) | `uv run --locked --only-group plots python trajectories_plot/trajectories_plot.py` |
| `bags` | ROS1 bag and MCAP loading campaign | `scripts/bag_loading_campaign.sh --list` |
| `cpp-format` | Check C++ formatting as in CI (reformats files in place) | `uv run --locked --only-group cpp-format python scripts/run_check_clang_format.py` |

Use `uv sync --locked --all-groups` to install all groups. For standard-library scripts, use
`uv run --locked --no-dev python path/to/script.py`. When changing dependencies, update the relevant
group in `pyproject.toml`, run `uv lock` and commit both files. `--locked` fails if the lockfile needs updating.

The C++ build works without uv. The bag campaign wrapper and macOS packaging scripts require uv on
`PATH`. The [Python bindings](../pybind/README.md) require native modules built for the same interpreter.

# Repository management utilities

* `run_clang_format.py` — runs `clang-format` on all C/C++ source and header files located in:

  * `core`
  * `apps`
  * `pybind`
  * `shared`
  * `raylib_widgets`
  * `rosbags`
  * `recording_sources`

* `run_check_clang_format.py` — checks whether running `clang-format` would modify any tracked project files. The script runs `run_clang_format.py` and then checks the Git working tree for changes. If formatting would produce changes, the check fails and lists the affected files.

* `run_submodules_sync_update.py` — initializes and updates Git submodules recursively using:
  `git submodule sync` and `git submodule update --init --recursive`.

* `run_pull_submodules_changes.py` — updates submodules located under `3rdparty`. For each submodule, the script:

  * reads the branch configured in `.gitmodules`;
  * initializes the submodule if it is missing;
  * fetches from `origin`;
  * switches to the configured branch;
  * performs a fast-forward-only pull;
  * reports whether the submodule was actually updated.

  Submodules without a branch configured in `.gitmodules` are reported and skipped.

## Building the macOS DMG locally

From the repository root, build the distribution with Homebrew oneTBB so HDMapping and OpenCV use the same library. Enable utility applications to include MR calibration.

```sh
brew install cmake opencv proj tbb create-dmg uv
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFREEGLUT_COCOA=ON -DBUILD_WITH_BUNDLED_ONETBB=OFF -DBUILD_WITH_UTILITY_APPLICATION=ON
cmake --build build --parallel
./macos_bundle_toolkit/create_dir_bundle.sh && ./macos_bundle_toolkit/create_dir_bundle_dmg.sh
```

# Data utilities

* `resample_imu.py` — resamples Mandeye IMU CSV files to a lower rate (default 200 Hz) by averaging all samples in each 1/rate window, so vibration above the new Nyquist rate is attenuated instead of aliased. Handles `imu****.csv` and external-IMU subfolders such as `MURATA_IMU/`. Given a scan folder, it writes a copy (`<folder>_imu200hz` by default; other files hard-linked when possible) with the IMU resampled, leaving the input untouched:

  ```
  uv run --locked --no-dev python scripts/resample_imu.py /path/to/continousScanning_0013 --rate 200
  ```

* `lio_to_tum.py` — converts a `lidar_odometry_step_1` result folder (`lio_result_N`) to a TUM trajectory (`timestamp tx ty tz qx qy qz qw`). Uses `session_ini_poses.mri`, the poses step 1 wrote, because steps 2 and 3 overwrite `session_poses.mrp`. Timestamps with a fractional nanosecond part (step 1 writes them as a double, e.g. `128007970059.99998474` when time counts from device power-on) are rounded to the nearest nanosecond. Standard library only:

  ```
  uv run --locked --no-dev python scripts/lio_to_tum.py /path/to/lio_result_0 trajectory.tum
  ```

* `bag_loading_campaign.sh` runs `bag_loading_campaign.py` with the locked `bags` group on Linux, macOS and MSYS2 (use the native Windows build of uv). It downloads public lidar and IMU recordings, writes MCAP and ROS1 variants with different compression and file splits, times Step 1 loading and checks that point and IMU counts agree. Downloads (about 2.8 GB, 9 GB with `--large`) and results stay in `~/hdmapping_bag_campaign`.

  ```
  scripts/bag_loading_campaign.sh --list
  scripts/bag_loading_campaign.sh --step1 build/bin/lidar_odometry_step_1
  scripts/bag_loading_campaign.sh run --variants ros1_bz2 mcap_zstd
  ```

* `lio_ate.py` — absolute trajectory error of a TUM trajectory against a golden one: poses paired in order with timestamps within `--max-dt-s` (default 10 µs), position RMSE without alignment. Exits 0 when the RMSE is within `--max-ate-m` (default 0.001 m), 1 when it is not, 2 when the poses or timestamps differ. Standard library only:

  ```
  uv run --locked --no-dev python scripts/lio_ate.py golden.tum trajectory.tum --max-ate-m 0.001
  ```

* `plot_session_uncertainty.py` — plots the CSV written by `session_uncertainty_calculation` (any `--method`): a top view of the trajectory coloured by the position sigma with the x-y covariance ellipses, and the pose sigmas over time with sigma0 and correspondences (or converged Monte Carlo runs). Shows the figures, or saves them with `--output`. Needs `numpy` and `matplotlib`:

  ```
  uv run --locked --only-group plots python scripts/plot_session_uncertainty.py uncertainty.csv --output uncertainty.png
  ```
