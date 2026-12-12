# CRISCE: Automatically Generating Critical Driving Scenarios From Car Accident Sketches

This document describes how to install and use CRISCE (CRItical SCEnario), the tool developed by Jasim Ahmed and others for automatically generating simulations of car crashes from accident sketches using [BeamNG.tech](https://beamng.tech/).

A video demonstration of the tool is available on [YouTube](https://youtu.be/G8GJl4wTchI).

## About this fork

This repository is a fork of [se2p/crisce-tool](https://github.com/se2p/crisce-tool) that ports CRISCE to current software and extends it:

- **Modern stack:** Python 3.11+, BeamNG.tech v0.40 and BeamNGpy 1.37 (the original targets BeamNG.research v1.7 and BeamNGpy 1.18), with NumPy 2 and Matplotlib 3.10+ compatibility fixes.
- **Planned vehicle speeds:** both vehicles reach the collision point at the same time, at a speed set with `--speed-multiplier`, after a run-up that brings them to full speed so they hit without braking. See [Vehicle speeds and timing](#vehicle-speeds-and-timing).
- **Real maps:** the crash is simulated on the road segment of `west_coast_usa`, `east_coast_usa` or `italy` that matches the sketch best, with the vehicles placed on the road surface (`--map`). See [Maps](#maps).
- **Crash timeout:** a run that produces no crash stops with an error instead of running forever (`--crash-timeout`).
- **Sensor dataset:** optional IMU, LiDAR and camera recording of both vehicles through the crash (`--enable-sensors`). See [Sensor dataset](#sensor-dataset).

Because of the speed planning, accuracy scores are not directly comparable with those of the original tool.

## Repo Organization

```
.
├── Datasets
│   ├── CIREN
│   └── SYNTH
├── LICENSE
├── PythonRobotics   (git submodule)
├── README.md
├── crisce
├── demo
└── requirements.txt
```

The `crisce` folder contains the source code of the tool; `app.py` is the command-line entry point and `sensor_recorder.py` records the optional sensor dataset. The `demo` folder contains animations of generated simulations.
The `Datasets` folder contains the sample accident sketches compatible with the tool: `CIREN` contains sketches from [NHTSA](https://crashviewer.nhtsa.dot.gov/LegacyCIREN/Search); `SYNTH` contains synthetic sketches that we manually created from pre-existing car crash simulations in BeamNG.tech.

`requirements.txt` lists the Python packages needed to run the tool, including `beamngpy` (the Python API to BeamNG.tech), which is installed from PyPI. The bundled `beamngpy-1.18` wheel used by earlier versions of CRISCE is no longer needed and has been removed.

## Dependencies

| Component | Version |
|---|---|
| Python | 3.11 or newer |
| BeamNG.tech | v0.40 (tested with v0.40.6.0) |
| BeamNGpy | 1.37 or newer (`beamngpy>=1.37.0`) |
| Operating system | Windows or Linux (BeamNG.tech v0.40 ships native Linux binaries in `BinLinux/`) |

BeamNG.tech is free for research use and can be requested from BeamNG GmbH by submitting the form at [https://register.beamng.tech/](https://register.beamng.tech/).

> **Migration status.** CRISCE runs end-to-end on Python 3.11+, BeamNG.tech v0.40 and BeamNGpy 1.37: `crisce/simulation.py` uses the current BeamNGpy API (e.g. `bng.scenario.load`, `vehicle.sensors.poll()`, `vehicle.ai.set_script`, `bng.camera.set_free`). Before the speed planning was added, the port reproduced the original tool's result on CIREN-99817 (simulation accuracy 68.99 % vs. 69.01 %). The legacy scripts `crisce/crash.py` and `crisce/sensors_output.py` are not used by `app.py` and still target the old BeamNGpy 1.18 API. The original tool was developed against `BeamNG.research v1.7.0.1` and BeamNGpy 1.18.

## Installation

### Installing BeamNG.tech

After registering at [https://register.beamng.tech/](https://register.beamng.tech/), you receive instructions to download the software and a registration key (`tech.key`).

Download BeamNG.tech v0.40 and extract it somewhere on your system, then place `tech.key` in that folder (next to `BeamNG.tech.exe` / `BinLinux/`).

> ATTENTION: BeamNG cannot handle paths with spaces or special characters. Use something simple, like `C:\BeamNG.tech.v0.40.6.0` on Windows or `/opt/BeamNG.tech.v0.40.6.0` on Linux.

We refer to this folder as `<BEAMNG_HOME>`.

Choose a folder where BeamNG.tech stores its user data (cache, mods and simulation data), e.g. `C:\BeamNG_user` or `~/BeamNG_user`. The same path rules apply. We refer to this folder as `<BEAMNG_USER>`.

### Installing CRISCE and its Dependencies

Clone the repository together with the `PythonRobotics` submodule:

```
git clone --recurse-submodules https://github.com/donys8/crisce-tool.git
cd crisce-tool
```

If you already cloned without `--recurse-submodules`, fetch the submodule with:

```
git submodule update --init
```

Create an isolated Python 3.11 environment. Either use `conda`:

```
conda create -n crisce -c conda-forge python=3.11
conda activate crisce
```

or `venv`:

```
python3.11 -m venv .venv
source .venv/bin/activate        # Linux / macOS
.venv\Scripts\activate           # Windows PowerShell
```

Check the Python version, then upgrade `pip` and install the dependencies listed in `requirements.txt` (this also installs `beamngpy` from PyPI):

```
python -V
    Python 3.11.x
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Optionally, verify that the installed packages have no conflicts:

```
pip check
```

Confirm that CRISCE is installed using the following command from the root folder of this repo:

```
python crisce/app.py --help
```

This command must produce an output similar to:

```
Usage: app.py [OPTIONS] COMMAND [ARGS]...

Options:
  --log-to PATH  Location of the log file. If not specified logs appear on the
                 console
  --debug        Activate debugging (results in more logging)  [default:
                 (Disabled)]
  --help         Show this message and exit.

Commands:
  generate
```

### Running CRISCE
The current release of CRISCE allows to generate a BeamNG simulation of a car crash from a single sketch using the command `generate`. This command accepts several parameters that you can list by invoking:

```
python crisce/app.py generate --help

Usage: app.py generate [OPTIONS]

Options:
  --accident-sketch PATH          Input accident sketch for generating the
                                  simulation  [required]
  --dataset-name [ciren|synth]    Name of the dataset the accident comes from.
                                  [required]
  --output-to PATH                Folder to store outputs. It will be created
                                  if not present. If omitted we use the
                                  accident folder.
  --beamng-home PATH              Home folder of the BeamNG.tech simulator
                                  [required]
  --beamng-user PATH              User folder of the BeamNG.tech simulator
                                  [required]
  --speed-multiplier FLOAT RANGE  Scales the vehicles' speeds. At 1.0 the
                                  vehicle with the longer path to the
                                  collision point drives at 34 mi/h; the other
                                  vehicle's speed is set so that both reach
                                  the collision point at the same time.
                                  [default: 1.0; x>0]
  --crash-timeout FLOAT RANGE     Stop the simulation if the vehicles have not
                                  crashed and halted this many simulated
                                  seconds after the estimated crash time.
                                  [default: 10.0; x>0]
  --map [auto|west_coast_usa|east_coast_usa|italy|smallgrid]
                                  Level to simulate on. A map level places the
                                  sketch on the road segment of that map that
                                  matches it best (junction layout, angles,
                                  curvature, width, flat enough, road under
                                  the vehicles' paths); 'auto' picks the best
                                  match of west_coast_usa, east_coast_usa and
                                  italy; 'smallgrid' builds the sketched roads
                                  on an empty level, as the original CRISCE.
                                  [default: auto]
  --navgraph-cache DIRECTORY      Folder caching the maps' road networks (read
                                  once per map, which loads the level).
                                  [default: <beamng-user>/crisce_navgraph]
  --enable-sensors                Record an IMU / LiDAR / camera dataset from
                                  both vehicles to
                                  <output>/sensors/<vehicle_id>/.
  --sensors TEXT                  Comma-separated sensors to record with
                                  --enable-sensors, from: imu,lidar,camera.
                                  [default: imu,lidar,camera]
  --sensor-hz INTEGER RANGE       Sensor sampling rate (Hz). The simulation
                                  runs at 160 physics steps per second, so the
                                  effective rate is 160 divided by a whole
                                  number of steps (e.g. 20 Hz = every 8
                                  steps).  [default: 20; 1<=x<=160]
  --camera-resolution TEXT        Camera image size as WIDTHxHEIGHT.
                                  [default: 640x480]
  --help                          Show this message and exit.
```

The following commands show how you can generate a simulation of a real car crash (i.e., from a sketch in the CIREN dataset) and from a simulated crash (i.e., from a sketch in the SYNTH dataset). The difference between the two dataset is that for sketches of real car crashes, we have information about the expected impact; while, for synthetic sketches the information is missing.

For example, to create a simulation from the following sketch (i.e., CIREN-100237):
![CIREN-100237](./Datasets/CIREN/100237/sketch.jpeg)

![CIREN-100237](./demo/100237.gif)

you can run the following command (after replacing `<BEAMNG_HOME>` and `<BEAMNG_USER>` with the appropriate values):

```
python crisce/app.py generate --accident-sketch ./Datasets/CIREN/100237 --dataset-name ciren --beamng-home <BEAMNG_HOME> --beamng-user <BEAMNG_USER>
```

To create a simulation from the following synthetic sketch (i.e., fourway_1):
![SYNTH-fourway_1](./Datasets/SYNTH/fourway_1/sketch.jpg)

you can run the following command:

```
python crisce/app.py generate --accident-sketch ./Datasets/SYNTH/fourway_1 --dataset-name synth --beamng-home <BEAMNG_HOME> --beamng-user <BEAMNG_USER>
```

To drive faster and also record the sensor dataset, add for example:

```
python crisce/app.py generate --accident-sketch ./Datasets/CIREN/100237 --dataset-name ciren --beamng-home <BEAMNG_HOME> --beamng-user <BEAMNG_USER> --speed-multiplier 1.5 --enable-sensors --sensors imu,lidar --sensor-hz 10
```

Not every sketch leads to a crash: if the AI drivers deviate slightly from the planned paths, glancing collisions can turn into near misses, and the run then stops with a `TimeoutError` after `--crash-timeout` seconds. In our tests at the default speed with `--map auto`, 9 of the 10 sample sketches in `Datasets` crash; SYNTH-fourway_1, whose sketch has the vehicles only graze, misses on the `east_coast_usa` site it is placed on (it crashes with `--map west_coast_usa`). On `smallgrid`, CIREN-99817 misses instead.

### Maps

By default (`--map auto`) CRISCE simulates the crash on a real BeamNG.tech map instead of drawing the sketched roads on the empty `smallgrid` level. It searches the road networks of `west_coast_usa`, `east_coast_usa` and `italy` for the road segment that matches the sketch best, and uses the best one; `--map west_coast_usa` (or `east_coast_usa`, `italy`) restricts the search to one map, and `--map smallgrid` restores the original behaviour.

How a site is chosen:

- Sketches with a junction are matched to map junctions with at least as many branches, trying every pairing of sketch and map branches; sketches with a single straight or curved road are matched along every paved road of the map.
- Each candidate is aligned to the map's road centrelines and scored on: distance between the sketch's and the map's centrelines and their directions (which captures branch angles and curvature), road width, whether the vehicles' whole drive paths (including the run-ups) and parked vehicles are on the road, how steep the drive paths are (sketches are flat), and whether the map has roads in the sketched area that the sketch does not show (an extra junction branch, a parallel carriageway, a driveway). Roads at another height, such as bridges over the site, are ignored.
- The chosen site is plotted in `simulation/map_placement.jpg` and reported in `summary.json` (`map`, `map_placement` with the rotation, translation, road height and score, and `map_placement_candidates` with the best score on each map).

Spawn check: the road network does not show roadside objects (signs, props, kerbs). After the vehicles have spawned and settled, CRISCE checks that neither is damaged, that both rest on the road and are upright; if not, it rejects the site and loads the next best one (up to three sites per map, at least 30 m apart). Rejected sites are listed in `summary.json` (`map_rejected_sites`).

Heights: each vehicle spawns on the road surface, with z taken from the map's road network at its spawn point (plus 5 cm), and tilted to the road's surface normal, so it neither drops from the air nor starts inside the road on slopes and banked roads. AI script nodes and the debug drawings follow the road surface too.

CRISCE still plans and evaluates the crash in the sketch's flat coordinate frame: positions, directions and bounding boxes read from the simulator are converted back to that frame (z becomes the height above the road), and the road similarity compares the sketch's roads with the map roads under them. The sensor dataset (`--enable-sensors`) stays in the map's world coordinates.

The maps' road networks are read from the simulator the first time each map is used, which loads the level once (about a minute each), and cached in `<beamng-user>/crisce_navgraph/` (or `--navgraph-cache`).

### Vehicle speeds and timing

CRISCE sets the speed of each vehicle so that both reach their position in the crash snapshot at the same moment:

- The vehicle with the longer path (from its first to its crash snapshot) drives at 34 mi/h × `--speed-multiplier`; the other vehicle drives proportionally slower.
- Each moving vehicle spawns on a straight **run-up** behind its first snapshot, along its sketched heading, and accelerates uniformly (2.5 m/s² for the faster vehicle). Both run-ups take the same time, so both vehicles pass their sketch start at full speed together and then drive at constant speed into the collision, without braking.
- While the vehicles drive, CRISCE compares their actual progress with the plan and holds back a vehicle that would arrive early.
- If the vehicles have not crashed `--crash-timeout` simulated seconds after the estimated crash time, the run stops with a `TimeoutError`.

The run-up is not part of the evaluation: the drive is recorded from the moment both vehicles have passed their sketch start, and each vehicle's initial position and orientation are taken when it passes its sketch start. Because the vehicles are moving at that point, the initial orientation is a real measurement (CRISCE requires it to be within 2° of the sketch); in the original CRISCE the vehicles were spawned at the sketch angle, so this criterion was always met. Scores are therefore not directly comparable with the original tool. Multipliers above about 2.0 make the AI drivers lose precision at the resulting speeds and lead to more missed collisions.

`summary.json` additionally reports `speed_multiplier`, `planned_speed_m_s`, `planned_time_to_impact_s`, `planned_impact_point`, `runup_time_s` and `runup_length_m`.

### Sensor dataset

With `--enable-sensors`, CRISCE attaches BeamNG.tech sensors to both vehicles and writes a dataset to `<output>/sensors/<vehicle_id>/`:

| File | Content |
|---|---|
| `imu.csv` | `timestamp, accel_x/y/z` (m/s², raw, without gravity), `gyro_x/y/z` (rad/s), `pos_x/y/z` (world, m) from an `AdvancedIMU` near the centre of mass |
| `lidar/frame_0001.npy` | `(N, 3)` float32 point cloud in world coordinates (m), from a 360° `Lidar` above the roof (shared memory, not visualised) |
| `camera_rgb/frame_0001.png` | RGB image from a forward `Camera` behind the windscreen |
| `camera_depth/frame_0001.npy` | `(H, W)` float32 depth buffer as BeamNGpy returns it: in [0, 1], increasing with distance but **not in metres** (use the LiDAR for metric distances) |
| `frames.csv` | simulation time of each LiDAR/camera frame |
| `sensor_metadata.json` | sensor mounting (`pos`, `dir`, `up` in the vehicle frame: +Z up, −Y forward), camera intrinsics, LiDAR settings, sampling rates, peak g-force and CRISCE's crash metrics |

- LiDAR and camera frames are taken every `160 / --sensor-hz` physics steps, rounded to a whole number of steps: 20 Hz gives exactly 20 Hz; rates that don't divide 160 are approximated, and the effective rate is in the metadata. While recording, the simulation advances at this rate rather than CRISCE's usual 5 steps.
- The IMU samples at **1 kHz** regardless of `--sensor-hz`, because crash pulses last only tens of milliseconds; all samples are written to `imu.csv`.
- All timestamps share the simulation timer used for `sim_time` in `summary.json`.
- Recording starts when both vehicles pass their sketch start (after the run-up) and continues **2 s after the crash**: CRISCE ends its own drive at the first contact when one vehicle stands still, which would otherwise cut off the impact. The damage is read when CRISCE's drive ends, so this extra time does not change the evaluation.
- A run at the defaults (3 sensors, 20 Hz, 640×480) writes about 120 MB per vehicle; most of it is depth buffers.

### Reporting

The `generate` command produces a number of intermediate outputs that show the progress of the computation and measure the accuracy of the simulation that is printed on the console:

```
Quality_of_environment = 33.0, quality_of_crash = 17.0, quality_of_trajecory = 28.6729301594271
Crash Simulation Accuracy =  78.6729301594271 %
```

(CIREN-100237 at the default speed; results vary slightly between runs.)

The intermediate results instead are stored under the sketch folder (under `output`) or the folder configured via the `--output-to` parameter.

For example, these are the intermediate results produced by CRISCE (the number of `road` images depends on the sketch):

```
output/
├── car
│   ├── 0_mask_result_b.jpg
│   ├── 0_mask_result_r.jpg
│   ├── 1_blend_masks_r_b.jpg
│   ├── 1_blend_masks_res.jpg
│   ├── 2_opening_morph.jpg
│   ├── 3_AABB_OBB.jpg
│   ├── 4_crash_point_visualization.jpg
│   ├── 5_triangle_extraction.jpg
│   ├── 6_angles_for_vehicles.jpg
│   ├── 7_sequence_of_movements.jpg
│   ├── 8_twelve_point_model_sides.jpg
│   └── 9_crash_point_on_vehicles.jpg
├── kinematics
│   ├── 0_distorted_control_points.jpg
│   ├── 1_distorted_control_points.jpg
│   ├── 2_distorted_trajectory.jpg
│   ├── 2_original_trajectory.jpg
│   ├── 3_distorted_trajectory.jpg
│   └── 3_original_trajectory.jpg
├── road
│   ├── 0_gray_image.jpg
│   ├── 1_blur_image.jpg
│   ├── 2_threshold_image.jpg
│   ├── 3_dilate_image.jpg
│   ├── 4_erode_image.jpg
│   ├── 5_Contour_Viz_image.jpg
│   ├── 6_midpoints_of_lane.jpg
│   ├── 7_distortion_mapping.jpg
│   └── 8_final_result.jpg
├── simulation
│   ├── 0_sim_plot_road.jpg
│   ├── 1_sim_initial_pos_dir.jpg
│   ├── 2_sim_bbox_traj.jpg
│   ├── 3_crisce_beamng_efficiency.jpg
│   ├── 3_crisce_efficiency.jpg
│   └── 4_trace_veh_BBOX.jpg
├── sensors            (only with --enable-sensors)
│   ├── red_vehicle
│   └── blue_vehicle
└── summary.json
```

`summary.json` contains the simulated trajectories, speeds and times of both vehicles, the impact, all accuracy scores and the planned speeds and run-up (see [Vehicle speeds and timing](#vehicle-speeds-and-timing)).
