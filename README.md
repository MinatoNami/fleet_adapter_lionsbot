# LionsBot Open-RMF Fleet Adapter
<img src="docs/images/lionsbot-banner.png" alt="LionsBot Banner">

This repository connects LionsBot robots to [Open-RMF](https://www.open-rmf.org/). It includes site maps, per-fleet configuration, an RMF launch stack, and the Python adapter that communicates with the LionsBot API.

The adapter supports multi-level sites: robots ride lifts between floors, are re-localised on the destination floor's map, and follow the robot if someone relocalises it by hand on another floor. See [Multi-level sites and lifts](#multi-level-sites-and-lifts).

Tested with:

| Ubuntu version | ROS version |
| --- | --- |
| 24.04 | ROS 2 Jazzy |

Currently, fleet adapters are developed and have been tested for these supported families of robots:

| Robot family | Robot type |
| --- | --- |
| R3 | Vac, Scrub Pro |
| R5 | R5 |
| REX | Testing in progress |

## Table of contents

- [Quick start (Docker, recommended)](#quick-start-docker-recommended)
- [Everyday operation](#everyday-operation)
- [Running natively with ROS 2 (advanced)](#running-natively-with-ros-2-advanced)
- [Repository guide](#repository-guide)
- [Multi-level sites and lifts](#multi-level-sites-and-lifts)
- [Maps and visualisation](#maps-and-visualisation)
- [Development](#development)
- [RMF map creation workflow](#rmf-map-creation-workflow)
- [FAQ and troubleshooting](#faq-and-troubleshooting)
- [Installation and references](#installation-and-references)
- [Future improvements](#future-improvements)

## Quick start (Docker, recommended)

This is the easiest way to run everything on one machine. It uses the local
Open-RMF stack in the
[`rmf_deployment_template`](https://github.com/MinatoNami/rmf_deployment_template)
repository (`devel/lionsbot/`), which starts RMF core, the lift supervisor,
the RMF Web API server, the dashboard, and this adapter in Docker. Nothing
needs to be installed apart from Docker and git.

### 1. Before you start

You need:

- **Docker** with Compose v2: Docker Desktop on macOS or Windows, or Docker
  Engine on Linux.
  - On macOS, turn on host networking: Docker Desktop → Settings → Resources →
    Network → *Enable host networking*. Without it, the containers cannot talk
    to each other or to your browser.
  - On Apple Silicon, the RMF images run under emulation. The
    `platform (linux/amd64) does not match` warning at startup is expected.
- **git**, with access to both repositories.
- **A LionsBot cloud account** (email and password) with Open API access, with
  your robot registered on it.
- **Site files** for your building in `fleet_adapter/maps/<site>/` and
  `fleet_adapter/configs/<site>/`. The `office_new` site is included. To set
  up a new building, follow *Setting up a new site* in the deployment
  template's [`devel/lionsbot/README.md`](https://github.com/MinatoNami/rmf_deployment_template/blob/feat/lionsbot-local-stack/devel/lionsbot/README.md).

### 2. Get the code

Clone both repositories **into the same parent folder**. The stack expects to
find this repository next to the deployment template.

```bash
mkdir -p ~/rmf && cd ~/rmf
git clone -b feat/lift-support-and-map-reconciliation https://github.com/MinatoNami/fleet_adapter_lionsbot.git
git clone -b feat/lionsbot-local-stack https://github.com/MinatoNami/rmf_deployment_template.git
```

You should end up with:

```text
~/rmf/
├── fleet_adapter_lionsbot/
└── rmf_deployment_template/
```

If you keep this repository somewhere else, set `LIONSBOT_ADAPTER_PATH` in
step 3 to the full path of its `fleet_adapter/` folder.

### 3. Configure

```bash
cd ~/rmf/rmf_deployment_template/devel/lionsbot
cp .env.example .env
```

Open `.env` in a text editor and set:

| Setting | What to put | `office_new` example |
| --- | --- | --- |
| `LIONSBOT_USER` | Your LionsBot account email | `you@example.com` |
| `LIONSBOT_PASSWORD` | Your LionsBot account password | |
| `FOLDER_NAME` | The site folder under `maps/` and `configs/` | `office_new` |
| `FLOOR_NAME` | The level shown by default | `L8` |
| `FLEET_1_CONFIG` | The fleet config file in `configs/<site>/` | `config_r3.yaml` |
| `FLEET_1_NAV_GRAPH` | The nav graph file in `maps/<site>/` | `0.yaml` |

`.env` is ignored by git, so your password is never committed. Leave the
other settings at their defaults.

### 4. Start the stack

Run every `docker compose` command from the `devel/lionsbot` folder. From
anywhere else, Docker answers `no configuration file provided: not found`.

```bash
cd ~/rmf/rmf_deployment_template/devel/lionsbot
docker compose --profile lift up -d --build
```

The first run downloads the RMF images and builds the adapter, which takes a
while. Later starts take seconds. Leave out `--profile lift` for a single-floor
site with no lift. The lift profile runs a simulated lift by default (see
`devel/lionsbot/lifts/README.md` in the deployment template to connect a real
one).

### 5. Check that it is working

```bash
docker compose ps
docker compose logs -f fleet-adapter-1
```

All services should be `Up`. In the adapter log, look for:

- `Successfully added robot [...]`: the robot is registered with RMF.
- `Advertised clean zones: [...]`: the zones you can clean. An empty list
  means cleaning cannot be dispatched (see
  [FAQ and troubleshooting](#faq-and-troubleshooting)).
- If the robot is localised on a different floor from the config's start
  level: `starting it on RMF level [...] instead`. That is expected; the
  adapter follows the robot.

Press `Ctrl+C` to stop following the log; the stack keeps running.

Then open the dashboard at <http://localhost:3001/dashboard>. The robot should
appear on its current floor.

### 6. Send a task

From the `devel/lionsbot` folder:

```bash
python3 dispatch.py status                 # robots, their levels, and tasks
python3 dispatch.py clean cleaning_L8      # clean a zone (rides the lift if needed)
python3 dispatch.py go lift_waiting_L9     # drive to a waypoint
python3 dispatch.py cancel <task_id>       # cancel a task
```

RMF chooses the route itself. If the zone is on another floor, it calls the
lift, and the adapter rides it and relocalises the robot on arrival. Tasks can
also be created from the dashboard.

## Everyday operation

All commands run from `rmf_deployment_template/devel/lionsbot`.

| To... | Run |
| --- | --- |
| Stop everything | `docker compose --profile lift down` |
| Start again | `docker compose --profile lift up -d` |
| Follow the adapter log | `docker compose logs -f fleet-adapter-1` |
| Apply a change to a fleet config (`configs/`) | `docker compose restart fleet-adapter-1` |
| Apply a change to a map or nav graph (`maps/`) | `docker compose restart rmf-core api-server fleet-adapter-1` |
| Apply new adapter code (after `git pull`) | `docker compose build fleet-adapter-1 && docker compose up -d fleet-adapter-1` |

Configs and maps are read from this repository at startup, so a restart is
enough for them. Python code is built into the adapter image, so code changes
need the rebuild.

**Moving or relocalising the robot by hand is safe.** You can relocalise the
robot on its touchscreen, on any floor whose map is listed in the fleet
config's `robot_maps`. The adapter notices within a few seconds and moves the
robot to that level. If a task was running, the adapter abandons its current
step and RMF replans from the robot's new floor. Look for
`it was probably relocalised by hand` in the adapter log. Restarting the
adapter is also safe: a localised robot keeps its map.

Whenever the robot is idle with its battery below the fleet's `recharge_soc`
(the example configs use `1.0`, so any charge below 100%), RMF sends it to its
charger. That includes straight after the adapter starts, and the robot rides
the lift if the charger is on another floor. Lower `recharge_soc` if you do
not want this.

## Running natively with ROS 2 (advanced)

Use this when developing the adapter against a local ROS 2 installation. The
native launch file does not start the lift supervisor, so lifts only work
through the Docker stack above.

The runnable ROS package is [`fleet_adapter/`](fleet_adapter/). Local startup is split into two scripts: [`run_fleet.sh`](fleet_adapter/run_fleet.sh) builds the package and starts RMF core, RViz, and RMF Web; [`run_fleet_adapter.sh`](fleet_adapter/run_fleet_adapter.sh) starts one selected fleet adapter.

1. Install ROS 2 Jazzy, Open-RMF dependencies, Docker Compose, and `rosdep`. If these are not installed yet, see [Installation and references](#installation-and-references) below.
2. Create the local environment file and enter LionsBot credentials:

   ```bash
   cd fleet_adapter
   cp .env.example .env
   ```

> The example configuration defines two fleet adapters for different robot types (a heterogeneous fleet). Start each desired adapter separately with `./run_fleet_adapter.sh <fleet_number>`.

3. In `.env`, select the site and the two fleet configurations:

   ```dotenv
   FOLDER_NAME=office_new
   FLEET_1_CONFIG=config_r5.yaml
   FLEET_1_NAV_GRAPH=0.yaml
   FLEET_2_CONFIG=config_r3scp.yaml
   FLEET_2_NAV_GRAPH=1.yaml
   ```

   `FOLDER_NAME` must be the name of a matching directory in both [`maps/`](fleet_adapter/maps/) and [`configs/`](fleet_adapter/configs/). For example, `office_new` selects `maps/office_new/` and `configs/office_new/`.

4. In one terminal, build and start RMF core, RViz, and RMF Web:

   ```bash
   ./run_fleet.sh
   ```

   The script loads `.env`, runs `rosdep`, builds with `colcon`, launches RMF core and RViz, and starts RMF Web.

5. In a separate terminal, choose one way to start an adapter. The [Docker setup](fleet_adapter/docker/) packages the adapter only; keep `run_fleet.sh` running to provide RMF core and RMF Web.

   **Option 1 — run directly:** start an adapter by fleet number:

   ```bash
   cd fleet_adapter
   ./run_fleet_adapter.sh 1
   ```

   Use `./run_fleet_adapter.sh 2` for the second fleet. The number selects the matching `FLEET_<number>_CONFIG` and `FLEET_<number>_NAV_GRAPH` entries in `.env`, so each adapter can be run, stopped, and debugged independently.

   **Option 2 — run with Docker Compose:** build the image, then start the adapter. This example starts fleet 1; replace the environment-variable references with fleet 2's values to start fleet 2.

   ```bash
   cd fleet_adapter
   FLEET_CONFIG="$FLEET_1_CONFIG" NAV_GRAPH="$FLEET_1_NAV_GRAPH" \
     docker compose -f docker/docker-compose.yaml build
   FLEET_CONFIG="$FLEET_1_CONFIG" NAV_GRAPH="$FLEET_1_NAV_GRAPH" \
     docker compose -f docker/docker-compose.yaml up
   ```

Local ROS logs are written below [`fleet_adapter/log/`](fleet_adapter/log/). Use `Ctrl+C` in the `run_fleet.sh` terminal to stop RMF launch processes and RMF Web containers, and separately in each adapter terminal to stop that adapter.

## Repository guide

```text
fleet_adapter/
├── configs/
│   ├── <building_name>/        Fleet YAML files, one per robot model/fleet
│   └── visualization/         RViz and RMF Web visualisation settings
├── maps/<building_name>/       Building map, nav graphs, dock summary, robot map assets
├── fleet_adapter/              Python adapter package
│   ├── fleet_adapter.py        Main adapter: parses config and registers fleet/robots with RMF
│   ├── LionsbotRobot.py        RMF robot command handling, lift rides, map following
│   ├── CommandHandle.py        One-command-at-a-time queue between RMF callbacks and the robot
│   ├── LiftMonitor.py          Tracks lift_states so a robot in a cabin can change level
│   ├── RobotClientAPI.py       LionsBot HTTP/WebSocket client
│   ├── enums/                  Shared constants and enums
│   ├── models/                 Typed payload/domain models for robot operations
│   ├── utils/                  Coordinate transforms, robot naming, logging
│   └── test/                   Unit tests (pytest)
├── launch/                     RMF core, RViz, and RMF Web launch/Compose definitions
├── docker/                     Standalone fleet-adapter container assets (not RMF core/Web)
├── .env.example                Local runtime settings and credential template
├── setup.py                    Python package metadata and ROS 2 console entry points
└── package.xml                 ROS 2 package dependencies
```

The `fleet_adapter` console command is configured in [`setup.py`](fleet_adapter/setup.py); the other entry points provide the building and robot-marker visualisers. ROS 2 dependencies belong in [`package.xml`](fleet_adapter/package.xml).

## Multi-level sites and lifts

A LionsBot robot holds one SLAM map per floor, while RMF describes the building
as levels. The fleet config ties the two together. The `office_new` site
([`configs/office_new/config_r3.yaml`](fleet_adapter/configs/office_new/config_r3.yaml))
is a working two-floor example.

### What a multi-level site needs

- **A `map_transform` entry per level**, with that floor's own alignment.
- **`robot_maps`** under the robot's `rmf_config`, naming the LionsBot map
  behind each RMF level:

  ```yaml
  rmf_config:
    robot_maps:
      L8: {name: office_new, level: L8}
      L9: {name: office_L9, level: L9}
  ```

- **A lift in the building map and nav graph.** Each floor needs a landing
  waypoint connected to a waypoint inside the cabin. The lanes between the
  landing and the cabin generate the lift requests, so they must be there. See
  `devel/lionsbot/lifts/README.md` in the deployment template.
- **`rmf_fleet.lift_floor_levels`**, only if the lift's floor names differ
  from the RMF level names.

All of these keys are documented in
[`configs/config_template.yaml`](fleet_adapter/configs/config_template.yaml).

### How a lift ride works

RMF calls the lift and drives the robot into the cabin like any other
waypoint. The adapter's [`LiftMonitor`](fleet_adapter/fleet_adapter/LiftMonitor.py)
watches `lift_states`. Once the cabin has stopped on another floor with its
doors open, the adapter:

1. Switches the robot to that floor's LionsBot map.
2. Hot-localizes it at the cabin, using the robot's position converted
   through both floors' map transforms.
3. Tells RMF the robot is on the new level, so RMF plans the rest of the trip.

The heading for step 2 is calculated, not measured, so it can be wrong if the
two floors' transforms disagree about rotation. hot-localize reports a
confidence score. If the calculated heading scores below `min_confidence`,
the adapter tries headings around the full circle and keeps the best one.
The log says how far off the calculated heading was. If the offset is the same
on every ride, fix the floors' `rotation_degrees` instead. Tune this under
`robot_config.localization` (`sweep_steps`, `sweep_after_attempts`,
`sweep_delay_sec`, `min_confidence`).

### Following the robot's real map

The adapter asks the robot which map it is on, rather than assuming:

- **At startup**, a robot that is already localised on a map listed in
  `robot_maps` stays on it. The `start` block is only used to switch and
  localise an unlocalised robot.
- **While running**, the adapter re-checks after every relocalisation and
  every `robot_config.localization.map_check_interval_sec` (default 30 s,
  about two API requests a minute). If someone has relocalised the robot on
  another floor, the adapter moves it to that level and abandons its current
  step, so RMF replans from the right floor.

If the robot's map is not in `robot_maps`, the adapter cannot know which level
it is on. It logs an error once and leaves the level alone; add the map to
`robot_maps`, or relocalise the robot on a listed map.

## Maps and visualisation

- For the detailed map-creation workflow, see [RMF map creation workflow](#rmf-map-creation-workflow).
- Each building directory in `maps/` contains the RMF building map, exported navigation graphs, `dock_summary.yaml`, and robot map assets.
- The LionsBot API converts the building map, fleet configuration, and robot map supplied to it into the RMF map data used in this workflow.
- The RMF launch file is [`launch/rmf.launch.xml`](fleet_adapter/launch/rmf.launch.xml).
- Customise RViz and RMF Web presentation in [`configs/visualization/`](fleet_adapter/configs/visualization/).
- The standalone Docker setup in [`docker/`](fleet_adapter/docker/) packages only the fleet adapter; RMF core and RMF Web are launched by the assets in [`launch/`](fleet_adapter/launch/).

## Development

For an adapter-only loop, source your ROS workspace, and run the adapter directly after building:

```bash
ros2 run fleet_adapter fleet_adapter \
  -c configs/<building_name>/<fleet_config>.yaml \
  -n maps/<building_name>/<graph_idx>.yaml \
  -d maps/<building_name>/dock_summary.yaml \
  --server_uri ws://localhost:8000/_internal
```

Use the [`fleet_adapter/fleet_adapter/`](fleet_adapter/fleet_adapter/) package for runtime behavior, [`enums/`](fleet_adapter/fleet_adapter/enums/) and [`models/`](fleet_adapter/fleet_adapter/models/) for shared domain definitions, and the `test/` directories for unit tests. The runner expands environment variables in configuration files; direct invocations should use a configuration with credentials already expanded or run through an equivalent environment-expansion step.

### Running the unit tests

The tests import `rclpy` and `rmf_adapter`, so run them where RMF is installed.
The quickest place is the running Docker stack's adapter container, which
mounts this repository read-only at `/site`. The tests are copied out first so
nothing is written to your checkout. From `rmf_deployment_template/devel/lionsbot`:

```bash
docker compose exec fleet-adapter-1 bash -lc '
  source /opt/ros/jazzy/setup.bash && source /opt/rmf/setup.bash &&
  rm -rf /tmp/fa_test && mkdir -p /tmp/fa_test &&
  cp -r /site /tmp/fa_test/fleet_adapter && cd /tmp/fa_test &&
  PYTHONPATH=/tmp/fa_test:$PYTHONPATH python3 -m pytest -q -p no:cacheprovider fleet_adapter/fleet_adapter/test'
```

On a native install, source your ROS and RMF workspaces and run
`python3 -m pytest fleet_adapter/fleet_adapter/test` from the repository root.

## RMF map creation workflow

### Placeholder legend

- `<building_name>`: the building directory name under both `maps/` and `configs/`.
- `<rmf_map_name>`: the RMF map name used for `<rmf_map_name>.building.yaml`.
- `<robot_map_name>`: the LionsBot robot-map name supplied to the LionsBot API.
- `<graph_idx>`: the navigation-graph index used for `<graph_idx>.yaml`.
- `<level_name>`: the RMF level name used in the building map and map transform configuration.

All map and configuration paths include `maps/<building_name>/` or `configs/<building_name>/`; generated building maps, dock summaries, and exported navigation graphs are stored in the corresponding `maps/<building_name>/` directory.

From the building map, `config_<robot_type>.yaml`, and a LionsBot robot map to an `<rmf_map_name>.building.yaml` + `dock_summary.yaml`, and the fleet nav graph `<graph_idx>.yaml`:

### Overview

```text
 robot map from LionsBot robot
     │                        
     │                       
     │          Traffic editor pass 1 --> <rmf_map_name>.building.yaml (scale, naming, and transform)
     │                        │
     │                        v
     └────────────────> Lionsbot API <──── configs/<building_name>/config_<robot_type>.yaml
                             │
                             ├── <rmf_map_name>.building.yaml + named POIs / docks / zone anchors
                             └── dock_summary.yaml (clean paths)
                             └── <rmf_map_name>.building.yaml (updated)
                                     │
                                     v
                        Traffic editor pass 2 --> <rmf_map_name>.building.yaml (connect new points to lanes)
                                                        │
                                                        v
                                           building_map_generator nav --> <graph_idx>.yaml
```

### 0. Prerequisites

- **Inputs:** a LionsBot robot map, `config_<robot_type>.yaml`, and the floorplan image used to create the RMF building map
- **Assets:** floorplan `.png` file
- **Tooling:** [`rmf_traffic_editor`](https://github.com/open-rmf/rmf_traffic_editor)

### 1. Traffic editor — pass 1

Install `traffic-editor` following instructions in this [repo](https://github.com/open-rmf/rmf_traffic_editor), then:

```bash
source install/setup.bash
traffic-editor
```
- Create a new `<rmf_map_name>.building.yaml`, use reference-image coordinates.

<img src="docs/images/image%20(0).png" alt="Traffic Editor example" width="350">

- Add a **level** with `<level_name>` (we will use L8 as an example), attach the floorplan image.

<img src="docs/images/image%20(1).png" alt="Traffic Editor level setup" width="350"> <img src="docs/images/image%20(2).png" alt="Traffic Editor floorplan setup" width="350">

- Add **at least one measurement** between two points with a real-world distance. Save and restart `traffic-editor` and the scale will be updated. 

<img src="docs/images/image%20(3).png" alt="Traffic Editor example" width="350"> 

- This scale will be your `map_transform.<level_name>.transform_values.scale` value (`rotation_degrees`, `tx_meters`, and `ty_meters` will be 0 for the 1st / global map).

<img src="docs/images/image%20(4).png" alt="Traffic Editor example" width="350">

- Add **at least one wall** for RMF Web to render the map.

<img src="docs/images/image%20(5).png" alt="Traffic Editor example" width="350">

- Save `maps/<building_name>/<rmf_map_name>.building.yaml` (for example, `maps/office/L3_pantry.building.yaml`).
- **Do not** add vertices for docks, POIs, or cleaning zones.

Output: `<rmf_map_name>.building.yaml`.

#### 1.1 Adding maps with different orientation and size
For heterogenous fleets, it is highly likely we have a map of a different scale and orientation that we will need ot align with the global map RMF refers to.

- Add the new map as a 2nd layer on top of the reference map. For Lionsbot's maps, set the scale to 0.05 for a good starting point. Adjust the rotation and translation until the new map is relatively close to the original map.

<img src="docs/images/image%20(6).png" alt="Traffic Editor example" width="700">

- Mark matching featuers on both layers and draw constraint pairs. 

<img src="docs/images/image%20(6.1).png" alt="Traffic Editor example" width="100"> 

- Press `Ctrl + T` to align the maps after matching all pairs.

<img src="docs/images/image%20(7).png" alt="Traffic Editor example" width="350"> <img src="docs/images/image%20(8).png" alt="Traffic Editor example" width="350">

- Populate (1) `rotation_degrees`, (2) `scale` (meters per picel), (3) `tx_meters`, and (4) `ty_meters` in `config_<robot_type>.yaml`, at `map_transform.<level_name>.transform_values`. These values can be obtained from layers -> edit (choose the map added).

<img src="docs/images/image%20(9).png" alt="Traffic Editor example" width="350">


### 2. LionsBot API

Provide the LionsBot API with the current `<rmf_map_name>.building.yaml`, `config_<robot_type>.yaml`, and the robot map obtained from the robot. The API adds the named vertices for markers, cleaning zones, and custom paths to the building file and creates or updates `maps/<building_name>/dock_summary.yaml`. When a name already exists, it updates that vertex's position (and a dock's heading) in place, preserving its name, properties, and graph connectivity.

Note: Repeat this API step on the same `<rmf_map_name>.building.yaml` for different robot maps, robot types, or levels.
- For heterogeneous fleets: provide the relevant robot map and `config_<robot_type>.yaml`
- For different levels: change `<level_name>` 

Outputs: updated `<rmf_map_name>.building.yaml` and `dock_summary.yaml`.

### 3. Traffic editor — pass 2

- Reopen the updated `<rmf_map_name>.building.yaml` with the added points.

<img src="docs/images/image%20(8).png" alt="Traffic Editor example" width="700">

- Connect the added vertices (chargers, lifts, docks, cleaning zones, etc.) to the graph with **lanes**.
- For docks and cleaning-zone start points, create a nearby traffic waypoint and connect it with a short lane. Do not place these points directly on a through-traffic lane; this lets robots enter and leave without blocking passing traffic. You can use different graphs for different fleets; remember which `graph_idx` belongs to each fleet.
- Make the lane leading to a dock approximately perpendicular to represent the robot's docking orientation.

- Where practical, position vertices (waypoints, cleaning-zone start points, and docks) slightly clear of walls and other obstacles in Traffic Editor. This provides tolerance for map alignment and RMF coordinate-conversion differences.

<img src="docs/images/image%20(10).png" alt="Traffic Editor example" width="350"> <img src="docs/images/image%20(11).png" alt="Traffic Editor example" width="350"> <img src="docs/images/image%20(12).png" alt="Traffic Editor example" width="350">

- Save the building file.

### 4. Export nav graph

Per the [rmf_traffic_editor README](https://github.com/open-rmf/rmf_traffic_editor):

```bash
ros2 run rmf_building_map_tools building_map_generator nav \
  maps/<building_name>/<rmf_map_name>.building.yaml maps/<building_name>/
```
Output: `<graph_idx>.yaml`, used by the fleet adapter with the corresponding `graph_idx`.


## FAQ and troubleshooting

### Which ROS 2 DDS implementation should I use?

Cyclone DDS is preferred and has been the most reliable option in our experience. The Open-RMF maintainers have similarly reported that Cyclone DDS provided a better experience; see this [issue](https://github.com/open-rmf/rmf_demos/issues/316) for more information.

Set the following in `.env` before starting the stack:

```dotenv
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Ensure the Cyclone DDS ROS package is installed (for Jazzy, `ros-jazzy-rmw-cyclonedds-cpp`) and use the same `ROS_DOMAIN_ID` and DDS implementation in every terminal and container that must communicate.

### How do I follow fleet-adapter Docker logs?

With the local stack (Quick start), from `rmf_deployment_template/devel/lionsbot`:

```bash
docker compose logs -f fleet-adapter-1
```

The logs include every message to and from the LionsBot cloud. To hide the
robot's telemetry, which arrives several times a second:

```bash
docker compose logs -f fleet-adapter-1 | grep -v "WS RECV"
```

With the standalone adapter container in [`docker/`](fleet_adapter/docker/):

```bash
sudo docker logs -f docker-fleet-adapter-1
```

You can also view log files in `/ws/log/`, log files are prefixed `fleet_adapter_debug`.

### `docker compose` says `no configuration file provided: not found`

The command was run from the wrong folder. Run it from
`rmf_deployment_template/devel/lionsbot`, where `docker-compose.yaml` lives.

### The adapter starts, but `Advertised clean zones: []`

The fleet's `dock_summary.yaml` has no cleaning zones, so RMF has nothing to
dispatch. Zones come only from `maps/<site>/dock_summary.yaml`, not from the
nav graph. Regenerate the site files after a cleaning job has completed in
each zone (see the deployment template's site setup guide).

### Tasks on one floor fail after the robot was moved to another floor

This branch handles it automatically. Look for this line in the adapter log:

```text
Robot [...] is on robot map [office_L9] level [L9], not on RMF level [L8] as the adapter believed -- it was probably relocalised by hand. Moved it to RMF level [L9].
```

If you see this instead, the robot's map is not listed in `robot_maps`:

```text
Robot [...] is on robot map [...] level [...], but RMF has it on [...]. That map matches RMF levels [], so the adapter cannot tell which level to move it to.
```

Add that map to the robot's `robot_maps` (with a `map_transform` for its
level) and restart the adapter, or relocalise the robot on a listed map.

Typical symptoms of a robot on the wrong floor are P2P commands rejected with
`UNABLE_TO_PLAN_PATH`, and cleaning that times out because the zone does not
exist on the robot's current map.

### The robot is stuck in the lift after a ride

The adapter could not localise the robot on the new floor. Search the log for
`hot-localize`:

- `could not localize at any of N headings`: the robot is probably not where
  the map transforms put it. Check the cabin waypoint's position on both
  floors, and each floor's `map_transform`.
- `refused hot-localize (... RobotStateNotRight ...)`: the robot rejected the
  command outright, whatever the heading. It must be undocked, idle and free of
  errors.

### The robot drives to its charger as soon as the adapter starts

That is RMF's idle behaviour, not a fault. See
[Everyday operation](#everyday-operation) for `recharge_soc`.

### `401 Unauthorized` from `api.lionsbot.io`

`LIONSBOT_USER` or `LIONSBOT_PASSWORD` in `.env` is wrong, or still the
placeholder. The fleet still registers with RMF, but with no robots.

### How do I clear lingering RMF or fleet-adapter processes?

If a previous launch did not exit cleanly, first check for leftover ROS 2, RMF,
or fleet-adapter processes:

```bash
ps -ef | grep -E '[r]os2 launch|[r]mf_|[f]leet_adapter'
```

Gracefully stop the lingering RMF and fleet-adapter processes with:

```bash
pkill -INT -f 'rmf_|fleet_adapter'
```

Run the check again before restarting the stack. Use `kill <PID>` rather than
`pkill <PID>` when stopping one specific process by its PID.

## Installation and references

- Install ROS 2 Jazzy using the [official ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation.html).
- Install Open-RMF and its dependencies from [open-rmf/rmf](https://github.com/open-rmf/rmf).
- For fleet-adapter integration concepts and APIs, see the [RMF fleet adapter documentation](https://docs.ros.org/en/iron/p/rmf_fleet_adapter/index.html).
- For using traffic-editor, see [the official documentation](https://osrf.github.io/ros2multirobotbook/traffic-editor.html).
- For Traffic Editor workflow and deployment context, see [Scaling Open-RMF from a Test Bench → Lab → Controlled Environment → Production](https://roscon.ros.org/2024/talks/Scaling_Open-RMF_from_a_Test_Bench_%E2%86%92_Lab_%E2%86%92_Controlled_Environment_%E2%86%92_Production.pdf).

## Future improvements

### More targetted error handling 

The adapter currently retries command timeouts / reports `execution.error()` + `finished()` / sends one RMF Web
`AlertRequest` (only when a robot remains docked without charging). Future developers
can map LionsBot vendor error codes to the RMF API that best matches the
condition. Examples include but are not limited to:

| API | Scope | Changes action? | Effect |
| --- | --- | --- | --- |
| `execution.delayed(text)` | Current task event | No | Records a temporary delay and warning log; the event remains active. |
| `execution.blocked(text)` | Current task event | No | Records that progress is blocked and adds a warning log; the event remains active. |
| `execution.error(text)` | Current task event | Only if `finished()` is omitted | Records an error and error log. Calling `finished()` completes the event; omitting it prevents RMF from advancing the event. |
| `update_position(...)` + `replan()` | Robot traffic plan | Yes | Updates RMF with the latest position and requests a new route. |
| `interrupt(labels, callback)` | Whole current task | Yes | Pauses the task and yields robot control until the returned interruption handle is resumed. |
| `set_commission(Commission.decommission())` | Future task assignment | Yes, for future work | Prevents new dispatched/direct tasks and idle behaviour; it does not cancel the active task. |
| `AlertRequest` | RMF Web | No | Creates a stock RMF Web bell/popup alert with acknowledgement; it does not control the robot or task. |

### Network security improvements

Refer to the [Open-RMF deployment template](https://github.com/open-rmf/rmf_deployment_template)
as the production deployment reference. Keep DDS/ROS 2 traffic inside the
trusted RMF network and expose only the RMF Web API gateway to users and
external systems over HTTPS/WSS. The gateway provides the boundary for
authentication and authorization, rather than exposing DDS discovery or ROS 2
todocs/images on the building network.

The template deploys RMF with Kubernetes/k3s and an ingress, Keycloak-based IAM,
and TLS certificate provisioning. We can replace Docker
host networking with isolated container or Kubernetes networking; limit ingress
to ports 80/443; use TLS and authenticated API tokens; and use a bridge such as
Zenoh for fleet adapters that must communicate across untrusted or multicast-
restricted networks. Restrict DDS interfaces and network policies to the RMF
components that actually require DDS communication.


### Multi-level support 

Lift rides, per-floor maps and map following are in place (see
[Multi-level sites and lifts](#multi-level-sites-and-lifts)). Still to do:

- End-to-end validation with a real lift. So far, lift rides have been tested
  with the simulated lift from the deployment template.
- End-to-end validation of the `level_transform` configuration across floors.
- A clean step still runs after RMF's go-to-place step for it has failed,
  which is how RMF itself sequences a task. Failing the whole task in that
  case would give a clearer error.
- The placeholder lanes generated for `office_new` must be redrawn to follow
  real corridors.


### RMF Schedule support

- Compatibility with RMF scheduling features have not tested.
