# 🤖 LiDAR SLAM Simulator

> An interactive, educational 2D LiDAR SLAM (Simultaneous Localization and Mapping) simulator built with Python and Pygame. Designed for students, robotics engineers, and researchers to understand how real LiDAR sensors work — without needing any hardware.

![Python](https://img.shields.io/badge/Python-3.8%2B-blue?logo=python)
![Pygame](https://img.shields.io/badge/Pygame-2.0%2B-green)
![NumPy](https://img.shields.io/badge/NumPy-1.21%2B-orange)
![License](https://img.shields.io/badge/License-MIT-yellow)
![Education](https://img.shields.io/badge/Purpose-Education-purple)

---

## 📋 Table of Contents

- [What is LiDAR SLAM?](#what-is-lidar-slam)
- [Features](#features)
- [Screenshots](#screenshots)
- [Installation](#installation)
- [Quick Start](#quick-start)
- [Controls & Tools](#controls--tools)
- [Right Panel — Live Parameters](#right-panel--live-parameters)
- [How the Algorithms Work](#how-the-algorithms-work)
- [Project Structure](#project-structure)
- [Educational Use Cases](#educational-use-cases)
- [Concepts You Will Learn](#concepts-you-will-learn)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## 🎯 What is LiDAR SLAM?

**LiDAR** (Light Detection And Ranging) is a sensor that fires laser pulses in many directions and measures how long each pulse takes to return. From this it calculates precise distances to surrounding objects.

**SLAM** (Simultaneous Localization And Mapping) solves two problems at once:
- **Mapping** — building a map of an unknown environment
- **Localization** — figuring out where the robot is within that map

This simulator lets you see every step of the process in real time — the laser rays, the occupancy grid building, the path planning, and the proximity safety zones.

---

## ✨ Features

### 🔦 LiDAR Sensor Simulation
- **360° rotating scan** at configurable Hz (1–30 scans/second)
- **Configurable FOV** (Field of View) from 10° to 360°
- **Adjustable ray count** (60 to 360 rays per scan)
- **Max range slider** (2 m to 15 m)
- **Live 360° distance array** displayed as a colour-coded strip
- Real-time ray casting using analytic geometry (no physics engine)

### 🗺️ Occupancy Grid Mapping
- 8 cm resolution grid covering 18 m × 18 m world
- **Bresenham ray tracing** marks every cell along each ray as FREE
- Hit endpoints marked as OCCUPIED
- Unknown/unscanned cells remain grey
- Map updates at every scan tick

### 🧭 A\* Pathfinding with Obstacle Inflation
- **Morphological grid inflation** — expands obstacles by robot radius before planning
- Circular (not square) inflation kernel for accurate clearance
- **Three-attempt strategy**:
  1. Full robot radius clearance
  2. Half radius (narrow gap fallback)
  3. Zero radius (geometric-only, with warning)
- **Real-time replanning** if an obstacle appears on the current path

### 🚨 Proximity Safety Zones
- **Green zone** — safe approach distance (configurable)
- **Yellow zone** — warning, slow down
- **Red zone** — danger, robot stops automatically
- Zones visualised as coloured arcs in the FOV direction
- Distance bar above robot shows exact forward clearance
- Manual keyboard movement blocked when entering red zone

### 🏗️ Full Scene Editor
| Tool | Action |
|------|--------|
| **Navigate** | Move robot with arrow keys |
| **Circle** | Click to place a circular obstacle |
| **Box** | Click to place a rectangular obstacle |
| **Wall** | Click + drag to draw a wall segment |
| **Move** | Drag any obstacle to a new position |
| **Resize** | Drag obstacle edge to change size |
| **Delete** | Click to remove obstacle or wall |
| **Go To** | Click destination — robot finds and follows path |
| **Room Size** | Drag corner handles to resize the room |

### 💾 Map Save / Load / SLAM Calibration
- Save the full occupancy grid + scan poses to `lidar_map.json`
- Load a previously saved map
- **Calibration mode** — robot spins 360°, collects scan snapshots, matches against saved poses using ray-agreement scoring
- Displays match percentage and estimated position
- Accept match to teleport robot to localized position

---

## 📸 Screenshots

```
┌─────────────────────────────────────────────────────────────────┐
│ Navigate │ Circle │ Box │ Wall │ Move │ Resize │ Delete │ Go To │
├──────────────────────────────────────┬──────────────────────────┤
│                                      │ 360° distance matrix     │
│         SCENE CANVAS                 │ ══════════════════════   │
│                                      │ LiDAR range      8.0 m   │
│   [green zone arc]                   │ Rays / scan        360   │
│    [yellow zone arc]                 │ FOV               360°   │
│     [RED zone arc]                   │ Scan Hz             10   │
│      ● Robot (orange)                │ Robot radius      0.25   │
│       ↑ heading arrow                │ Move speed        0.08   │
│                                      │                          │
│   ●  ●  □  ●  (obstacles)            │ Zone: Green        3.0   │
│                                      │ Zone: Yellow       1.5   │
│   ══ teal dots = LiDAR hits ══       │ Zone: Red          0.6   │
│   ── orange line = A* path ──        │                          │
│    + red cross = goal marker         │ Scan #           1042    │
│                                      │ Hits              360    │
│   [occupancy grid fills as           │ Fwd dist        1.23m    │
│    robot moves and scans]            │ Zone             WARN    │
└──────────────────────────────────────┴──────────────────────────┘
```

---

## 🚀 Installation

### Requirements

| Package | Version | Purpose |
|---------|---------|---------|
| Python  | 3.8+    | Runtime |
| pygame  | 2.0+    | Window, rendering, input |
| numpy   | 1.21+   | Grid arrays, math |

### Install dependencies

```bash
pip install pygame numpy
```

### Clone and run

```bash
git clone https://github.com/YOUR_USERNAME/lidar-slam-simulator.git
cd lidar-slam-simulator
python lidar_slam_ui.py
```

---

## ⚡ Quick Start

1. **Run the simulator**
   ```bash
   python lidar_slam_ui.py
   ```

2. **Drive the robot** — press `Navigate` button → use `Arrow keys` or `WASD`

3. **Watch the map build** — the occupancy grid fills in as the LiDAR scans

4. **Add obstacles** — click `Circle` or `Box` → click anywhere on the scene

5. **Navigate to a point** — click `Go To` → click a destination on the map

6. **Save your map** — click `Save Map` → file saved as `lidar_map.json`

7. **Calibrate position** — click `Calibrate` → robot spins and finds itself on the map

---

## 🎮 Controls & Tools

### Toolbar Buttons (click to activate)

| Button | Colour | What it does |
|--------|--------|--------------|
| **Navigate** | Green | Active tool for driving. Use arrow keys / WASD to move, Q/E to rotate |
| **Circle** | Orange | Click anywhere on scene to place a circle obstacle |
| **Box** | Orange | Click anywhere on scene to place a box obstacle |
| **Wall** | Orange-red | Click and drag to draw a custom wall segment |
| **Move** | Yellow | Click an obstacle then drag it to a new position |
| **Resize** | Yellow | Click an obstacle then drag to change its dimensions |
| **Delete** | Red | Click any obstacle or wall to remove it |
| **Go To** | Amber | Click a target position; robot computes A\* path and follows it |
| **Record** | Red | Toggle ON to store scan poses for later SLAM calibration |
| **Save Map** | Teal | Save current map and scan poses to `lidar_map.json` |
| **Load Map** | Blue | Load a previously saved map |
| **Calibrate** | Purple | Robot spins 360° and matches against saved map to find its position |
| **Clear Map** | Red | Wipe the occupancy grid (keep obstacles and walls) |
| **Room Size** | Blue-grey | Drag the 4 orange handles on room edges to resize the room |

### Keyboard (in Navigate mode)

| Key | Action |
|-----|--------|
| `↑` / `W` | Move forward |
| `↓` / `S` | Move backward |
| `←` / `A` | Rotate left |
| `→` / `D` | Rotate right |
| `Q` | Rotate left (alternative) |
| `E` | Rotate right (alternative) |
| `ESC` | Quit |
| `ENTER` | Accept calibration match → teleport to localized position |

### Mouse in Scene

| Action | Tool active | Result |
|--------|-------------|--------|
| Left click | Circle | Drop circle obstacle |
| Left click | Box | Drop box obstacle |
| Left click + drag | Wall | Draw wall segment |
| Left click + drag | Move | Move obstacle |
| Left click + drag | Resize | Resize obstacle |
| Left click | Delete | Remove obstacle/wall |
| Left click | Go To | Set navigation goal |
| Left click + drag | Room Size | Drag corner handle |
| Hover | Any | Shows world coordinates at cursor |

---

## 🎚️ Right Panel — Live Parameters

All sliders update the simulation instantly — no restart needed.

| Slider | Range | Default | Effect |
|--------|-------|---------|--------|
| **LiDAR range** | 2–15 m | 8.0 m | Maximum detection distance of the sensor |
| **Rays / scan** | 60–360 | 360 | Number of laser rays per rotation |
| **FOV** | 10°–360° | 360° | Field of view arc. 360° = omnidirectional. 90° = forward cone |
| **Scan Hz** | 1–30 | 10 | How many full scans per second |
| **Robot radius** | 0.1–1.0 m | 0.25 m | Physical size of robot — affects path clearance |
| **Move speed** | 0.02–0.3 m | 0.08 m | Distance moved per key tick |
| **New circle r** | 0.1–2.0 m | 0.5 m | Radius of next circle obstacle to be placed |
| **New box W** | 0.3–4.0 m | 1.2 m | Width of next box obstacle to be placed |
| **New box H** | 0.3–4.0 m | 0.8 m | Height of next box obstacle to be placed |
| **Zone: Green** | 0.5–8.0 m | 3.0 m | Outer safe-distance threshold |
| **Zone: Yellow** | 0.3–5.0 m | 1.5 m | Warning threshold |
| **Zone: Red** | 0.1–3.0 m | 0.6 m | Danger threshold — robot stops automatically |

---

## ⚙️ How the Algorithms Work

### 1. Ray Casting (Time-of-Flight Simulation)

Each laser ray is cast analytically against all wall segments and obstacle geometries:

```
distance = cast_ray(origin, direction)
x_hit = origin_x + distance × cos(angle)
y_hit = origin_y + distance × sin(angle)
```

Three intersection tests are used:
- `ray_vs_segment` — for walls (parametric line-line intersection)
- `ray_vs_circle` — for circular obstacles (quadratic formula)
- `ray_vs_box` — for rectangular obstacles (4 segment tests)

### 2. Occupancy Grid Update (Bresenham Ray Tracing)

For each LiDAR hit:
1. Trace a Bresenham line from robot cell → hit cell
2. Mark every cell along that line as **FREE**
3. Mark the endpoint cell as **OCCUPIED**

This is the standard inverse sensor model used in real robotics.

### 3. A\* Pathfinding with Morphological Inflation

Before planning, the occupancy grid is inflated:
```
blocked_mask = morphological_dilation(OCC_cells, radius = robot_r / cell_size)
```

A circular kernel is used (not square) so diagonal clearance is correct.
The A\* search then treats any inflated cell as impassable.

**Three attempts** are made before declaring a goal unreachable:
1. Full robot radius inflation
2. Half radius inflation (squeeze through narrower gap)
3. Zero inflation (pure geometry, warns of tight fit)

### 4. Proximity Zone Detection

Every scan tick, the minimum distance within the forward FOV arc is computed:
```python
fwd_dists = [d for i, d in distances if abs(local_angle(i)) <= fov/2]
closest = min(fwd_dists)
```

Zone classification:
- `closest > green_threshold` → SAFE
- `closest <= green_threshold` → GREEN zone
- `closest <= yellow_threshold` → YELLOW zone (warning)
- `closest <= red_threshold` → RED zone (movement blocked)

### 5. SLAM Calibration (Scan Matching)

During calibration the robot spins 360° over 180 ticks (2°/tick), collecting scan snapshots. Each snapshot is compared against every saved pose:

```
score = count(|measured[i] - expected[i]| < 0.25m) / total_rays
```

Where `expected[i]` is computed by ray-casting from the candidate pose in the saved map. If `score >= 80%`, the position is accepted as a match.

---

## 📁 Project Structure

```
lidar-slam-simulator/
│
├── lidar_slam_ui.py          # Main simulator — everything in one file
├── lidar_map.json            # Auto-generated when you Save Map
├── README.md                 # This file
├── docs/
│   └── LiDAR_SLAM_Guide.pdf  # Full educational PDF guide
└── assets/
    └── (screenshots here)
```

### Code Architecture (inside `lidar_slam_ui.py`)

```
lidar_slam_ui.py
│
├── Math helpers              ray_seg, ray_circle, ray_box, bresenham, lerp_c
│
├── OccGrid                   Occupancy grid: update, w2c, c2w, clone, save/load
│
├── _inflate_grid()           Morphological dilation for A* clearance
├── astar()                   A* pathfinder on inflated occupancy grid
│
├── Button                    Clickable toolbar button widget
├── Slider                    Draggable parameter slider widget
│
├── CircleOb / BoxOb          Obstacle classes: raycast, hit-test, draw
│
└── App                       Main application class
    ├── _build_ui()           Creates all buttons and sliders
    ├── _cast()               Single ray cast
    ├── _do_scan()            Full scan: rays + grid update + closest_fwd
    ├── _set_goal()           3-attempt A* pathfinding
    ├── _follow_path()        Waypoint follower with real-time guard
    ├── _start_calib()        Begin calibration spin
    ├── _run_localize()       Scan match against saved poses
    ├── _draw_scene()         Scene canvas drawing
    ├── _draw_matrix()        360° distance strip
    ├── _draw_panel()         Right panel: sliders + stats
    ├── _handle_events()      Event loop
    └── run()                 Main loop (60 FPS render, 10 Hz scan)
```

---

## 📚 Educational Use Cases

### For Students

| Topic | What to do in the simulator |
|-------|-----------------------------|
| **Polar coordinates** | Hover over the scene — watch x,y coords update from r,θ |
| **Bresenham algorithm** | Enable Record, move robot, watch the green free-space fill |
| **Occupancy grids** | See how unknown→free→occupied transitions work |
| **A\* algorithm** | Set a Go To goal with obstacles in the way |
| **Scan matching** | Record a map, load it, calibrate — see the match % |
| **FOV effects** | Reduce FOV to 90° and observe blind spots in the map |
| **Robot radius & path clearance** | Increase robot radius and see how paths avoid tight gaps |

### For Robotics Labs

- Demonstrate why robot radius matters for path planning
- Show SLAM calibration drift and correction
- Compare full 360° vs narrow FOV mapping strategies
- Illustrate why safety zones are important in real systems

### For Teachers

Use as a live demo to explain:
1. Time-of-flight ranging
2. The inverse sensor model
3. Simultaneous localization and mapping
4. Potential field / zone-based safety

---

## 🧠 Concepts You Will Learn

| Concept | Implemented in |
|---------|---------------|
| Time-of-flight distance measurement | `_cast()` function |
| Polar → Cartesian conversion | `_do_scan()` scan loop |
| Bresenham line algorithm | `bresenham()` function |
| Inverse sensor model | `OccGrid.update()` |
| Morphological dilation | `_inflate_grid()` |
| A\* graph search | `astar()` function |
| Scan-to-map matching | `_score()` + `_run_localize()` |
| Proximity zone safety | `closest_fwd` + zone arc drawing |
| Coordinate frame transforms | `w2s()` / `s2w()` |

---

## 🗺️ Roadmap

- [ ] Particle filter localization (Monte Carlo)
- [ ] Loop closure detection
- [ ] Export map as PNG image
- [ ] CSV export of scan data (for MATLAB/Python analysis)
- [ ] Multiple robots
- [ ] 3D elevation map (2.5D)
- [ ] ROS2 bridge (publish `/scan` topic)
- [ ] Simulated sensor noise model slider

---

## 🤝 Contributing

Pull requests are welcome! For major changes, please open an issue first.

1. Fork the repository
2. Create your feature branch (`git checkout -b feature/my-feature`)
3. Commit your changes (`git commit -m 'Add my feature'`)
4. Push to the branch (`git push origin feature/my-feature`)
5. Open a Pull Request

---

## 📄 License

MIT License — free to use for education, research, and personal projects.

---

## 👨‍💻 Author

Built as an educational robotics tool for learning LiDAR, SLAM, and autonomous navigation concepts from first principles.

---

## 🙏 Acknowledgements

- Pygame community for the rendering framework
- Sebastian Thrun's *Probabilistic Robotics* for occupancy grid theory
- Peter Hart, Nils Nilsson, and Bertram Raphael for the A\* algorithm (1968)
