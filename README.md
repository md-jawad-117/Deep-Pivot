# 🤿 Deep Pivot: Tilt the Thrusters, Thread the Pillars

<p align="center">
<img src="https://img.shields.io/badge/ROS%202-Jazzy-22314e" alt="ROS 2 Jazzy"> <img src="https://img.shields.io/badge/Gazebo-Harmonic%208.11-f58113" alt="Gazebo Harmonic"> <img src="https://img.shields.io/badge/python-3.12-blue" alt="Python"> <img src="https://img.shields.io/badge/vehicle-Tilt--Rotor%20AUV-00b8d4" alt="Tilt-Rotor AUV"> <img src="https://img.shields.io/badge/DOF-5%20from%204%20props-8a2be2" alt="5 DOF"> <img src="https://img.shields.io/badge/control-Potential%20Field-brightgreen" alt="Potential Field"> <img src="https://img.shields.io/badge/buoyancy-Neutral-e10098" alt="Neutral Buoyancy"> <img src="https://img.shields.io/badge/ubuntu-24.04-e95420" alt="Ubuntu 24.04">
</p>

Can four propellers do the job of eight? An underwater vehicle hangs motionless in a swimming pool, costing nothing to stay there. Then all four nacelles swing forward together and it accelerates away, weaves around a pillar, tips them back to vertical to climb two metres, and settles on a waypoint. A moment later a new waypoint appears somewhere else in the pool at a different depth, and it sets off again. It does this forever.

No vertical thrusters. No sway thrusters. Four propellers, each on a nacelle that tilts, doing surge, heave, roll, pitch and yaw between them.

Built around three ideas: **thrust vectoring instead of more thrusters**, so the same four props handle every axis, **buoyancy does the lifting**, so hovering is free and the collision box *is* the buoyancy model, and **every behaviour complaint diagnosed from recorded telemetry**, never from staring at the sim and guessing.
Wait for the GIF to load

![the vehicle flying the course](results/sim.gif)

*Nacelles swung forward for the transit, tipping back towards vertical to trim depth onto the marker.*

---

## 🧩 What this actually is

Two Python nodes and a generated vehicle.

**`tilt_allocator.py`** is the maths. Nacelle `i` produces `T_i · (sin βᵢ, 0, cos βᵢ)`, which is nonlinear in `(T, β)` and cannot be inverted directly. It uses Fossen's extended-thrust formulation: solve instead for the Cartesian components `uₓ = T sin β`, `u_z = T cos β`, which is linear, then recover `T = hypot(uₓ, u_z)` and `β = atan2(uₓ, u_z)`. Eight unknowns for five equations, so the pseudo-inverse takes the minimum-norm,  and therefore minimum-power solution.

**`mission_control.py`** does the flying, at 50 Hz. A 3D potential field: attraction to the goal, repulsion from five known pillars, a soft push off the pool floor, surface and walls. The net force is rotated into the body frame and split into surge and heave, the nose is steered along the horizontal part, and roll and pitch are held level.

---

## 🚀 Step-by-step: build and run

Needs **Ubuntu 24.04**, **ROS 2 Jazzy** and **Gazebo Harmonic**. Nothing is compiled, so the build takes a couple of seconds.

### 1. 🔨 Build it

```bash
git clone https://github.com/md-jawad-117/Deep-Pivot.git
cd Deep-Pivot-Sub

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y   # ros_gz_sim, ros_gz_bridge, rclpy
colcon build
source install/setup.bash
```

Always build from the workspace root, never from inside `src/underwater_sim/`. colcon otherwise creates a nested `build/install/log` in there that shadows the real install, and your changes silently do nothing, the world keeps loading the old file while you wonder why nothing moved. If a change appears to have no effect, check for stray build directories inside the package first.

### 2. 🌊 Watch it fly

Two terminals, both sourced.

```bash
# terminal 1: Gazebo, the pool, and the ros_gz bridge
ros2 launch underwater_sim underwater_sim.launch.py

# terminal 2: the mission
ros2 run underwater_sim mission_control.py
```

The camera chases the vehicle from 1.5 m behind and 0.6 m above, like a racing game.

**Useful overrides**, no rebuild needed:

| Flag | Action | Default |
|---|---|---|
| `gz_args:="-s -r -v 3"` | headless, no window (on the launch) | window |
| `-p max_surge_force_n:=60.0` | faster transit, about 1.2 m/s | `35.0` (0.81 m/s) |
| `-p obstacle_influence_radius_m:=4.0` | give the pillars a wider berth | `3.1` |
| `-p max_avoid_turn_deg:=70.0` | allow a harder swerve | `55.0` |
| `-p hold_time_s:=10.0` | linger longer at each waypoint | `5.0` |
| `-p random_seed:=7` | a different waypoint sequence | `0` |
| `-p camera_follow:=false` | fixed camera instead of chase | chase |


### 3. 📈 Record a run and look at it

```bash
mkdir -p runs && cd runs
ros2 run underwater_sim record_dive.py 300          # WHILE the mission is flying
python3 ../src/underwater_sim/scripts/build_dive_map.py run.csv
xdg-open dive_map.html
```

The recorder listens live, so it must run *during* the mission. A run that was not recorded cannot be recovered afterwards. `build_dive_map.py` is plain Python with no ROS dependency, so you can rebuild the page from an old CSV any time.

What you get is one self-contained HTML file: an orbitable 3D pool with the flown path coloured by depth, numbered waypoint markers, a summary, a clickable list of everything worth flagging, and two linked timelines.

**Press play and watch the run back.** A marker flies the recorded path with a short trail and an arrow showing heading, both timelines track it, and the speed button steps 1x / 2x / 4x / 8x. Playback is driven by wall-clock time rather than samples per frame, so 1x really is real time whatever the run length.

It also tells you things the GUI cannot:


![the 3D dive map](results/path.gif)

*The generated page: the pool, the flown route coloured by depth, numbered waypoints, and the run played back with the timelines tracking it.*


---

## 🗂️ File structure

```
Deep-Pivot/
│
├── README.md                       this file
├── underwater_auv_spec.json        the original brief this was built from
├── results/                        the clips above
│
└── src/underwater_sim/             colcon package, build from the root above
    │
    ├── README.md                   the detailed one: design, and why
    │
    ├── scripts/
    │   ├── tilt_allocator.py       extended-thrust allocation, 5-DOF wrench
    │   │                           to 4 thrusts + 4 nacelle angles
    │   ├── mission_control.py      3D potential field + waypoint mission
    │   ├── record_dive.py          ground-truth CSV recorder, run it live
    │   ├── build_dive_map.py       turn a recorded run into the 3D dive map
    │   └── dive_map_template.html  the map page itself, zero dependencies
    │
    ├── models/
    │   ├── tilt_auv/               the vehicle. GENERATED, see the header
    │
    ├── worlds/underwater_world.sdf pool, pillars, tiles, lighting, chase camera
    ├── launch/underwater_sim.launch.py
    ├── config/bridge.yaml          odometry + clock in, 4 thrusts + 4 angles out
    ├── package.xml
    └── CMakeLists.txt
```

---

## 🐟 The vehicle

Box collision 0.6 × 0.4 × 0.3 m, 72 kg, neutrally buoyant in fresh water. Four ducted thrusters at (±0.34, ±0.31), each on a nacelle that rotates about the body Y axis. Nacelle angle `β` is measured from straight up:

| β | thrust points | gives you |
|---|---|---|
| 0 | straight up | heave |
| +90° | forward | surge |
| −90° | backward | reverse |

| To do this | The nacelles do this |
|---|---|
| Hover | nothing at all, buoyancy holds depth for free |
| Go up / down | all four vertical, positive / negative thrust |
| Go forward | all four tilt to 90° |
| Turn | one side aims forward, the other aims back |
| Climb while cruising | all four to an intermediate angle |
| Pitch / roll | nacelles vertical, thrust differs front/rear or left/right |

**Five of six degrees of freedom are controllable. Sway is not**, because every thrust vector stays in the body XZ plane. The vehicle turns towards where it wants to go rather than strafing, the same trade a torpedo AUV or an aircraft makes, and the reason several of the behaviours below exist.

It self-rights: the centre of mass sits 2 cm below the centre of buoyancy, so weight and buoyancy form a restoring couple of about 14 N·m per radian.

---

## 🔧 Where the tuning lives

Everything has a working default and none of it needs touching for normal use. Listed so that if you *do* want to change behaviour, you know which knob does it.

| What | Where | What it controls |
|---|---|---|
| `max_surge_force_n`, `k_damping` | `mission_control.py` | Speed. Drag-limited by `F = 15u + 20u²`, so 35 N gives 0.81 m/s and 80 N gives 1.44 m/s. Raise `k_attractive` alongside it or the cap is never reached on a short leg. |
| `obstacle_influence_radius_m` | `mission_control.py` | **When** avoidance starts, and the single biggest lever on how close it passes. 3.1 → 0.95 m clearance, 3.5 → 1.23 m, 2.8 → 0.52 m and too close. |
| `max_repulsive_force_n` | `mission_control.py` | Hard cap on obstacle push. Keep it near the vehicle's own thrust authority. Uncapped it peaked at 191 N against a 40 N vehicle and the controller thrashed. |
| `max_avoid_turn_deg` | `mission_control.py` | How far avoidance may swing the nose off the goal bearing. Note it only bites at the peak of the manoeuvre, so it changes the *look* far more than the clearance. |
| `k_vortex`, `obstacle_floor` | `mission_control.py` | The tangential term that breaks a head-on deadlock, and how much repulsion is left when an obstacle is *not* in the way. The floor is what stops the vehicle swerving round a pillar it was going to sail safely past. |
| `heading_hold_radius_m`, `reverse_radius_m`, `terminal_damping` | `mission_control.py` | The endgame. With no sway, refusing to re-aim also refuses to fix a lateral error, so the hold radius has to stay small. Inside `reverse_radius_m` the vehicle may travel tail-first, which is what stops it circling the waypoint. |
| `kp_yaw`, `kd_yaw`, `max_yaw_torque_nm`, `max_yaw_rate_demand` | `mission_control.py` | The heading loop. The rate demand caps how fast the *setpoint* may move, not the vehicle; keep it near the turn rate the torque can actually sustain or the setpoint runs away and the torque pins at its limit. |
| `MAX_TILT_RATE` | `tilt_allocator.py` | How fast the nacelles slew, 8.0 rad/s = 458 °/s. Slow nacelles were the real cause of wallowing turns: the vehicle could not vector its thrust fast enough to establish the rotation. Module constant, needs a rebuild. |
| `MAX_THRUST_N` + `max_thrust_cmd` | `tilt_allocator.py` + `model.sdf` | Per-thruster ceiling, 25 N. **Must be changed together** or the allocator and the plugin disagree about the vehicle. |
| Hull mass, collision box | `model.sdf` | The box volume *is* the buoyancy model: 0.072 m³ of displaced water = 72 kg = the hull mass, which is why hovering is free. Change one without the other and the vehicle sinks or surfaces forever. |
| Pillar positions | `underwater_world.sdf` **and** `OBSTACLES` | There are no sensors. A pillar that exists in the world but not in that list is one the vehicle will fly straight through. |

---
