# F1TENTH Final Project: Reactive Follow-the-Gap Controller on Sepang

**Course:** Autonomous Vehicles
**Student:** Sanjali Roka Magar
**Track:** Sepang
**Platform:** Ubuntu 22.04, ROS 2 Humble, F1TENTH simulator (`f1tenth_gym_ros`)

This repository follows the layout of the course repository (<https://github.com/widegonz/F1Tenth-Repository>) and adds my final project: an individual reactive **Follow-the-Gap** controller, tested in two challenges on the Sepang track.

![Sepang map](src/f1tenth_gym_ros/maps/Sepang_map.png)

*The Sepang map used in the simulator (2000 x 2000 pixels, 0.05944 m per pixel).*

---

## 1. Repository structure

```
sanjali-final-repository/
├── README.md                      # this file
├── Laboratories/                  # course exercises (from the course repository)
├── img/                           # images
├── src/
│   ├── controllers/               # course controller templates
│   ├── f1tenth_gym_ros/           # simulator package
│   │   ├── config/sim.yaml        #   map path, number of cars, start poses
│   │   └── maps/                  #   Sepang_map.png / Sepang_map.yaml and the other maps
│   ├── path_planning/
│   └── waypoints/
├── final_project/
│   ├── static_challenge/          # Challenge 1: 5 static obstacles
│   │   ├── follow_the_gap.py
│   │   ├── draw_static_obstacles.py
│   │   ├── lap_times.csv
│   │   ├── rosbag_analysis/
│   │   └── README.md
│   ├── dynamic_challenge/         # Challenge 2: 3 extra robots
│   │   ├── follow_the_gap.py
│   │   ├── opponents/             #   controllers of the 3 other robots
│   │   ├── gym_bridge_4cars.py    #   bridge that supports 4 cars
│   │   ├── sim_4cars.yaml
│   │   ├── set_4cars.py
│   │   ├── rosbag_analysis/
│   │   └── README.md
│   └── tools/                     # scripts to analyse a rosbag
└── videos/                        # links to the evidence videos
```

---

## 2. Installation

1. Install the simulator by following the course repository tutorial.
2. Clone this repository and set `map_path` in `src/f1tenth_gym_ros/config/sim.yaml` to your own home folder, pointing at `.../maps/Sepang_map`.
3. Build. The simulator reads `install/`, not `src/`, so rebuild after every config change:

```bash
cd ~/sanjali-final-repository
colcon build --packages-select f1tenth_gym_ros
source install/setup.bash
```

4. If the simulator crashes with `numpy.core.multiarray failed to import`: `pip3 install "numpy<2"`.

Run these two lines in **every** terminal before any ROS command:

```bash
source /opt/ros/humble/setup.bash
source ~/sanjali-final-repository/install/setup.bash
```

---

## 3. Approach: Follow-the-Gap

Follow-the-Gap needs no localization and no planned path. At every LiDAR scan:

1. **Preprocess the scan.** Replace `NaN`/`inf`, cap the range at 5 m, smooth with a 5-beam moving average.
2. **Limit the field of view** to ±80° in front of the car.
3. **Find the closest point** and zero out a **safety bubble** around it (0.35 m), because it is the biggest collision risk.
4. **Find the largest gap.** A beam is free if it sees farther than `min_gap_range` (0.9 m). The longest run of free beams is the gap.
5. **Choose the target.** Aim at the deepest point of the gap, weighted toward its centre (Hanning window), which avoids the wobble of aiming at the exact middle.
6. **Smooth the steering:** `steer = alpha * raw + (1 - alpha) * prev_steer`, with `alpha = 0.35`.
7. **Choose the speed** as the minimum of a steering-based limit (sharper turn, slower) and a limit proportional to the free distance straight ahead (±10°).

The controller runs at about 40 Hz although the simulator publishes scans at 250 Hz.

| Parameter | Value | Meaning |
|---|---|---|
| `max_range` | 5.0 m | LiDAR values are capped here |
| `bubble_radius` | 0.35 m | Safety bubble around the closest point |
| `fov` | ±80° | Field of view used |
| `min_gap_range` | 0.9 m | A beam is free if it sees farther than this |
| `max_steer` | 0.4189 rad | Steering limit (about 24°) |
| `alpha` | 0.35 | Steering smoothing |

---

## 4. Lap counter and lap timer

The start line is an invisible line through the start pose `(9.23, 0.79)`, perpendicular to the start heading (-3.06 rad).

- The odometry position from `/ego_racecar/odom` is projected onto the start heading: `s` is the distance along it, `l` the sideways distance.
- A lap is counted when `s` goes from negative to positive, `|l| < 12 m`, the car has first moved more than 15 m away, and at least 100 s have passed since the last lap.
- The lap time is the time between two crossings. Each lap is printed and saved to `lap_times.csv`:

```
LAP 3/10 | time: 146.40 s | best: 145.95 s
```

**Lesson from the rosbag analysis.** Near the start, a second part of the track runs parallel about 8 m to the side. In one recording the counter fired on both parts, producing false laps of about 48 s between real laps of about 146 s. I found this by listing every start-line crossing (`final_project/tools/crossings.py`) and fixed it with the 100 s minimum lap time.

---

## 5. Challenge 1: static obstacles

Five 0.5 m obstacles are drawn on points of the track. See `final_project/static_challenge/README.md` for the run commands, the evidence and the result.

## 6. Challenge 2: dynamic obstacles

The standard simulator bridge supports only 2 cars, so I modified `gym_bridge.py` to support 4 (my car plus 3 opponents). The opponents start 5 m, 10 m and 15 m ahead of my car, each running its own Follow-the-Gap at a lower speed (`speed = FACTOR * min(v_steer, v_front)`). See `final_project/dynamic_challenge/README.md`.

| Robot | Drive topic | Scan topic | Odometry topic |
|---|---|---|---|
| Mine | `/drive` | `/scan` | `/ego_racecar/odom` |
| Opponent 1 | `/opp_drive` | `/opp_scan` | `/opp_racecar/odom` |
| Opponent 2 | `/opp2_drive` | `/opp2_scan` | `/opp2_racecar/odom` |
| Opponent 3 | `/opp3_drive` | `/opp3_scan` | `/opp3_racecar/odom` |

**Overtaking (experimental).** When a robot is closer than 4 m ahead and the car drives straight, it compares the free space on its left and right, leans toward the more open side for about 2.5 s, and limits its speed to 3 m/s. It is a simple extension of Follow-the-Gap, not a planned overtake, and it is not reliable on narrow sections.

---

## 7. Recording and analysing a rosbag

```bash
mkdir -p ~/f1tenth_bags/dynamic_challenge && cd ~/f1tenth_bags/dynamic_challenge
ros2 bag record -a -o f1tenth_run_01
ros2 bag info f1tenth_run_01
ros2 bag play f1tenth_run_01 --rate 0.5
```

`-a` records every topic and makes very large files, so check free disk space first (`df -h ~`). Rosbags are not stored in this repository.

```bash
python3 final_project/tools/show_bag.py  ~/f1tenth_bags/<bag>   # path, speed, lap count (PNG)
python3 final_project/tools/crossings.py ~/f1tenth_bags/<bag>   # every start-line crossing
python3 final_project/tools/bag_speed.py ~/f1tenth_bags/<bag>   # max / average speed per robot
```

---

## 8. Results

> Fill in with numbers confirmed by the rosbag. Do not report laps the bag does not show.

| Challenge | Laps completed | Collisions | Best lap | Average lap |
|---|---|---|---|---|
| Static obstacles | _ | _ | _ s | _ s |
| Dynamic obstacles | _ | _ | _ s | _ s |

Videos and rosbags: see `videos/EVIDENCE.md` and the README of each challenge.

---

## 9. Troubleshooting

| Problem | Cause and fix |
|---|---|
| `Package 'f1tenth_gym_ros' not found` | The workspace is not sourced. Run the two `source` lines. |
| Cars do not move | The simulator waits for a drive command from **every** car. Each of `/drive`, `/opp_drive`, `/opp2_drive`, `/opp3_drive` needs `Publisher count: 1`. |
| Car stays at (0, 0) | The start pose is not on the track. Fix `sx`, `sy`, `stheta` in `sim.yaml` and rebuild. |
| Config change has no effect | The simulator reads `install/`. Run `colcon build` again. |
| Only 2 vehicles in RViz | Only my car and opponent 1 have a model. Add `/opp_markers` as a MarkerArray for the others. |
| `ros2 bag` says the disk is full | Free disk space or record selected topics. |
| A car stops after touching another | A collision stops the car in the simulator. Restart the simulator. |

---

## 10. Limitations

- Follow-the-Gap is reactive, follows no racing line, and is slower than a planner-based controller.
- Overtaking is not planned and may fail in narrow sections or corners.
- Collisions are detected only by watching the run. The controller does not detect a crash.
- The static-challenge rosbag was recorded with an earlier controller version, and its printed lap count was higher than the real number of laps (see section 4).
