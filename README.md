# F1TENTH Final Project: Reactive Follow-the-Gap Controller on Sepang

**Course:** Autonomous Vehicles
**Student:** Sanjali Roka Magar
**Track:** Sepang
**Platform:** Ubuntu 22.04, ROS 2 Humble, F1TENTH simulator (`f1tenth_gym_ros`)

This repository follows the layout of the course repository (<https://github.com/widegonz/F1Tenth-Repository>) and adds my final project: an individual reactive **Follow-the-Gap** controller, tested in two challenges on the Sepang track.

## Evidence: videos, rosbags and results

| Challenge | Video | Rosbag | 
|---|---|---|---|
| Challenge 1: 5 static obstacles | [Watch the video](https://youtu.be/raXzAPs4D4o) |
LINK) | [`final_project/static_challenge/`](final_project/static_challenge/) |
Challenge 2: 3 extra robots | [Watch the video](https://youtu.be/TAmo7gat6jg
| [Download the rosbag](DYNAMIC_ROSBAG_LINK) | [`final_project/dynamic_challenge/`](final_project/dynamic_challenge/) |

The videos and rosbags are too large for GitHub (a file limit of 100 MB), so they are hosted online and linked above. To replay a rosbag: unzip it, then run `ros2 bag info <folder>` and `ros2 bag play <folder>`. The analysis of each rosbag (bag info, start-line crossings, path and speed plot) is in the `rosbag_analysis/` folder of each challenge.
https://drive.google.com/drive/folders/1_3dMiUADI4ludajG2XXVX95U1QFukRDY?usp=drive_link
---

## 1. The Sepang map
<img width="829" height="766" alt="Screenshot from 2026-11-23 20-59-13" src="https://github.com/user-attachments/assets/0fa93e05-0cc3-4d3e-bc8e-3fe6ef0da15b" />

![Sepang map](img/Sepang_map.png)

*The Sepang track used in the simulator. The black lines are the walls and the white ribbon between them is the lane.*

Sepang is the track assigned to my group (the course provides Catalunya, Sakhir, Sepang, Zandvoort and SaoPaulo). The simulator loads it from two files placed in `src/f1tenth_gym_ros/maps/`: the image `Sepang_map.png` and the description file `Sepang_map.yaml`. The line `map_path` in `src/f1tenth_gym_ros/config/sim.yaml` points to them without the file extension.

### Map parameters (`Sepang_map.yaml`)

| Parameter | Value | Meaning |
|---|---|---|
| `image` | `Sepang_map.png` | Picture of the track, 2000 x 2000 pixels |
| `resolution` | 0.05944 m/pixel | One pixel is about 6 cm, so the map covers about 118.9 m x 118.9 m |
| `origin` | (-66.15, -58.74) m | Position of the lower-left pixel in the `map` frame. The map spans x from -66.2 to 52.7 m and y from -58.7 to 60.1 m |
| `negate` | 0 | Dark pixels are obstacles, light pixels are free |
| `occupied_thresh` | 0.45 | A pixel above this occupancy value counts as a wall |
| `free_thresh` | 0.196 | A pixel below this value counts as free space |

To convert a point `(x, y)` in metres to a pixel (`H` = 2000 is the image height), my scripts use:

```
col = (x - origin_x) / resolution
row = (H - 1) - (y - origin_y) / resolution
```

### What the track looks like

- It is a closed circuit with **long straights**, **a tight hairpin** at the end of the long middle straight, a second hairpin-like turn on the left, and several medium-speed curves, including a long diagonal section along the top.
- **The lane is narrow:** about **2.5 m wide** on the start straight (measured from the map between the two wall lines), and about 2.4 m near the first static obstacle.
- **A lap is about 550 m** (estimated from the path my car drove) and takes about **146 s** at the speeds used in the static challenge (from the rosbag).
- **The start** is on the long straight at `(9.23, 0.79)` m, heading -3.06 rad (toward negative x).
- **Two parts of the track run side by side near the start:** at the start x position there are two lanes about 8 m apart (y = 0.79 and y = -7.59). The area between them is also free space in the image.

### Static obstacle positions

The 5 obstacles of the static challenge are 0.5 m squares drawn on points that the car drove through:

| # | x (m) | y (m) |
|---|---|---|
| 1 | -42.69 | -3.59 |
| 2 | -5.86 | 33.30 |
| 3 | 20.77 | -11.42 |
| 4 | -43.36 | -26.01 |
| 5 | 16.79 | 1.77 |

### Why this map matters for the controller
Step 2: draw the obstacles on the map

draw_static_obstacles.py draws a 0.5 m x 0.5 m black square at each point and saves a new image, so the clean map is never overwritten. It uses the pixel formula from section 1. The map reader needs a .yaml with the same name, so copy it and change the image name:


Step 4: test one lap before recording

Watch one lap with no recording. The car must pass all 5 obstacles and the terminal must print LAP 1/10. If it hits one, note which one and tune before the real run (see the table below).

Step 5: the 10-lap run
Start the screen recording with RViz and the terminal side by side, so the car, the LAP n/10 lines and the lap times are visible.
Start the rosbag, then the simulator, then the controller (section 8).
Do not click anything in RViz while it runs. After lap 10 the controller prints FINISHED and stops the car.
Keep lap_times.csv, because the next run overwrites it.
Check the rosbag with final_project/tools/crossings.py, so the number of laps you report is the number the bag shows.

A run counts only if the car never touches an obstacle or a wall. If it crashes, restart from lap 1.
1. **The map contains only wall lines.** The area outside the track is also white (free) in the image, so a pixel being "free" does not mean it is on the track. My first obstacle placement used this test and put obstacles outside the lane. I fixed it by placing them on points the car had really driven through.
2. **The narrow lane limits the safety settings.** A 0.45 m bubble and a 1.5 m gap threshold made the car stop in front of obstacle 1, so I use 0.35 m and 0.9 m.
3. **The parallel lanes confuse a start-line lap counter.** The counter fired on both lanes in one recording and produced false laps. I fixed it with a minimum lap time (section 5).
4. **The hairpins** are the reason the controller slows down when the steering angle is large.

---

## 2. Repository structure

```
sanjali-final-repository/
├── README.md                      # this file
├── Laboratories/                  # course exercises (from the course repository)
├── img/                           # images used in this README (Sepang_map.png, four_vehicle.png)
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

## 3. Installation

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

## 4. Approach: Follow-the-Gap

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

## 5. Lap counter and lap timer

The start line is an invisible line through the start pose `(9.23, 0.79)`, perpendicular to the start heading (-3.06 rad).

- The odometry position from `/ego_racecar/odom` is projected onto the start heading: `s` is the distance along it, `l` the sideways distance.
- A lap is counted when `s` goes from negative to positive, `|l| < 12 m`, the car has first moved more than 15 m away, and at least 100 s have passed since the last lap.
- The lap time is the time between two crossings. Each lap is printed and saved to `lap_times.csv`:

```
LAP 3/10 | time: 146.40 s | best: 145.95 s
```

**Lesson from the rosbag analysis.** Near the start, a second part of the track runs parallel about 8 m to the side. In one recording the counter fired on both parts, producing false laps of about 48 s between real laps of about 146 s. I found this by listing every start-line crossing (`final_project/tools/crossings.py`) and fixed it with the 100 s minimum lap time.

---

## 6. Challenge 1: static obstacles

Five 0.5 m obstacles are drawn on points of the track. See `final_project/static_challenge/README.md` for the run commands, the evidence and the result.

**How to run (Static Obstacles):**

```bash
# Terminal 1: Launch the simulator with Sepang map
source /opt/ros/humble/setup.bash
source ~/sanjali-final-repository/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py

# Terminal 2: Run the Follow-the-Gap controller
source /opt/ros/humble/setup.bash
source ~/sanjali-final-repository/install/setup.bash
ros2 run controllers gap_node

# Terminal 3 (optional): Run the lap timer
source /opt/ros/humble/setup.bash
source ~/sanjali-final-repository/install/setup.bash
ros2 run controllers lap_timer_node
```

## 7. Challenge 2: dynamic obstacles

The standard simulator bridge supports only 2 cars, so I modified `gym_bridge.py` to support 4 (my car plus 3 opponents). The opponents start 5 m, 10 m and 15 m ahead of my car, each running its own Follow-the-Gap at a lower speed (`speed = FACTOR * min(v_steer, v_front)`). See `final_project/dynamic_challenge/README.md`.

**How to run (Dynamic Obstacles - 4 cars):**

```bash
# Terminal 1: Launch the 4-car simulator
source /opt/ros/humble/setup.bash
source ~/sanjali-final-repository/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py

# Terminal 2: Run your ego controller
source /opt/ros/humble/setup.bash
source ~/sanjali-final-repository/install/setup.bash
ros2 run controllers competition_node

# Terminal 3, 4, 5: Run the 3 opponent controllers
ros2 run controllers opp_controller_node --ros-args -p opp_id:=1
ros2 run controllers opp_controller_node --ros-args -p opp_id:=2
ros2 run controllers opp_controller_node --ros-args -p opp_id:=3
```

![Four vehicles at the start](img)<img width="1213" height="744" alt="four vehicle" src="https://github.com/user-attachments/assets/8fca3117-d7b9-4d97-8a50-5c4ea5d7bede" />


*The 4-car start in RViz: my car (small car model, at the rear) and the three opponents (red, blue and yellow boxes) ahead of it in the lane.*

| Robot | Drive topic | Scan topic | Odometry topic |
|---|---|---|---|
| Mine | `/drive` | `/scan` | `/ego_racecar/odom` |
| Opponent 1 | `/opp_drive` | `/opp_scan` | `/opp_racecar/odom` |
| Opponent 2 | `/opp2_drive` | `/opp2_scan` | `/opp2_racecar/odom` |
| Opponent 3 | `/opp3_drive` | `/opp3_scan` | `/opp3_racecar/odom` |

**Overtaking (experimental).** When a robot is closer than 4 m ahead and the car drives straight, it compares the free space on its left and right, leans toward the more open side for about 2.5 s, and limits its speed to 3 m/s. It is a simple extension of Follow-the-Gap, not a planned overtake, and it is not reliable on narrow sections.

---

## 8. Recording and analysing a rosbag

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

## 9. Results

> Fill in with numbers confirmed by the rosbag. Do not report laps the bag does not show.

| Challenge | Laps completed | Collisions | Best lap | Average lap |
|---|---|---|---|---|
| Static obstacles | _ | _ | _ s | _ s |
| Dynamic obstacles | _ | _ | _ s | _ s |

Videos and rosbags: see `videos/EVIDENCE.md` and the README of each challenge.

---

## 10. Troubleshooting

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

## 11. Limitations

- Follow-the-Gap is reactive, follows no racing line, and is slower than a planner-based controller.
- Overtaking is not planned and may fail in narrow sections or corners.
- Collisions are detected only by watching the run. The controller does not detect a crash.
- The static-challenge rosbag was recorded with an earlier controller version, and its printed lap count was higher than the real number of laps (see section 5).
