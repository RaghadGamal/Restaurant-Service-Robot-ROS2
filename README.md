# RoboBistro 🤖🍰

**Imagine a restaurant where every bit of service is done by robots.** You sit down, tap your table
number on your phone, and a robot waitress brings the order from the kitchen to your table, then
goes back to wait for the next one. No waiter takes the order and no one carries the plates.

RoboBistro is that system, built and running in simulation: a full restaurant with 9 tables, and
**Lucy**, the robot waitress who serves them. It's built with **ROS 2 Jazzy** and **Gazebo Harmonic**.

<p align="center">
  <img src="docs/images/robot.png" alt="Lucy, the robot waitress, holding a serving tray" width="380">
  <img src="docs/images/restaurant_top_view.png" alt="Top view of RoboBistro with its 9 tables" width="380">
</p>

## How an order works

1. **You order.** Open the order page on your phone and tap your table on the map.
2. **Lucy plans her route.** The delivery manager sends the trip to an **A\*** planner: start = the kitchen, goal = your table, obstacles = the other 8 tables.
3. **Lucy drives to you.** A **go-to-goal** controller follows the path, using her odometry as feedback.
4. **Lucy serves you.** She waits at your table so you can take the order from her tray.
5. **Lucy goes back.** She plans a new path back to the kitchen and is ready for the next order. Orders that come in while she's busy wait in a queue.

The order page shows all of this live: her face changes with what she's doing, and you can watch her move on the map.

## Quick start

```bash
# after building (see Requirements and Build below), in every terminal: source install/setup.bash
ros2 launch restaurant_gazebo restaurant_sim.launch.py      # terminal 1: the restaurant and Lucy
ros2 launch restaurant_navigation delivery.launch.py        # terminal 2: Lucy's brain
ros2 run restaurant_ui order_ui                             # terminal 3: the order page
```
Open http://localhost:8080 and tap a table.

> 🚧 **Work in progress.** Ordering, delivering and returning to the kitchen work end to end in
> simulation. Next up: having Lucy stop for people in her way. See the [Roadmap](#roadmap).

## What's in the project

### The restaurant (`restaurant_gazebo`)
- A 16 × 14 m room with **9 numbered tables** in a 3 × 3 grid. Each table has 4 chairs, plates and a number sign.
- A kitchen with a **serving counter**, where Lucy picks up orders. Her home is the yellow pad in front of it, at (0, 0).
- Walls, a glass door, a window, plants, paintings and ceiling lights.
- Each table has one **box collision** that the lidar can see, so Lucy sees the table as one solid obstacle and not just thin legs.

### Lucy, the robot waitress (`waiter_robot_description`)
- A humanoid waitress on a wheeled base: ruffled dress, apron, twin tails and a serving tray with coffee and cake.
- Written in **xacro**, split into small files (base, body, lidar, Gazebo plugins), with macros for the repeated parts (wheels, arms, eyes).
- **Drive:** 2 drive wheels plus 2 ball casters hidden under the dress (Gazebo `DiffDrive` plugin), controlled with `/cmd_vel`. The wheels touch the floor at one point each, so `/odom` matches her real position (tested: 0.00 m error after 8 legs with turns).
- **Lidar:** a 360° `gpu_lidar` 20 cm above the floor: 1080 points per scan, 0.55–12 m range, 10 Hz, on `/scan`.

### The order page (`restaurant_ui`)

<p align="center"><img src="docs/images/order_page.png" alt="The order page on a phone: Lucy's face shows she is on her way to table 5, and a map of the restaurant shows where she is" width="300"></p>

- A web page that works on a phone: tap a table on the map of the restaurant to send Lucy an order (`/order`).
- Her face at the top shows what she is doing (`/robot_status`), and she moves on the map in real time (`/odom`).
- No extra software: a small ROS node serves the page itself.

### Navigation (`restaurant_navigation`)

```
order page ──/order──► delivery_manager ──/positions──► astar_planner ──/final_waypoints──► go_to_goal ──/cmd_vel──► Lucy
                             ▲                                                                 │  ▲
                             └────────────────────────── /goal_reached ────────────────────────┘  └── /odom
```

- **`delivery_manager`**: turns a table number into two trips. Going: start = kitchen, goal = the table, obstacles = the **other 8 tables**. Coming back: start = the table, goal = kitchen, obstacles = all 9 tables. It waits 5 s at the table, queues orders that arrive while she is busy, and publishes her status for the order page.
- **`astar_planner`**: an 8-connected grid A\* planner over the whole room, with line-of-sight smoothing. It takes a start, a goal and **any number of tables**; each table blocks its 0.8 × 2.1 m box (table + chairs) grown by the robot's radius. It publishes the waypoints, or `[]` if there is no path.
- **`go_to_goal`**: a proportional controller that follows the waypoints using `/odom`. It turns in place toward each waypoint, then drives to it, and publishes `/goal_reached` at the end.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic, with `ros_gz_sim` and `ros_gz_bridge`
- `xacro`
- `teleop_twist_keyboard` (optional, for driving by hand)

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard
```

## Build

```bash
git clone https://github.com/RaghadGamal/Restaurant-Service-Robot-ROS2.git
cd Restaurant-Service-Robot-ROS2
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run

**Start the simulation:**
```bash
ros2 launch restaurant_gazebo restaurant_sim.launch.py
```
Add `gui:=false` to run it without the Gazebo window.

**Open the order page** (in a second terminal):
```bash
ros2 run restaurant_ui order_ui
```
Then open http://localhost:8080 on this computer, or the address it prints on a phone connected to the same Wi-Fi.

**Start deliveries** (in another terminal): runs `delivery_manager`, `astar_planner` and `go_to_goal`.
```bash
ros2 launch restaurant_navigation delivery.launch.py
```
Now tap a table on the order page, or send an order from the terminal:
```bash
ros2 topic pub --once /order std_msgs/msg/Int32 "{data: 5}"
```

**Drive Lucy by hand** (instead of the delivery manager): use `i` `j` `l` `,` to move and `k` to stop.
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Try A\* on its own** (without the delivery manager): `[start_x, start_y, goal_x, goal_y, table_x, table_y, ...]`
```bash
ros2 topic pub --once /positions std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 6.55, 0.0, 4.0, 4.0, 11.0, 4.0, 4.0, 0.0, 11.0, 0.0, 4.0, -4.0, 11.0, -4.0, 7.5, 4.0, 7.5, -4.0]}"
```

## Table positions

Stored in [`config/tables.yaml`](src/restaurant_navigation/config/tables.yaml). Lucy stops on the chair-free side of each table, 0.95 m from its centre.

| Table | Center (x, y) | Robot stops at (x, y) |
|:---:|:---:|:---:|
| 1 | (4.0, 4.0) | (3.05, 4.0) |
| 2 | (7.5, 4.0) | (6.55, 4.0) |
| 3 | (11.0, 4.0) | (10.05, 4.0) |
| 4 | (4.0, 0.0) | (3.05, 0.0) |
| 5 | (7.5, 0.0) | (6.55, 0.0) |
| 6 | (11.0, 0.0) | (10.05, 0.0) |
| 7 | (4.0, −4.0) | (3.05, −4.0) |
| 8 | (7.5, −4.0) | (6.55, −4.0) |
| 9 | (11.0, −4.0) | (10.05, −4.0) |

Home / kitchen pickup point: **(0, 0)**.

## Topics

| Topic | Type | Direction | What it is |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Gazebo | Velocity commands |
| `/odom` | `nav_msgs/Odometry` | Gazebo → ROS | Wheel odometry |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → ROS | 360° lidar, frame `lidar_link` |
| `/tf`, `/joint_states`, `/clock` | | Gazebo → ROS | `odom` → `base_footprint`, wheel joints, sim time |
| `/order` | `std_msgs/Int32` | `order_ui` → `delivery_manager` | Table number of a new order |
| `/positions` | `std_msgs/Float64MultiArray` | `delivery_manager` → `astar_planner` | Start, goal, then the centre of every obstacle table |
| `/final_waypoints` | `std_msgs/String` (JSON) | `astar_planner` → `go_to_goal` | Planned waypoints (`[]` = no path) |
| `/goal_reached` | `std_msgs/Bool` | `go_to_goal` → `delivery_manager` | She reached the end of the path |
| `/robot_status` | `std_msgs/String` | `delivery_manager` → `order_ui` | `IDLE`, `GOING_TO_TABLE <n>`, `AT_TABLE <n>` or `RETURNING` |

## Project structure

```
src/
├── waiter_robot_description/     # Lucy, the robot model
│   └── urdf/
│       ├── waiter_robot.urdf.xacro   # main file: includes the parts below
│       ├── common.xacro              # colours + shape macros
│       ├── base.xacro                # dress, 2 drive wheels, 2 casters
│       ├── body.xacro                # torso, head, arms, tray
│       ├── lidar.xacro               # 360° lidar
│       └── gazebo.xacro              # diff drive + joint states plugins
├── restaurant_gazebo/            # the simulation
│   ├── worlds/restaurant.sdf         # the restaurant (9 tables)
│   ├── launch/restaurant_sim.launch.py
│   └── config/ros_gz_bridge.yaml     # ROS <-> Gazebo topics
├── restaurant_ui/                # order page for phones
│   ├── restaurant_ui/order_ui.py     # web server + ROS node
│   └── web/                          # index.html, style.css, app.js
└── restaurant_navigation/        # navigation nodes
    ├── restaurant_navigation/
    │   ├── delivery_manager.py       # order -> trips (kitchen <-> table)
    │   ├── astar_planner.py          # path around the tables
    │   └── go_to_goal.py             # drives along the path
    ├── launch/delivery.launch.py     # starts the three nodes
    └── config/tables.yaml            # table positions and stop points
```

## Known issues

- **She navigates by odometry only.** In simulation `/odom` is exact, but she doesn't use the lidar yet: if a person or chair is in the way, she won't stop.
- **A\* knows the tables and the room's edges**, not the other furniture (plants, cashier desk). The planned routes stay clear of them, but a new piece of furniture would need adding.
- **She doesn't turn to face the table** when she arrives; she stops facing the way she came.
- **Running from the snap version of VS Code** crashes the Gazebo window. Launch from a normal terminal.

## Roadmap

- [x] Restaurant world with 9 numbered tables
- [x] Lucy, the waitress robot, with diff drive
- [x] 360° lidar; tables visible as solid boxes
- [x] Reliable odometry (2 drive wheels + casters)
- [x] Navigate to any table with A\* + go-to-goal
- [x] UI to choose a table number and send the order
- [x] Delivery manager: turn an order into a trip to the table and back
- [x] Deliver the order, then return to the kitchen with A\*
- [ ] Stop for obstacles seen by the lidar
- [ ] Face the table when serving

## License

Apache-2.0
