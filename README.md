# Terrain-Aware Autonomous Planetary Rover (ROS 2 + C++ Nav2 Plugin)

A pure-software autonomous planetary rover stack built in **ROS 2 (Lyrical)**, **C++17**, **Nav2**, and **Gazebo Jetty**. Rather than relying on standard 2D obstacle height thresholding—which falsely treats traversable ramps as solid walls—this project implements a custom **Nav2 Costmap 2D C++ plugin (`rover_slope_layer::SlopeLayer`)** that builds a rolling 2.5D elevation map from 3D LiDAR point clouds, performs closed-form local plane fitting, and grades terrain traversability in real time.

![A/B Nav2 Benchmark Comparison](docs/benchmark_comparison.png)

---

## Key Capabilities

- **Custom C++17 Nav2 Costmap Plugin (`rover_slope_layer`):** Rolling 2.5D elevation grid with exponential moving average (EMA) filtering, least-squares 2×2 local plane fitting, vertical step-height hazard checks, and continuous traversability cost grading.
- **3D Multi-Sensor State Estimation (`robot_localization`):** Full 3D Extended Kalman Filter (`two_d_mode: false`) fusing wheel odometry linear velocities (`/odom`), 9-DOF IMU attitude & angular rates (`/imu/data`), and simulated 3D Visual Odometry (`/vo/odom`, 5 mm Gaussian noise) to suppress wheel-slip drift on sloped terrain.
- **Physics-Accurate Skid-Steer Rover & Planetary Arena:** Modular Xacro URDF (`0.76 m × 0.70 m` footprint, `0.15 m` wheel radius, elevated 3D GPU LiDAR mast) operating in a custom Gazebo Jetty world (`planetary_terrain.sdf`) featuring a `10°` safe ramp, `28°` lethal hazard ridge, `1.2 m` elevated plateau, and boulder fields.
- **Automated Quantitative A/B Benchmarking:** Reproducible mission runner (`run_mission.py`) with CSV/JSON telemetry logging, an A/B toggle (`use_slope_layer:=true|false`), and automated Matplotlib trajectory/elevation/pitch plotting (`plot_benchmark.py`).
- **Unit-Tested C++ Core:** 8-case GoogleTest suite validating flat ground, graded inclines, steep slope rejection, vertical step hazards, sparse-data handling, EMA smoothing, stale-cell expiration, and rolling-window shifts.

---

## System Architecture

```mermaid
flowchart TD
    subgraph GZ["Gazebo Jetty Simulation"]
        LIDAR["3D GPU LiDAR (/points)"]
        IMU["IMU (/imu/data)"]
        DIFF["4WD DiffDrive (/odom, /cmd_vel)"]
        VO["3D Visual Odometry (/vo/odom, 5mm noise)"]
    end

    subgraph EST["3D State Estimation"]
        EKF["robot_localization EKF (3D x, y, z, roll, pitch, yaw)"]
    end

    subgraph NAV["Nav2 Autonomous Stack"]
        SL["Custom C++ SlopeLayer (2.5D Plane Fit)"]
        INF["InflationLayer (r=0.90m, scale=1.5)"]
        PLAN["NavfnPlanner (A*)"]
        CTRL["RegulatedPurePursuit + VelocitySmoother"]
        SL --> INF --> PLAN --> CTRL
    end

    subgraph BENCH["Mission & Telemetry"]
        RUN["run_mission.py (NavigateToPose)"]
        PLOT["plot_benchmark.py (CSV/JSON to PNG)"]
        RUN --> PLOT
    end

    IMU --> EKF
    DIFF --> EKF
    VO --> EKF
    LIDAR --> SL
    EKF -->|"/odometry/filtered & TF"| SL
    CTRL -->|"/cmd_vel"| DIFF
    RUN --> PLAN
    EKF --> RUN
```