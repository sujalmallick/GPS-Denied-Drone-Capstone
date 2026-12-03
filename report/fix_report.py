import re
import sys

def apply_fixes():
    with open('report/capstone_report.tex', 'r', encoding='utf-8') as f:
        content = f.read()

    # 1. Preamble URL package
    if '\\usepackage{url}' not in content:
        content = content.replace('\\usepackage{seqsplit}', '\\usepackage{seqsplit}\n\\usepackage{url}')

    # 2. Monospace replacements in body
    content = content.replace('(\\texttt{gz-sim-odometry-publisher-system})', '(\\code{gz-sim-odometry-publisher-system})')
    content = content.replace('Gazebo Native \\texttt{gz-sim-odometry-publisher-system}', 'Gazebo Native \\code{gz-sim-odometry-publisher-system}')
    content = content.replace('system (\\texttt{gz-sim-odometry-publisher-system})', 'system (\\code{gz-sim-odometry-publisher-system})')
    content = content.replace('(\\texttt{validation/validate.py})', '(\\code{validation/validate.py})')
    content = content.replace('(\\texttt{/drone\\_i/local\\_map})', '(\\code{/drone_i/local_map})')
    content = content.replace('(\\texttt{/global\\_map})', '(\\code{/global_map})')

    # Math mode leaks in text
    content = content.replace('$360^\\circ$', '360°')
    content = content.replace('$1:2$', '1:2')

    # 3. Table 1.1 replacement
    old_tab1_1 = """\\begin{tabularx}{\\textwidth}{|c|p{2.3in}|p{2.8in}|}
\\hline
\\textbf{S. No.} & \\centering\\textbf{Assumptions} & \\centering\\textbf{Operational Constraints} \\tabularnewline \\hline
\\textbf{1} & The indoor environment consists of a flat horizontal ground plane with static vertical walls and obstacles. Obstacles do not move dynamically during an exploration sortie. & The quadrotors are constrained to operate at a fixed planar inspection altitude of $z = 1.5\\text{ m}$ above ground level to ensure continuous obstacle cross-section mapping. \\\\ \\hline
\\textbf{2} & Inter-drone wireless communication operates across a unified local ROS 2 Domain ID with negligible packet loss within the $40\\text{ m} \\times 40\\text{ m}$ arena boundaries. & Wireless bandwidth constraints require transmitting downsampled 2D occupancy grids at 2.0~Hz rather than raw high-bandwidth 3D depth point clouds. \\\\ \\hline
\\textbf{3} & Quadrotor odometry kinematics provided by the Gazebo physics engine accurately reflect true rigid-body motion with zero unbounded estimator divergence. & Drone translational velocity is software-limited to $v_{\\text{max}} = 1.2\\text{ m/s}$ to respect dynamic limits and maintain sensor raycasting fidelity. \\\\ \\hline
\\textbf{4} & Forward-facing depth cameras provide reliable depth return up to $6.0\\text{ m}$ with a $100^\\circ$ horizontal field-of-view, assuming diffuse surface reflectance. & Minimum sensing range is constrained to $0.1\\text{ m}$; objects closer than this threshold produce invalid depth returns (sensor blindness). \\\\ \\hline
\\textbf{5} & Initial takeoff positions of all three quadcopters are known relative to the global origin with isolated separation ($4.0\\text{ m}$ inter-pad distance). & Dynamic exclusion radius is strictly constrained to $r_{\\text{lock}} = 2.0\\text{ m}$ around active targets, preventing any drone from claiming a proximal frontier. \\\\ \\hline
\\end{tabularx}"""

    new_tab1_1 = """\\begin{tabularx}{\\textwidth}{|c|>{\\raggedright\\arraybackslash}X|>{\\raggedright\\arraybackslash}X|}
\\hline
\\textbf{S. No.} & \\centering\\textbf{Assumptions} & \\centering\\textbf{Operational Constraints} \\tabularnewline \\hline
\\textbf{1} & The indoor environment consists of a flat horizontal ground plane with static vertical walls and obstacles. Obstacles do not move dynamically during an exploration sortie. & The quadrotors are constrained to operate at a fixed planar inspection altitude of $z = 1.5\\text{ m}$ above ground level to ensure continuous obstacle cross-section mapping. \\\\ \\hline
\\textbf{2} & Inter-drone wireless communication operates across a unified local ROS 2 Domain ID with negligible packet loss within the $40\\text{ m} \\times 40\\text{ m}$ arena boundaries. & Wireless bandwidth constraints require transmitting downsampled 2D occupancy grids at 2.0~Hz rather than raw high-bandwidth 3D depth point clouds. \\\\ \\hline
\\textbf{3} & Quadrotor odometry kinematics provided by the Gazebo physics engine accurately reflect true rigid-body motion with zero unbounded estimator divergence. & Drone translational velocity is software-limited to $v_{\\text{max}} = 1.2\\text{ m/s}$ to respect dynamic limits and maintain sensor raycasting fidelity. \\\\ \\hline
\\textbf{4} & Forward-facing depth cameras provide reliable depth return up to $6.0\\text{ m}$ with a 100° horizontal field-of-view, assuming diffuse surface reflectance. & Minimum sensing range is constrained to $0.1\\text{ m}$; objects closer than this threshold produce invalid depth returns (sensor blindness). \\\\ \\hline
\\textbf{5} & Initial takeoff positions of all three quadcopters are known relative to the global origin with isolated separation ($4.0\\text{ m}$ inter-pad distance). & Dynamic exclusion radius is strictly constrained to $r_{\\text{lock}} = 2.0\\text{ m}$ around active targets, preventing any drone from claiming a proximal frontier. \\\\ \\hline
\\end{tabularx}"""

    if old_tab1_1 in content:
        content = content.replace(old_tab1_1, new_tab1_1)
        print("Replaced Table 1.1")
    else:
        print("WARNING: Table 1.1 not matched exactly")

    # 4. Table 2.1 replacement
    old_tab2_1 = """\\begin{tabularx}{\\textwidth}{|p{1.1in}|p{1.1in}|p{1.4in}|p{1.4in}|p{1.1in}|}
\\hline
\\textbf{Author \\& Year} & \\textbf{Focus / Method} & \\textbf{Key Strengths} & \\textbf{Known Limitations} & \\textbf{Relevance to Project} \\\\ \\hline
\\textbf{Yamauchi (1997)} \\cite{yamauchi1997} & Frontier-based 2D exploration on occupancy grids. & Elegant, deterministic exploration guarantee; computationally lightweight. & Designed for single ground robot with $360^\\circ$ planar LiDAR; no swarm coordination. & Foundation for boundary frontier extraction and clustering logic. \\\\ \\hline
\\textbf{Burgard et al. (2005)} \\cite{burgard2005} & Coordinated multi-robot exploration via cost-utility bidding. & Explicit minimization of mutual coverage overlap; decentralized market. & High communication overhead; sensitive to packet loss and auction sync stalls. & Highlights the necessity of overlap minimization in multi-UAV teams. \\\\ \\hline
\\textbf{Qin et al. (2018)} \\cite{qin2018} & VINS-Mono: monocular visual-inertial state estimation. & High accuracy in feature-rich environments; tightly coupled sliding-window optimization. & Vulnerable to visual feature loss, low-texture walls, and lighting shifts; drift accumulates. & Informs the architectural boundary: odometry grounded in Gazebo physics. \\\\ \\hline
\\textbf{Campos et al. (2021)} \\cite{campos2021} & ORB-SLAM3: visual, visual-inertial, and multi-map SLAM. & Robust loop closure; multi-map reuse; support for RGB-D and stereo sensors. & Severe CPU/GPU overhead; real-time execution impossible on low-cost companion SBCs. & Justifies decoupling high-level swarm allocation from heavy visual SLAM. \\\\ \\hline
\\textbf{Cieslewski \\& Scaramuzza (2017)} \\cite{cieslewski2017} & Decentralized visual place recognition for swarms. & Enables peer-to-peer relative pose graph optimization without master server. & High bandwidth demand for visual descriptors; sensitive to RF packet drops. & Demonstrates the necessity of compact 2D grid exchange over raw visual data. \\\\ \\hline
\\textbf{Keidar \\& Kaminka (2014)} \\cite{keidar2014} & Efficient frontier detection heuristics. & Fast frontier extraction; robust distance-discounted utility scoring. & Evaluated purely in 2D ground simulation; ignores 3D aerodynamic flight dynamics. & Directly adapted in Algorithm~1 greedy utility and cluster ranking. \\\\ \\hline
\\textbf{Zhou et al. (2021)} \\cite{zhou2021} & RAPOR: risk-aware multi-UAV exploration. & Asynchronous planning; trajectory generation respecting quadrotor dynamics. & High algorithmic complexity; requires dense volumetric occupancy grids. & Validates the need for dynamic spatial exclusion zones in multi-UAV flight. \\\\ \\hline
\\end{tabularx}"""

    new_tab2_1 = """\\begin{tabularx}{\\textwidth}{|p{1.0in}|>{\\hsize=0.88\\hsize\\raggedright\\arraybackslash}X|>{\\hsize=1.04\\hsize\\raggedright\\arraybackslash}X|>{\\hsize=1.12\\hsize\\raggedright\\arraybackslash}X|>{\\hsize=0.96\\hsize\\raggedright\\arraybackslash}X|}
\\hline
\\textbf{Author \\& Year} & \\textbf{Focus / Method} & \\textbf{Key Strengths} & \\textbf{Known Limitations} & \\textbf{Relevance to Project} \\\\ \\hline
\\textbf{Yamauchi (1997)} \\cite{yamauchi1997} & Frontier-based 2D exploration on occupancy grids. & Elegant, deterministic exploration guarantee; computationally lightweight. & Designed for single ground robot with 360° planar LiDAR; no swarm coordination. & Foundation for boundary frontier extraction and clustering logic. \\\\ \\hline
\\textbf{Burgard et al. (2005)} \\cite{burgard2005} & Coordinated multi-robot exploration via cost-utility bidding. & Explicit minimization of mutual coverage overlap; decentralized market. & High communication overhead; sensitive to packet loss and auction sync stalls. & Highlights the necessity of overlap minimization in multi-UAV teams. \\\\ \\hline
\\textbf{Qin et al. (2018)} \\cite{qin2018} & VINS-Mono: monocular visual-inertial state estimation. & High accuracy in feature-rich environments; tightly coupled sliding-window optimization. & Vulnerable to visual feature loss, low-texture walls, and lighting shifts; drift accumulates. & Informs the architectural boundary: odometry grounded in Gazebo physics. \\\\ \\hline
\\textbf{Campos et al. (2021)} \\cite{campos2021} & ORB-SLAM3: visual, visual-inertial, and multi-map SLAM. & Robust loop closure; multi-map reuse; support for RGB-D and stereo sensors. & Severe CPU/GPU overhead; real-time execution impossible on low-cost companion SBCs. & Justifies decoupling high-level swarm allocation from heavy visual SLAM. \\\\ \\hline
\\textbf{Cieslewski \\& Scaramuzza (2017)} \\cite{cieslewski2017} & Decentralized visual place recognition for swarms. & Enables peer-to-peer relative pose graph optimization without master server. & High bandwidth demand for visual descriptors; sensitive to RF packet drops. & Demonstrates the necessity of compact 2D grid exchange over raw visual data. \\\\ \\hline
\\textbf{Keidar \\& Kaminka (2014)} \\cite{keidar2014} & Efficient frontier detection heuristics. & Fast frontier extraction; robust distance-discounted utility scoring. & Evaluated purely in 2D ground simulation; ignores 3D aerodynamic flight dynamics. & Directly adapted in Algorithm~1 greedy utility and cluster ranking. \\\\ \\hline
\\textbf{Zhou et al. (2021)} \\cite{zhou2021} & RAPOR: risk-aware multi-UAV exploration. & Asynchronous planning; trajectory generation respecting quadrotor dynamics. & High algorithmic complexity; requires dense volumetric occupancy grids. & Validates the need for dynamic spatial exclusion zones in multi-UAV flight. \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_1 in content:
        content = content.replace(old_tab2_1, new_tab2_1)
        print("Replaced Table 2.1")
    else:
        print("WARNING: Table 2.1 not matched exactly")

    # 5. Table 2.2 replacement
    old_tab2_2 = """\\begin{tabular}{|l|c|c|l|}
\\hline
\\textbf{Parameter Description} & \\textbf{Symbol} & \\textbf{Value} & \\textbf{Unit / Remarks} \\\\ \\hline
Total Vehicle Mass & $m$ & $1.50$ & $\\text{kg}$ (Airframe + Avionics + Battery) \\\\ \\hline
Arm Length (Center to Motor) & $L$ & $0.25$ & $\\text{m}$ (Cross configuration) \\\\ \\hline
Moment of Inertia (Roll Axis) & $I_{xx}$ & $0.0291$ & $\\text{kg}\\cdot\\text{m}^2$ \\\\ \\hline
Moment of Inertia (Pitch Axis) & $I_{yy}$ & $0.0291$ & $\\text{kg}\\cdot\\text{m}^2$ \\\\ \\hline
Moment of Inertia (Yaw Axis) & $I_{zz}$ & $0.0552$ & $\\text{kg}\\cdot\\text{m}^2$ \\\\ \\hline
Rotor Thrust Coefficient & $c_t$ & $8.5485 \\times 10^{-6}$ & $\\text{N}\\cdot\\text{s}^2/\\text{rad}^2$ \\\\ \\hline
Rotor Torque Coefficient & $c_q$ & $1.6 \\times 10^{-2}$ & $\\text{m}$ ($c_q = k_\\tau / c_t$) \\\\ \\hline
Maximum Rotor Angular Velocity & $\\omega_{\\text{max}}$ & $1100.0$ & $\\text{rad/s}$ \\\\ \\hline
Nominal Flight Inspection Altitude & $z_{\\text{target}}$ & $1.50$ & $\\text{m}$ above ground level \\\\ \\hline
Maximum Commanded Translational Velocity & $v_{\\text{max}}$ & $1.20$ & $\\text{m/s}$ (Software-constrained) \\\\ \\hline
Maximum Commanded Yaw Rate & $\\dot{\\psi}_{\\text{max}}$ & $1.00$ & $\\text{rad/s}$ \\\\ \\hline
\\end{tabular}"""

    new_tab2_2 = """\\begin{tabularx}{\\textwidth}{|p{2.1in}|>{\\centering\\arraybackslash}p{0.6in}|>{\\centering\\arraybackslash}p{0.7in}|>{\\raggedright\\arraybackslash}X|}
\\hline
\\textbf{Parameter Description} & \\textbf{Symbol} & \\textbf{Value} & \\textbf{Unit / Remarks} \\\\ \\hline
Total Vehicle Mass & $m$ & $1.50$ & $\\text{kg}$ (Airframe + Avionics + Battery) \\\\ \\hline
Arm Length (Center to Motor) & $L$ & $0.25$ & $\\text{m}$ (Cross configuration) \\\\ \\hline
Moment of Inertia (Roll Axis) & $I_{xx}$ & $0.0291$ & $\\text{kg}\\cdot\\text{m}^2$ \\\\ \\hline
Moment of Inertia (Pitch Axis) & $I_{yy}$ & $0.0291$ & $\\text{kg}\\cdot\\text{m}^2$ \\\\ \\hline
Moment of Inertia (Yaw Axis) & $I_{zz}$ & $0.0552$ & $\\text{kg}\\cdot\\text{m}^2$ \\\\ \\hline
Rotor Thrust Coefficient & $c_t$ & $8.5485 \\times 10^{-6}$ & $\\text{N}\\cdot\\text{s}^2/\\text{rad}^2$ \\\\ \\hline
Rotor Torque Coefficient & $c_q$ & $1.6 \\times 10^{-2}$ & $\\text{m}$ ($c_q = k_\\tau / c_t$) \\\\ \\hline
Maximum Rotor Angular Velocity & $\\omega_{\\text{max}}$ & $1100.0$ & $\\text{rad/s}$ \\\\ \\hline
Nominal Flight Inspection Altitude & $z_{\\text{target}}$ & $1.50$ & $\\text{m}$ above ground level \\\\ \\hline
Maximum Commanded Translational Velocity & $v_{\\text{max}}$ & $1.20$ & $\\text{m/s}$ (Software-constrained) \\\\ \\hline
Maximum Commanded Yaw Rate & $\\dot{\\psi}_{\\text{max}}$ & $1.00$ & $\\text{rad/s}$ \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_2 in content:
        content = content.replace(old_tab2_2, new_tab2_2)
        print("Replaced Table 2.2")
    else:
        print("WARNING: Table 2.2 not matched exactly")

    # 6. Table 2.3 replacement
    old_tab2_3 = """\\begin{tabular}{|l|l|p{3.2in}|}
\\hline
\\textbf{Sensor Type} & \\textbf{Specification Metric} & \\textbf{Operational Value and Characteristics} \\\\ \\hline
\\multirow{6}{*}{\\textbf{Depth Camera}} & Sensor Model & Intel RealSense D435i Emulation Plugin \\\\ \\cline{2-3}
 & Optical Resolution & $640 \\times 480$ pixels \\\\ \\cline{2-3}
 & Frame Rate & $30.0\\text{ Hz}$ \\\\ \\cline{2-3}
 & Field of View (FOV) & $87^\\circ \\pm 3^\\circ$ Horizontal $\\times$ $58^\\circ \\pm 1^\\circ$ Vertical \\\\ \\cline{2-3}
 & Effective Range Envelope & $0.30\\text{ m}$ to $6.00\\text{ m}$ ($0.10\\text{ m}$ minimum cutoff) \\\\ \\cline{2-3}
 & Output Format & \\texttt{sensor\\_msgs/msg/Image} (32-bit floating point depth) \\\\ \\hline
\\multirow{4}{*}{\\textbf{6-DOF IMU}} & Update Rate & $250.0\\text{ Hz}$ \\\\ \\cline{2-3}
 & Accelerometer Noise Density & $0.0028\\text{ m/s}^2/\\sqrt{\\text{Hz}}$ (Bias stability: $0.1\\text{ m/s}^2$) \\\\ \\cline{2-3}
 & Gyroscope Noise Density & $0.0005\\text{ rad/s}/\\sqrt{\\text{Hz}}$ (Bias stability: $0.01\\text{ rad/s}$) \\\\ \\cline{2-3}
 & Output Format & \\texttt{sensor\\_msgs/msg/Imu} \\\\ \\hline
\\multirow{3}{*}{\\textbf{Odometry}} & Publisher & Gazebo Native \\texttt{gz-sim-odometry-publisher-system} \\\\ \\cline{2-3}
 & Publishing Frequency & $30.0\\text{ Hz}$ \\\\ \\cline{2-3}
 & Output Format & \\texttt{nav\\_msgs/msg/Odometry} (Position, Orientation, Twist) \\\\ \\hline
\\end{tabular}"""

    new_tab2_3 = """\\begin{tabularx}{\\textwidth}{|p{1.0in}|p{1.3in}|>{\\raggedright\\arraybackslash}X|}
\\hline
\\textbf{Sensor Type} & \\textbf{Specification Metric} & \\textbf{Operational Value and Characteristics} \\\\ \\hline
\\multirow{6}{*}{\\textbf{Depth Camera}} & Sensor Model & Intel RealSense D435i Emulation Plugin \\\\ \\cline{2-3}
 & Optical Resolution & $640 \\times 480$ pixels \\\\ \\cline{2-3}
 & Frame Rate & $30.0\\text{ Hz}$ \\\\ \\cline{2-3}
 & Field of View (FOV) & 87° $\\pm$ 3° Horizontal $\\times$ 58° $\\pm$ 1° Vertical \\\\ \\cline{2-3}
 & Effective Range Envelope & $0.30\\text{ m}$ to $6.00\\text{ m}$ ($0.10\\text{ m}$ minimum cutoff) \\\\ \\cline{2-3}
 & Output Format & \\code{sensor_msgs/msg/Image} (32-bit floating point depth) \\\\ \\hline
\\multirow{4}{*}{\\textbf{6-DOF IMU}} & Update Rate & $250.0\\text{ Hz}$ \\\\ \\cline{2-3}
 & Accelerometer Noise Density & $0.0028\\text{ m/s}^2/\\sqrt{\\text{Hz}}$ (Bias stability: $0.1\\text{ m/s}^2$) \\\\ \\cline{2-3}
 & Gyroscope Noise Density & $0.0005\\text{ rad/s}/\\sqrt{\\text{Hz}}$ (Bias stability: $0.01\\text{ rad/s}$) \\\\ \\cline{2-3}
 & Output Format & \\code{sensor_msgs/msg/Imu} \\\\ \\hline
\\multirow{3}{*}{\\textbf{Odometry}} & Publisher & Gazebo Native \\code{gz-sim-odometry-publisher-system} \\\\ \\cline{2-3}
 & Publishing Frequency & $30.0\\text{ Hz}$ \\\\ \\cline{2-3}
 & Output Format & \\code{nav_msgs/msg/Odometry} (Position, Orientation, Twist) \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_3 in content:
        content = content.replace(old_tab2_3, new_tab2_3)
        print("Replaced Table 2.3")
    else:
        print("WARNING: Table 2.3 not matched exactly")

    # 7. Table 2.4 replacement
    old_tab2_4 = """\\begin{tabular}{|l|l|l|c|}
\\hline
\\textbf{ROS 2 Topic Name} & \\textbf{ROS 2 Message Type} & \\textbf{Direction} & \\textbf{Rate} \\\\ \\hline
\\texttt{/clock} & \\texttt{rosgraph\\_msgs/msg/Clock} & Gazebo $\\rightarrow$ ROS 2 & $250\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/odometry} & \\texttt{nav\\_msgs/msg/Odometry} & Gazebo $\\rightarrow$ ROS 2 & $30\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/depth\\_camera/image} & \\texttt{sensor\\_msgs/msg/Image} & Gazebo $\\rightarrow$ ROS 2 & $30\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/depth\\_camera/camera\\_info} & \\texttt{sensor\\_msgs/msg/CameraInfo} & Gazebo $\\rightarrow$ ROS 2 & $30\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/imu} & \\texttt{sensor\\_msgs/msg/Imu} & Gazebo $\\rightarrow$ ROS 2 & $250\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/cmd\\_vel} & \\texttt{geometry\\_msgs/msg/Twist} & ROS 2 $\\rightarrow$ Gazebo & $30\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/local\\_map} & \\texttt{nav\\_msgs/msg/OccupancyGrid} & Internal ROS 2 & $2\\text{ Hz}$ \\\\ \\hline
\\texttt{/global\\_map} & \\texttt{nav\\_msgs/msg/OccupancyGrid} & \\texttt{map\\_merger} $\\rightarrow$ Swarm & $2\\text{ Hz}$ \\\\ \\hline
\\texttt{/drone\\_i/target\\_waypoint} & \\texttt{geometry\\_msgs/msg/PointStamped} & \\texttt{task\\_allocator} $\\rightarrow$ Drone & Event \\\\ \\hline
\\end{tabular}"""

    new_tab2_4 = """\\begin{tabularx}{\\textwidth}{|>{\\raggedright\\arraybackslash}p{1.9in}|>{\\raggedright\\arraybackslash}X|>{\\raggedright\\arraybackslash}p{1.3in}|>{\\centering\\arraybackslash}p{0.55in}|}
\\hline
\\textbf{ROS 2 Topic Name} & \\textbf{ROS 2 Message Type} & \\textbf{Direction} & \\textbf{Rate} \\\\ \\hline
\\code{/clock} & \\code{rosgraph_msgs/msg/Clock} & Gazebo $\\rightarrow$ ROS 2 & $250\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/odometry} & \\code{nav_msgs/msg/Odometry} & Gazebo $\\rightarrow$ ROS 2 & $30\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/depth_camera/image} & \\code{sensor_msgs/msg/Image} & Gazebo $\\rightarrow$ ROS 2 & $30\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/depth_camera/camera_info} & \\code{sensor_msgs/msg/CameraInfo} & Gazebo $\\rightarrow$ ROS 2 & $30\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/imu} & \\code{sensor_msgs/msg/Imu} & Gazebo $\\rightarrow$ ROS 2 & $250\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/cmd_vel} & \\code{geometry_msgs/msg/Twist} & ROS 2 $\\rightarrow$ Gazebo & $30\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/local_map} & \\code{nav_msgs/msg/OccupancyGrid} & Internal ROS 2 & $2\\text{ Hz}$ \\\\ \\hline
\\code{/global_map} & \\code{nav_msgs/msg/OccupancyGrid} & \\code{map_merger} $\\rightarrow$ Swarm & $2\\text{ Hz}$ \\\\ \\hline
\\code{/drone_i/target_waypoint} & \\code{geometry_msgs/PointStamped} & \\code{task_allocator} $\\rightarrow$ Drone & Event \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_4 in content:
        content = content.replace(old_tab2_4, new_tab2_4)
        print("Replaced Table 2.4")
    else:
        print("WARNING: Table 2.4 not matched exactly")

    # 8. Table 2.5 replacement
    old_tab2_5 = """\\begin{tabular}{|l|l|l|c|}
\\hline
\\textbf{Software Component} & \\textbf{Role / Function} & \\textbf{License Type} & \\textbf{Cost (USD)} \\\\ \\hline
Ubuntu 24.04 LTS & Host Operating System & Open Source (GPL/Canonical) & \\$0.00 \\\\ \\hline
ROS 2 Jazzy Jalisco & Robotics Middleware & Open Source (Apache 2.0 / BSD) & \\$0.00 \\\\ \\hline
Gazebo Harmonic 8.15 & High-Fidelity Physics Engine & Open Source (Apache 2.0) & \\$0.00 \\\\ \\hline
RViz2 & Unified Ground Control Station & Open Source (BSD 3-Clause) & \\$0.00 \\\\ \\hline
CycloneDDS & DDS Middleware Layer & Open Source (Eclipse EPL 2.0) & \\$0.00 \\\\ \\hline
Python 3.12 / NumPy / OpenCV & Algorithmic Implementation & Open Source (PSF / BSD / Apache) & \\$0.00 \\\\ \\hline
Pytest / Rosbag2 & Automated Validation Suite & Open Source (MIT / Apache 2.0) & \\$0.00 \\\\ \\hline
\\multicolumn{3}{|r|}{\\textbf{Total Software Development Cost:}} & \\textbf{\\$0.00} \\\\ \\hline
\\end{tabular}"""

    new_tab2_5 = """\\begin{tabularx}{\\textwidth}{|>{\\raggedright\\arraybackslash}p{1.4in}|>{\\raggedright\\arraybackslash}X|>{\\raggedright\\arraybackslash}p{1.5in}|>{\\centering\\arraybackslash}p{0.8in}|}
\\hline
\\textbf{Software Component} & \\textbf{Role / Function} & \\textbf{License Type} & \\textbf{Cost (USD)} \\\\ \\hline
Ubuntu 24.04 LTS & Host Operating System & Open Source (GPL/Canonical) & \\$0.00 \\\\ \\hline
ROS 2 Jazzy Jalisco & Robotics Middleware & Open Source (Apache 2.0 / BSD) & \\$0.00 \\\\ \\hline
Gazebo Harmonic 8.15 & High-Fidelity Physics Engine & Open Source (Apache 2.0) & \\$0.00 \\\\ \\hline
RViz2 & Unified Ground Control Station & Open Source (BSD 3-Clause) & \\$0.00 \\\\ \\hline
CycloneDDS & DDS Middleware Layer & Open Source (Eclipse EPL 2.0) & \\$0.00 \\\\ \\hline
Python 3.12 / NumPy / OpenCV & Algorithmic Implementation & Open Source (PSF / BSD / Apache) & \\$0.00 \\\\ \\hline
Pytest / Rosbag2 & Automated Validation Suite & Open Source (MIT / Apache 2.0) & \\$0.00 \\\\ \\hline
\\multicolumn{3}{|r|}{\\textbf{Total Software Development Cost:}} & \\textbf{\\$0.00} \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_5 in content:
        content = content.replace(old_tab2_5, new_tab2_5)
        print("Replaced Table 2.5")
    else:
        print("WARNING: Table 2.5 not matched exactly")

    # 9. Table 2.6 replacement
    old_tab2_6 = """\\begin{tabular}{|l|l|c|r|r|}
\\hline
\\textbf{Component Description} & \\textbf{Manufacturer / Model} & \\textbf{Qty} & \\textbf{Unit Cost} & \\textbf{Total Cost} \\\\ \\hline
Quadrotor Airframe Kit & Holybro S500 / 3DR Iris Clone & 3 & \\$180.00 & \\$540.00 \\\\ \\hline
Flight Controller Unit & Holybro Pixhawk 6C + PM02 & 3 & \\$280.00 & \\$840.00 \\\\ \\hline
Companion SBC & Raspberry Pi 5 (8GB) / Jetson Orin Nano & 3 & \\$160.00 & \\$480.00 \\\\ \\hline
Active Depth Camera & Intel RealSense D435i & 3 & \\$350.00 & \\$1,050.00 \\\\ \\hline
Brushless Motors \\& ESCs & 2216 880kV Motors + 30A ESCs (Set of 4) & 3 & \\$95.00 & \\$285.00 \\\\ \\hline
LiPo Flight Batteries & 4S 3300 mAh 35C High-Discharge LiPo & 6 & \\$45.00 & \\$270.00 \\\\ \\hline
Ad-Hoc Wireless Dongles & High-Gain 5GHz Wi-Fi 6 Adapter & 3 & \\$35.00 & \\$105.00 \\\\ \\hline
Airframe Hardware \\& Mounts & 3D Printed Vibration Isolators \\& Dampers & 3 & \\$20.00 & \\$60.00 \\\\ \\hline
\\multicolumn{4}{|r|}{\\textbf{Estimated Total Hardware Deployment Cost (3-UAV Swarm):}} & \\textbf{\\$3,630.00} \\\\ \\hline
\\multicolumn{4}{|r|}{\\textbf{Estimated Cost Per Individual UAV Platform:}} & \\textbf{\\$1,210.00} \\\\ \\hline
\\end{tabular}"""

    new_tab2_6 = """\\begin{tabularx}{\\textwidth}{|>{\\raggedright\\arraybackslash}X|>{\\raggedright\\arraybackslash}p{1.5in}|>{\\centering\\arraybackslash}p{0.35in}|>{\\raggedleft\\arraybackslash}p{0.65in}|>{\\raggedleft\\arraybackslash}p{0.65in}|}
\\hline
\\textbf{Component Description} & \\textbf{Manufacturer / Model} & \\textbf{Qty} & \\textbf{Unit Cost} & \\textbf{Total Cost} \\\\ \\hline
Quadrotor Airframe Kit & Holybro S500 / 3DR Iris Clone & 3 & \\$180.00 & \\$540.00 \\\\ \\hline
Flight Controller Unit & Holybro Pixhawk 6C + PM02 & 3 & \\$280.00 & \\$840.00 \\\\ \\hline
Companion SBC & Raspberry Pi 5 (8GB) / Jetson Orin Nano & 3 & \\$160.00 & \\$480.00 \\\\ \\hline
Active Depth Camera & Intel RealSense D435i & 3 & \\$350.00 & \\$1,050.00 \\\\ \\hline
Brushless Motors \\& ESCs & 2216 880kV Motors + 30A ESCs (Set of 4) & 3 & \\$95.00 & \\$285.00 \\\\ \\hline
LiPo Flight Batteries & 4S 3300 mAh 35C High-Discharge LiPo & 6 & \\$45.00 & \\$270.00 \\\\ \\hline
Ad-Hoc Wireless Dongles & High-Gain 5GHz Wi-Fi 6 Adapter & 3 & \\$35.00 & \\$105.00 \\\\ \\hline
Airframe Hardware \\& Mounts & 3D Printed Vibration Isolators \\& Dampers & 3 & \\$20.00 & \\$60.00 \\\\ \\hline
\\multicolumn{4}{|r|}{\\textbf{Estimated Total Hardware Deployment Cost (3-UAV Swarm):}} & \\textbf{\\$3,630.00} \\\\ \\hline
\\multicolumn{4}{|r|}{\\textbf{Estimated Cost Per Individual UAV Platform:}} & \\textbf{\\$1,210.00} \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_6 in content:
        content = content.replace(old_tab2_6, new_tab2_6)
        print("Replaced Table 2.6")
    else:
        print("WARNING: Table 2.6 not matched exactly")

    # 10. Table 2.7 replacement
    old_tab2_7 = """\\begin{tabular}{|p{1.2in}|c|c|c|p{2.3in}|}
\\hline
\\textbf{Identified Risk / Failure Mode} & \\textbf{Likelihood} & \\textbf{Severity} & \\textbf{Impact Level} & \\textbf{Architectural Mitigation Strategy} \\\\ \\hline
\\textbf{Inter-Drone Collision at Shared Frontier} & High & Critical & Critical & Dynamic spatial exclusion lock ($r_{\\text{lock}} = 2.0\\text{ m}$) masks proximal frontiers from competing drones; physical spawn points separated by $4.0\\text{ m}$. \\\\ \\hline
\\textbf{Spatial Allocation Deadlock / Freezing} & Moderate & Major & High & Waypoint persistence prevents goal chattering; proximity arrival release ($d \\le 0.8\\text{ m}$) automatically frees the lock upon goal attainment. \\\\ \\hline
\\textbf{False-Free Map Corruption in Merging} & Moderate & Critical & Critical & Conservative grid fusion rule: occupied cells ($P \\ge 65$) override free cells unconditionally, preventing obstacle erasure. \\\\ \\hline
\\textbf{Computational CPU Starvation} & Moderate & Moderate & Medium & Depth raycasting downsampled to 2D; map merging throttled to $2.0\\text{ Hz}$; vectorized NumPy operations ensure $< 15\\text{ ms}$ allocation runtime. \\\\ \\hline
\\textbf{Sensor Blindness at Close Obstacles} & High & Moderate & Medium & Minimum depth cutoff filter ($0.3\\text{ m}$); software velocity clamped to $v_{\\text{max}} = 1.2\\text{ m/s}$ to ensure dynamic braking clearance. \\\\ \\hline
\\textbf{Wireless Network Packet Latency / Drop} & Moderate & Moderate & Medium & Decentralized peer grid streaming; CycloneDDS UDP unicast; elimination of centralized master coordinator nodes. \\\\ \\hline
\\end{tabular}"""

    new_tab2_7 = """\\begin{tabularx}{\\textwidth}{|>{\\raggedright\\arraybackslash}p{1.1in}|>{\\centering\\arraybackslash}p{0.65in}|>{\\centering\\arraybackslash}p{0.55in}|>{\\centering\\arraybackslash}p{0.55in}|>{\\raggedright\\arraybackslash}X|}
\\hline
\\textbf{Identified Risk / Failure Mode} & \\textbf{Likelihood} & \\textbf{Severity} & \\textbf{Impact Level} & \\textbf{Architectural Mitigation Strategy} \\\\ \\hline
\\textbf{Inter-Drone Collision at Shared Frontier} & High & Critical & Critical & Dynamic spatial exclusion lock ($r_{\\text{lock}} = 2.0\\text{ m}$) masks proximal frontiers from competing drones; physical spawn points separated by $4.0\\text{ m}$. \\\\ \\hline
\\textbf{Spatial Allocation Deadlock / Freezing} & Moderate & Major & High & Waypoint persistence prevents goal chattering; proximity arrival release ($d \\le 0.8\\text{ m}$) automatically frees the lock upon goal attainment. \\\\ \\hline
\\textbf{False-Free Map Corruption in Merging} & Moderate & Critical & Critical & Conservative grid fusion rule: occupied cells ($P \\ge 65$) override free cells unconditionally, preventing obstacle erasure. \\\\ \\hline
\\textbf{Computational CPU Starvation} & Moderate & Moderate & Medium & Depth raycasting downsampled to 2D; map merging throttled to $2.0\\text{ Hz}$; vectorized NumPy operations ensure $< 15\\text{ ms}$ allocation runtime. \\\\ \\hline
\\textbf{Sensor Blindness at Close Obstacles} & High & Moderate & Medium & Minimum depth cutoff filter ($0.3\\text{ m}$); software velocity clamped to $v_{\\text{max}} = 1.2\\text{ m/s}$ to ensure dynamic braking clearance. \\\\ \\hline
\\textbf{Wireless Network Packet Latency / Drop} & Moderate & Moderate & Medium & Decentralized peer grid streaming; CycloneDDS UDP unicast; elimination of centralized master coordinator nodes. \\\\ \\hline
\\end{tabularx}"""

    if old_tab2_7 in content:
        content = content.replace(old_tab2_7, new_tab2_7)
        print("Replaced Table 2.7")
    else:
        print("WARNING: Table 2.7 not matched exactly")

    # 11. Fix quotes in bibitems
    content = content.replace("\\bibitem{yamauchi1997} B. Yamauchi, `A frontier-based approach", "\\bibitem{yamauchi1997} B. Yamauchi, ``A frontier-based approach")
    content = content.replace("\\bibitem{burgard2005} W. Burgard, M. Moors, C. Stachniss, and F. E. Schneider, `Coordinated multi-robot exploration,", "\\bibitem{burgard2005} W. Burgard, M. Moors, C. Stachniss, and F. E. Schneider, ``Coordinated multi-robot exploration,''")
    content = content.replace("\\bibitem{qin2018} T. Qin, P. Li, and S. Shen, `VINS-Mono: A robust and versatile monocular visual-inertial state estimator,", "\\bibitem{qin2018} T. Qin, P. Li, and S. Shen, ``VINS-Mono: A robust and versatile monocular visual-inertial state estimator,''")
    content = content.replace("\\bibitem{campos2021} C. Campos, R. Elvira, J. J. G. Rodr\\'iguez, J. M. M. Montiel, and J. D. Tard\\'os, `ORB-SLAM3: An accurate open-source library for visual, visual-inertial, and multimap SLAM,", "\\bibitem{campos2021} C. Campos, R. Elvira, J. J. G. Rodr\\'iguez, J. M. M. Montiel, and J. D. Tard\\'os, ``ORB-SLAM3: An accurate open-source library for visual, visual-inertial, and multimap SLAM,''")
    content = content.replace("\\bibitem{cieslewski2017} T. Cieslewski and D. Scaramuzza, `Efficient decentralized visual place recognition for multi-robot systems,", "\\bibitem{cieslewski2017} T. Cieslewski and D. Scaramuzza, ``Efficient decentralized visual place recognition for multi-robot systems,''")
    content = content.replace("\\bibitem{keidar2014} N. Keidar and G. A. Kaminka, `Efficient frontier detection in environment exploration,", "\\bibitem{keidar2014} N. Keidar and G. A. Kaminka, ``Efficient frontier detection in environment exploration,''")
    content = content.replace("\\bibitem{zhou2021} B. Zhou, J. Ji, H. Xu, and S. Shen, `RAPOR: Real-time risk-aware motion planning for autonomous multi-UAV exploration,", "\\bibitem{zhou2021} B. Zhou, J. Ji, H. Xu, and S. Shen, ``RAPOR: Real-time risk-aware motion planning for autonomous multi-UAV exploration,''")
    content = content.replace("\\bibitem{solanas2004} A. Solanas and M. A. Garcia, `Coordinated multi-robot exploration through unsupervised clustering of unknown space,", "\\bibitem{solanas2004} A. Solanas and M. A. Garcia, ``Coordinated multi-robot exploration through unsupervised clustering of unknown space,''")

    # Add label to references
    if '\\label{sec:references}' not in content:
        content = content.replace('\\begin{thebibliography}{99}', '\\label{sec:references}\n\\begin{thebibliography}{99}')

    with open('report/capstone_report.tex', 'w', encoding='utf-8') as f:
        f.write(content)
    print("capstone_report.tex updated successfully.")

if __name__ == '__main__':
    apply_fixes()
