#!/usr/bin/env python3
"""
Syncs TOC, List of Tables, List of Figures, fixes table widths, and compiles report.
"""
import re
import subprocess
import os

TEX_FILE = os.path.abspath("report/capstone_report.tex")
XELATEX = r"D:\latex\miktex\bin\x64\xelatex.exe"

with open(TEX_FILE, "r", encoding="utf-8") as f:
    text = f.read()

# Fix $\times 3$ to (3 Instances)
text = text.replace(r"\textbf{\texttt{depth\_mapper} (Instantiated $\times 3$):}", r"\textbf{\texttt{depth\_mapper} (3 Instances):}")
text = text.replace(r"\textbf{\texttt{flight\_controller} (Instantiated $\times 3$):}", r"\textbf{\texttt{flight\_controller} (3 Instances):}")

# Fix Table 4.1 formatting to eliminate overfull boxes
old_tab_4_1 = r"""\begin{table}[htbp]
\centering
\caption{ROS 2 Middleware Topic Dictionary and Interface Specifications.}
\label{tab:complete_topic_specs}
\begin{spacing}{1.0}\small
\begin{tabularx}{\textwidth}{|p{1.4in}|l|p{1.4in}|c|l|}
\hline
\textbf{Topic Identifier} & \textbf{Namespace} & \textbf{Message Format} & \textbf{Rate} & \textbf{QoS Profile} \\ \hline
\texttt{/clock} & Global & \texttt{rosgraph\_msgs/msg/Clock} & 250 Hz & Best Effort \\ \hline
\texttt{depth\_camera/image} & \texttt{/drone\_i} & \texttt{sensor\_msgs/msg/Image} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{depth\_camera/info} & \texttt{/drone\_i} & \texttt{sensor\_msgs/msg/CameraInfo} & 30 Hz & Reliable (Transient) \\ \hline
\texttt{odometry} & \texttt{/drone\_i} & \texttt{nav\_msgs/msg/Odometry} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{imu} & \texttt{/drone\_i} & \texttt{sensor\_msgs/msg/Imu} & 250 Hz & Best Effort (Sensor) \\ \hline
\texttt{cmd\_vel} & \texttt{/drone\_i} & \texttt{geometry\_msgs/msg/Twist} & 20 Hz & Reliable (Volatile) \\ \hline
\texttt{local\_map} & \texttt{/drone\_i} & \texttt{nav\_msgs/msg/OccupancyGrid} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{/global\_map} & Global & \texttt{nav\_msgs/msg/OccupancyGrid} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{target\_waypoint} & \texttt{/drone\_i} & \texttt{geometry\_msgs/msg/PointStamped} & Event & Reliable (Transient) \\ \hline
\texttt{/swarm/markers} & Global & \texttt{visualization\_msgs/msg/MarkerArray} & 2.0 Hz & Reliable (Volatile) \\ \hline
\end{tabularx}
\end{spacing}
\end{table}"""

new_tab_4_1 = r"""\begin{table}[htbp]
\centering
\caption{ROS 2 Middleware Topic Dictionary and Interface Specifications.}
\label{tab:complete_topic_specs}
\begin{spacing}{1.0}\fontsize{8.5}{10.5}\selectfont
\begin{tabularx}{\textwidth}{|p{1.3in}|p{0.75in}|>{\raggedright\arraybackslash\fontsize{8}{9.5}\selectfont}X|c|p{1.1in}|}
\hline
\textbf{Topic Identifier} & \textbf{Namespace} & \textbf{Message Format} & \textbf{Rate} & \textbf{QoS Profile} \\ \hline
\texttt{/clock} & Global & \texttt{\seqsplit{rosgraph_msgs/msg/Clock}} & 250 Hz & Best Effort \\ \hline
\texttt{depth_camera/image} & \texttt{/drone\_i} & \texttt{\seqsplit{sensor_msgs/msg/Image}} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{depth_camera/info} & \texttt{/drone\_i} & \texttt{\seqsplit{sensor_msgs/msg/CameraInfo}} & 30 Hz & Reliable (Transient) \\ \hline
\texttt{odometry} & \texttt{/drone\_i} & \texttt{\seqsplit{nav_msgs/msg/Odometry}} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{imu} & \texttt{/drone\_i} & \texttt{\seqsplit{sensor_msgs/msg/Imu}} & 250 Hz & Best Effort (Sensor) \\ \hline
\texttt{cmd_vel} & \texttt{/drone\_i} & \texttt{\seqsplit{geometry_msgs/msg/Twist}} & 20 Hz & Reliable (Volatile) \\ \hline
\texttt{local_map} & \texttt{/drone\_i} & \texttt{\seqsplit{nav_msgs/msg/OccupancyGrid}} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{/global_map} & Global & \texttt{\seqsplit{nav_msgs/msg/OccupancyGrid}} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{target_waypoint} & \texttt{/drone\_i} & \texttt{\seqsplit{geometry_msgs/msg/PointStamped}} & Event & Reliable (Transient) \\ \hline
\texttt{/swarm/markers} & Global & \texttt{\seqsplit{visualization_msgs/msg/MarkerArray}} & 2.0 Hz & Reliable (Volatile) \\ \hline
\end{tabularx}
\end{spacing}
\end{table}"""

text = text.replace(old_tab_4_1, new_tab_4_1)

# Fix Table 4.2 formatting with tabularx to eliminate overfull boxes
old_tab_4_2 = r"""\begin{table}[htbp]
\centering
\caption{Algorithmic and Physical Parameter Specifications Governing Swarm Autonomy.}
\label{tab:algorithmic_parameters}
\begin{spacing}{1.0}\small
\begin{tabular}{|l|c|c|l|}
\hline
\textbf{System Parameter Description} & \textbf{Symbol} & \textbf{Design Value} & \textbf{Operational Units / Remarks} \\ \hline
Local Map Grid Resolution & $\Delta_{\text{local}}$ & 0.10 & $\text{m/cell}$ ($100 \times 100$ cells, $10\text{ m}$ extent) \\ \hline
Global Map Grid Resolution & $\Delta_{\text{global}}$ & 0.20 & $\text{m/cell}$ ($200 \times 200$ cells, $40\text{ m}$ extent) \\ \hline
Occupancy Voting Threshold & $P_{\text{occ}}$ & 65 & Probability value $[0, 100]$ \\ \hline
Minimum Depth Sensing Cutoff & $d_{\text{min}}$ & 0.30 & $\text{m}$ (Propeller occlusion filtering) \\ \hline
Maximum Depth Sensing Cutoff & $d_{\text{max}}$ & 6.00 & $\text{m}$ (Reliable stereoscopic range) \\ \hline
Minimum Frontier Cluster Size & $N_{\text{min}}$ & 3 & Connected 8-neighbor cells \\ \hline
Spatial Exclusion Lock Radius & $r_{\text{lock}}$ & 2.00 & $\text{m}$ (Circular inter-agent boundary) \\ \hline
Waypoint Arrival Release Threshold & $d_{\text{arrival}}$ & 0.80 & $\text{m}$ (Proximity trigger) \\ \hline
Persistent Goal Commitment Time & $T_{\text{commit}}$ & 5.00 & $\text{s}$ (Anti-chattering persistence) \\ \hline
Maximum Translational Flight Speed & $v_{\text{max}}$ & 1.20 & $\text{m/s}$ (Horizontal software clamp) \\ \hline
Maximum Commanded Yaw Rate & $\dot{\psi}_{\text{max}}$ & 1.00 & $\text{rad/s}$ (Heading turning limit) \\ \hline
Nominal Flight Inspection Altitude & $z_{\text{target}}$ & 1.50 & $\text{m}$ above arena floor \\ \hline
Inter-Drone Separation Bubble & $r_{\text{rep}}$ & 1.50 & $\text{m}$ (Reactive potential field radius) \\ \hline
Replanning Loop Frequency & $f_{\text{alloc}}$ & 1.00 & $\text{Hz}$ (Frontier clustering and assignment) \\ \hline
Flight Control Loop Frequency & $f_{\text{ctrl}}$ & 20.00 & $\text{Hz}$ (Trajectory tracking and velocity) \\ \hline
\end{tabular}
\end{spacing}
\end{table}"""

new_tab_4_2 = r"""\begin{table}[htbp]
\centering
\caption{Algorithmic and Physical Parameter Specifications Governing Swarm Autonomy.}
\label{tab:algorithmic_parameters}
\begin{spacing}{1.0}\fontsize{8.5}{10.5}\selectfont
\begin{tabularx}{\textwidth}{|p{1.9in}|c|c|>{\raggedright\arraybackslash}X|}
\hline
\textbf{System Parameter Description} & \textbf{Symbol} & \textbf{Design Value} & \textbf{Operational Units / Remarks} \\ \hline
Local Map Grid Resolution & $\Delta_{\text{local}}$ & 0.10 & $\text{m/cell}$ ($100 \times 100$ cells, $10\text{ m}$ extent) \\ \hline
Global Map Grid Resolution & $\Delta_{\text{global}}$ & 0.20 & $\text{m/cell}$ ($200 \times 200$ cells, $40\text{ m}$ extent) \\ \hline
Occupancy Voting Threshold & $P_{\text{occ}}$ & 65 & Probability value $[0, 100]$ \\ \hline
Minimum Depth Sensing Cutoff & $d_{\text{min}}$ & 0.30 & $\text{m}$ (Propeller occlusion filtering) \\ \hline
Maximum Depth Sensing Cutoff & $d_{\text{max}}$ & 6.00 & $\text{m}$ (Reliable stereoscopic range) \\ \hline
Minimum Frontier Cluster Size & $N_{\text{min}}$ & 3 & Connected 8-neighbor cells \\ \hline
Spatial Exclusion Lock Radius & $r_{\text{lock}}$ & 2.00 & $\text{m}$ (Circular inter-agent boundary) \\ \hline
Waypoint Arrival Release Threshold & $d_{\text{arrival}}$ & 0.80 & $\text{m}$ (Proximity trigger) \\ \hline
Persistent Goal Commitment Time & $T_{\text{commit}}$ & 5.00 & $\text{s}$ (Anti-chattering persistence) \\ \hline
Maximum Translational Flight Speed & $v_{\text{max}}$ & 1.20 & $\text{m/s}$ (Horizontal software clamp) \\ \hline
Maximum Commanded Yaw Rate & $\dot{\psi}_{\text{max}}$ & 1.00 & $\text{rad/s}$ (Heading turning limit) \\ \hline
Nominal Flight Inspection Altitude & $z_{\text{target}}$ & 1.50 & $\text{m}$ above arena floor \\ \hline
Inter-Drone Separation Bubble & $r_{\text{rep}}$ & 1.50 & $\text{m}$ (Reactive potential field radius) \\ \hline
Replanning Loop Frequency & $f_{\text{alloc}}$ & 1.00 & $\text{Hz}$ (Frontier clustering and assignment) \\ \hline
Flight Control Loop Frequency & $f_{\text{ctrl}}$ & 20.00 & $\text{Hz}$ (Trajectory tracking and velocity) \\ \hline
\end{tabularx}
\end{spacing}
\end{table}"""

text = text.replace(old_tab_4_2, new_tab_4_2)

# Update Table of Contents
old_toc_tail = r"""\noindent\textbf{3 -- METHODOLOGY ADOPTED} \dotfill [TODO]\par
\noindent\textbf{4 -- DESIGN SPECIFICATIONS} \dotfill [TODO]\par
\noindent\textbf{5 -- IMPLEMENTATION AND EXPERIMENTAL RESULTS} \dotfill [TODO]\par
\noindent\textbf{6 -- CONCLUSIONS AND FUTURE DIRECTIONS} \dotfill [TODO]\par
\noindent\textbf{7 -- PROJECT METRICS} \dotfill [TODO]\par
\vspace{6pt}
\noindent\textbf{REFERENCES} \dotfill \textbf{26}\par"""

new_toc_tail = r"""\noindent\textbf{3 -- METHODOLOGY ADOPTED} \dotfill \textbf{26}\par
\noindent\hspace*{1.5em}3.1 System Architecture Overview \dotfill 26\par
\noindent\hspace*{1.5em}3.2 Perception and Local Occupancy Mapping \dotfill 27\par
\noindent\hspace*{3.0em}3.2.1 Depth Frame Projection to 2D Planar Range Scans \dotfill 27\par
\noindent\hspace*{3.0em}3.2.2 Bresenham Raycasting and Occupancy Grid Integration \dotfill 28\par
\noindent\hspace*{3.0em}3.2.3 State Estimation Grounding \dotfill 28\par
\noindent\hspace*{1.5em}3.3 Multi-UAV Map Fusion Pipeline \dotfill 28\par
\noindent\hspace*{3.0em}3.3.1 Spatial Coordinate Alignment \dotfill 29\par
\noindent\hspace*{3.0em}3.3.2 Asymmetric Conservative Fusion Rule \dotfill 29\par
\noindent\hspace*{3.0em}3.3.3 Quantitative Swarm Exploration Metrics \dotfill 30\par
\noindent\hspace*{1.5em}3.4 Distributed Frontier Extraction and Clustering \dotfill 31\par
\noindent\hspace*{3.0em}3.4.1 Frontier Cell Identification \dotfill 31\par
\noindent\hspace*{3.0em}3.4.2 Connected-Component Clustering and Information Gain \dotfill 31\par
\noindent\hspace*{1.5em}3.5 Cooperative Swarm Task Allocation (Algorithm 1) \dotfill 32\par
\noindent\hspace*{3.0em}3.5.1 Mathematical Formulation of Frontier Utility \dotfill 32\par
\noindent\hspace*{3.0em}3.5.2 Teammate Sensing Discount Factor \dotfill 33\par
\noindent\hspace*{3.0em}3.5.3 Spatial Unknown-Space Partitioning \dotfill 33\par
\noindent\hspace*{3.0em}3.5.4 Dynamic Spatial Exclusion Reservation \dotfill 33\par
\noindent\hspace*{3.0em}3.5.5 Persistent Commitment and Proximity Arrival Release \dotfill 34\par
\noindent\hspace*{1.5em}3.6 Trajectory Tracking and Velocity Deconfliction \dotfill 34\par
\noindent\hspace*{3.0em}3.6.1 Horizontal Proportional-Derivative Position Tracking \dotfill 34\par
\noindent\hspace*{3.0em}3.6.2 Active Yaw Steering Toward Exploration Tangent \dotfill 35\par
\noindent\hspace*{3.0em}3.6.3 Reactive Inter-Drone Separation Velocity \dotfill 35\par
\vspace{6pt}
\noindent\textbf{4 -- DESIGN SPECIFICATIONS} \dotfill \textbf{37}\par
\noindent\hspace*{1.5em}4.1 Simulation Environment and World Modeling \dotfill 37\par
\noindent\hspace*{3.0em}4.1.1 Physical Arena Geometry \dotfill 37\par
\noindent\hspace*{3.0em}4.1.2 Internal Obstacle Distribution \dotfill 38\par
\noindent\hspace*{3.0em}4.1.3 Initial Swarm Deployment and Heading Divergence \dotfill 38\par
\noindent\hspace*{1.5em}4.2 Software Architecture and ROS 2 Node Decomposition \dotfill 39\par
\noindent\hspace*{3.0em}4.2.1 Node Specifications and Functional Roles \dotfill 39\par
\noindent\hspace*{1.5em}4.3 Communication Interface and Topic Specifications \dotfill 40\par
\noindent\hspace*{1.5em}4.4 Algorithmic and Operational Parameter Specifications \dotfill 40\par
\vspace{6pt}
\noindent\textbf{5 -- IMPLEMENTATION AND EXPERIMENTAL RESULTS} \dotfill [TODO]\par
\noindent\textbf{6 -- CONCLUSIONS AND FUTURE DIRECTIONS} \dotfill [TODO]\par
\noindent\textbf{7 -- PROJECT METRICS} \dotfill [TODO]\par
\vspace{6pt}
\noindent\textbf{REFERENCES} \dotfill \textbf{42}\par"""

text = text.replace(old_toc_tail, new_toc_tail)

# Update List of Tables
old_lot = r"""\textbf{Table No.} & \textbf{Caption} & \textbf{Page No.} \\ \hline
Table 1.1 & System Assumptions and Operational Constraints & 8 \\
Table 2.1 & Comparative Analysis of Exploration, SLAM, and Swarm Methodologies & 17 \\
Table 2.2 & Physical and Dynamic Parameters of the Simulated Iris Quadrotor & 18 \\
Table 2.3 & Sensor Payload Specifications and Operational Characteristics & 19 \\
Table 2.4 & ROS 2 -- Gazebo Harmonic Bridge Topic Specifications & 20 \\
Table 2.5 & Software Platform Licensing Cost Analysis & 23 \\
Table 2.6 & Estimated Bill of Materials (BOM) for Physical 3-UAV Hardware Swarm Deployment & 24 \\
Table 2.7 & Operational Risk Assessment and Architectural Mitigation Matrix & 25 \\
\hline"""

new_lot = r"""\textbf{Table No.} & \textbf{Caption} & \textbf{Page No.} \\ \hline
Table 1.1 & System Assumptions and Operational Constraints & 8 \\
Table 2.1 & Comparative Analysis of Exploration, SLAM, and Swarm Methodologies & 17 \\
Table 2.2 & Physical and Dynamic Parameters of the Simulated Iris Quadrotor & 18 \\
Table 2.3 & Sensor Payload Specifications and Operational Characteristics & 19 \\
Table 2.4 & ROS 2 -- Gazebo Harmonic Bridge Topic Specifications & 20 \\
Table 2.5 & Software Platform Licensing Cost Analysis & 24 \\
Table 2.6 & Estimated Bill of Materials (BOM) for Physical 3-UAV Hardware Swarm Deployment & 24 \\
Table 2.7 & Operational Risk Assessment and Architectural Mitigation Matrix & 25 \\
Table 4.1 & ROS 2 Middleware Topic Dictionary and Interface Specifications & 40 \\
Table 4.2 & Algorithmic and Physical Parameter Specifications Governing Swarm Autonomy & 41 \\
\hline"""

text = text.replace(old_lot, new_lot)

# Update List of Figures
old_lof = r"""\textbf{Figure No.} & \textbf{Caption} & \textbf{Page No.} \\ \hline
Figure 1.1 & High-Level Operational Architecture of the 3-UAV Exploration Swarm & 4 \\
\hline"""

new_lof = r"""\textbf{Figure No.} & \textbf{Caption} & \textbf{Page No.} \\ \hline
Figure 1.1 & High-Level Operational Architecture of the 3-UAV Exploration Swarm & 4 \\
Figure 3.1 & High-Level Operational Architecture and Inter-Layer Dataflow Pipeline & 26 \\
Figure 3.2 & Multi-Robot Map Fusion Pipeline and Asymmetric Conservative Fusion Logic & 29 \\
Figure 3.3 & Flowchart of Algorithm 1: Greedy No-Overlap Frontier Assignment & 32 \\
Figure 4.1 & Gazebo Harmonic Simulation Arena Layout (24.0 m $\times$ 20.0 m) and Initial Swarm Deployment Poses & 37 \\
Figure 4.2 & Detailed ROS 2 Node Architecture and Inter-Node Topic Communication Graph & 39 \\
\hline"""

text = text.replace(old_lof, new_lof)

with open(TEX_FILE, "w", encoding="utf-8") as f:
    f.write(text)

print("TOC, LOF, LOT, and Table formatting updated successfully.")
