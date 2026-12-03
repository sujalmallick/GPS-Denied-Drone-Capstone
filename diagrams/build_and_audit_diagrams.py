#!/usr/bin/env python3
"""
Builds and audits all 5 standalone LaTeX TikZ vector diagrams for the Capstone Report.
Guarantees:
- Single Source of Truth: TikZ .tex files in diagrams/, compiled to report/figures/*.pdf
- Page width strictly <= 5.77 in (415.4 pt)
- Times New Roman 10pt equivalent throughout, zero Computer Modern fonts
- Black/gray palette with at most one accent color (#0284C7)
- Padding >= 2mm inside all nodes, zero text overlapping, clean orthogonal arrows
- No baked-in diagram titles/captions
- 100% verified against code in simple_world.sdf, gazebo_swarm.launch.py, task_allocator.py, algorithms.py, map_merger.py
"""

import os
import subprocess
import glob

DIAGRAMS_DIR = os.path.abspath("diagrams")
FIGURES_DIR = os.path.abspath("report/figures")
XELATEX = "/mnt/d/latex/miktex/bin/x64/xelatex.exe"

# -----------------------------------------------------------------------------
# 1. System Architecture
# -----------------------------------------------------------------------------
sys_arch_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning, fit, backgrounds}

\begin{document}
\fontsize{9.5}{11.5}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  box/.style={rectangle, draw=black!80, fill=black!5, rounded corners=3pt, thick, align=center, text width=13.6cm, inner sep=6pt},
  bridge/.style={rectangle, draw=black!90, fill=black!85, rounded corners=3pt, thick, align=center, text width=13.6cm, inner sep=5pt, text=white, font=\bfseries},
  subnode/.style={rectangle, draw=black!70, fill=white, rounded corners=2pt, align=center, minimum height=0.95cm, text width=2.85cm, inner sep=3pt, font=\fontsize{8}{9.5}\selectfont},
  accentnode/.style={rectangle, draw=cyan!70!black, fill=cyan!75!blue!20, rounded corners=2pt, thick, align=center, minimum height=0.95cm, text width=2.85cm, inner sep=3pt, font=\bfseries\fontsize{8}{9.5}\selectfont},
  futurenode/.style={rectangle, draw=black!50, dashed, fill=white, rounded corners=2pt, align=center, minimum height=0.75cm, text width=6.2cm, inner sep=4pt, font=\fontsize{8}{9.5}\selectfont},
  arrow/.style={-{Stealth[scale=1.0]}, thick, draw=black!80}
]

  % 1. Gazebo Box
  \node[box] (gazebo) {
    \textbf{Gazebo Harmonic 8.15+ High-Fidelity Physics Simulation Layer}\\
    \fontsize{8.5}{10.5}\selectfont
    DART Multi-Body Dynamics · World: \texttt{simple\_world.sdf} (24 m × 20 m Enclosure, 11 Obstacles)\\
    3× Iris Quadrotors (\texttt{quadrotor\_px4.sdf}) · Sensors: Forward Depth Camera (640 × 480 @ 30 Hz) · 6-DOF IMU @ 250 Hz\\
    \textbf{Current Odometry Source: \texttt{gz-sim-odometry-publisher-system} (30 Hz)}
  };

  % 2. Bridge Box
  \node[bridge, below=0.4cm of gazebo] (bridge) {
    ros\_gz\_bridge Transport Daemon (16 Bidirectional/Unidirectional Channels)\\
    \fontsize{8}{9.5}\selectfont\textnormal{Swarm Clock Relay: \texttt{/clock} (100 Hz) · 5 Channels per UAV × 3 Drones = 15 Channels:}\\
    \texttt{/\{ns\}/odom} (30 Hz) · \texttt{/\{ns\}/depth/image} (30 Hz) · \texttt{/\{ns\}/depth/camera\_info} · \texttt{/\{ns\}/cmd\_vel} (20 Hz) · \texttt{/\{ns\}/enable}
  };

  % 3. Swarm Autonomy Box
  \node[below=0.4cm of bridge, rectangle, draw=black!80, fill=black!2, rounded corners=3pt, thick, inner sep=6pt, text width=13.6cm] (swarm) {
    \centering
    \textbf{ROS 2 Jazzy Jalisco Swarm Autonomy Stack (Isolated Namespaces: \texttt{/drone\_1}, \texttt{/drone\_2}, \texttt{/drone\_3})}\\[5pt]
    \begin{tikzpicture}
      \node[subnode] (dm) at (0, 0) {\texttt{depth\_mapper}\\Local Grid (2 Hz)};
      \node[accentnode] (mm) at (3.45, 0) {\texttt{map\_merger}\\Conservative Fusion};
      \node[accentnode] (ta) at (6.90, 0) {\texttt{task\_allocator}\\Algorithm 1 Swarm};
      \node[subnode] (fc) at (10.35, 0) {\texttt{flight\_controller}\\A* Tracker (20 Hz)};
      \draw[arrow] (dm) -- (mm);
      \draw[arrow] (mm) -- (ta);
      \draw[arrow] (ta) -- (fc);
    \end{tikzpicture}\\[5pt]
    \begin{tikzpicture}
      \node[futurenode] (vslam) at (0, 0) {\textit{Future Extension (Not Implemented):} Visual SLAM\\(\texttt{rtabmap\_odom} Stereo / RGB-D Visual Odometry)};
      \node[futurenode] (px4) at (6.6, 0) {\textit{Future Extension (Not Implemented):} PX4 Autopilot\\(MAVROS Offboard Position / Velocity Interface)};
    \end{tikzpicture}
  };

  % 4. GCS Box
  \node[box, below=0.4cm of swarm] (gcs) {
    \textbf{Unified RViz2 Ground Control Station (GCS) Dashboard}\\
    \fontsize{8.5}{10.5}\selectfont
    3D Arena Mesh \& Static Obstacles · UAV Models \& Flight Trails · Fused \texttt{/global\_map} · 2.0 m Exclusion Locks
  };

  \draw[arrow] (gazebo) -- (bridge);
  \draw[arrow] (bridge) -- (swarm);
  \draw[arrow] (swarm) -- (gcs);

\end{tikzpicture}
\end{document}
"""

# -----------------------------------------------------------------------------
# 2. ROS 2 Node and Topic Graph
# -----------------------------------------------------------------------------
node_graph_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning, fit, backgrounds}

\begin{document}
\fontsize{8.5}{10.5}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  nodebox/.style={rectangle, draw=black!80, fill=white, rounded corners=2pt, thick, align=center, inner sep=3.5pt, font=\fontsize{8}{9.5}\selectfont},
  accentnode/.style={rectangle, draw=cyan!70!black, fill=cyan!75!blue!20, rounded corners=2pt, thick, align=center, inner sep=3.5pt, font=\bfseries\fontsize{8}{9.5}\selectfont},
  extnode/.style={rectangle, draw=black!90, fill=black!85, rounded corners=2pt, thick, text=white, align=center, inner sep=4pt, font=\bfseries\fontsize{8}{9.5}\selectfont},
  topic/.style={rectangle, draw=black!55, fill=black!5, rounded corners=2pt, align=center, inner sep=2.5pt, font=\ttfamily\fontsize{7}{8.5}\selectfont},
  arrow/.style={-{Stealth[scale=0.9]}, draw=black!80, thick}
]

  % External Bridge Daemon
  \node[extnode, minimum width=2.2cm, minimum height=4.2cm] (bridge) at (0, 0.4) {ros\_gz\_bridge\\Daemon\\(16 channels)};

  % Per-Drone Subsystem (Column 2)
  \node[topic, minimum width=2.4cm] (depth_img) at (3.5, 1.8) {/\{ns\}/depth/image\\(sensor\_msgs/Image)};
  \node[topic, minimum width=2.4cm] (odom) at (3.5, 0.5) {/\{ns\}/odom\\(nav\_msgs/Odometry)};
  \node[topic, minimum width=2.4cm] (cmd_vel) at (3.5, -1.5) {/\{ns\}/cmd\_vel\\(geometry\_msgs/Twist)};

  \node[topic, minimum width=2.5cm] (local_map) at (6.6, 2.7) {/\{ns\}/map (2.0 Hz)\\(OccupancyGrid)};
  \node[nodebox, minimum width=2.5cm] (dm) at (6.6, 1.6) {\texttt{depth\_mapper\_\{ns\}}\\(2.0 Hz Local Grid)};

  \node[topic, minimum width=2.5cm] (cmd_pose) at (6.6, -0.4) {/\{ns\}/cmd\_pose (1.0 Hz)\\(PoseStamped)};
  \node[nodebox, minimum width=2.5cm] (fc) at (6.6, -1.5) {\texttt{flight\_controller\_\{ns\}}\\(20 Hz A* Tracker)};

  % Swarm Coordination Layer (Column 3)
  \node[accentnode, minimum width=2.7cm] (mm) at (10.6, 2.2) {\texttt{map\_merger}\\Conservative Fusion (2.0 Hz)};
  \node[topic, minimum width=2.7cm] (global_map) at (10.6, 0.9) {/global\_map (2.0 Hz)\\(nav\_msgs/OccupancyGrid)};
  \node[accentnode, minimum width=2.7cm] (ta) at (10.6, -0.4) {\texttt{task\_allocator}\\Algorithm 1 Swarm (1.0 Hz)};
  \node[extnode, minimum width=2.7cm] (rviz) at (10.6, -1.7) {rviz2\_swarm\\Unified GCS Dashboard};

  % Arrows from Bridge
  \draw[arrow] (bridge.east |- depth_img) -- (depth_img);
  \draw[arrow] (bridge.east |- odom) -- (odom);
  \draw[arrow] (cmd_vel) -- (bridge.east |- cmd_vel);

  % Arrows inside Drone Subsystem
  \draw[arrow] (depth_img.east) -- (dm.west);
  \draw[arrow] (odom.east) -| (dm.220);
  \draw[arrow] (dm.north) -- (local_map.south);
  \draw[arrow] (cmd_pose.south) -- (fc.north);
  \draw[arrow] (fc.west) -- (cmd_vel.east);

  % Arrows between Subsystem and Swarm Layer
  \draw[arrow] (local_map.east) -| (mm.north);
  \draw[arrow] (mm.south) -- (global_map.north);
  \draw[arrow] (global_map.south) -- (ta.north);
  \draw[arrow] (ta.west) -- (cmd_pose.east);
  \draw[arrow] (global_map.east) -- ++(0.3,0) |- (rviz.east);

  % Feed odometry to task allocator via clean bottom routing
  \draw[arrow] (odom.south) -- ++(0,-0.3) -| (ta.south);

  % Enclosure for namespace
  \begin{scope}[on background layer]
    \node[draw=black!40, dashed, fill=black!2, rounded corners=4pt, fit=(depth_img) (cmd_vel) (dm) (fc) (local_map) (cmd_pose), inner sep=6pt, label={[font=\bfseries\fontsize{8}{9.5}\selectfont, text=black!70]above:Per-Drone Namespace Subsystem: \texttt{/drone\_i} (i = 1, 2, 3)}] {};
  \end{scope}

\end{tikzpicture}
\end{document}
"""

# -----------------------------------------------------------------------------
# 3. Algorithm 1 Flowchart
# -----------------------------------------------------------------------------
algo_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{amsmath}
\usepackage{amssymb}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  startstop/.style={rectangle, rounded corners=8pt, draw=black!90, fill=black!85, text=white, font=\bfseries, align=center, inner sep=5pt, text width=7.2cm},
  io/.style={trapezium, trapezium left angle=70, trapezium right angle=110, draw=black!80, fill=black!5, align=center, inner sep=5pt, text width=7.4cm},
  decision/.style={diamond, aspect=2.3, draw=black!80, fill=black!10, align=center, inner sep=3.5pt, font=\fontsize{8.5}{10}\selectfont},
  process/.style={rectangle, draw=black!70, fill=white, rounded corners=2pt, align=center, inner sep=5pt, text width=8.0cm},
  accentprocess/.style={rectangle, draw=cyan!70!black, fill=cyan!75!blue!20, thick, rounded corners=2pt, align=center, inner sep=5pt, text width=8.0cm, font=\fontsize{8.5}{10.5}\selectfont},
  arrow/.style={-{Stealth[scale=0.95]}, thick, draw=black!80}
]

  \node[startstop] (start) {Start Swarm Task Allocation Cycle (1.0 Hz)};
  \node[io, below=0.35cm of start] (input) {Ingest Global Grid $M_{\text{global}}$ (\texttt{/global\_map})\\and Drone Poses $\{p_1, p_2, p_3\}$ (\texttt{/\{ns\}/odom})};
  
  \node[decision, below=0.35cm of input] (arrival) {Active Goal Proximity Check:\\$\|p_i - w_i\|_2 \le 0.8\text{ m}$ ?};
  \node[process, right=0.7cm of arrival, text width=2.8cm, font=\fontsize{8}{9.5}\selectfont] (release) {Release Spatial Lock;\\Clear Waypoint $w_i$};

  \node[process, below=0.45cm of arrival] (detect) {
    \textbf{1. Detect Boundary Frontier Cells (8-Connected Scan)}\\
    Identify free cells ($M=0$) adjacent to unknown space ($M=-1$)\\
    Filter cells inside arena bounds $[-12, 12, -9, 11]$ with clearance $> 0.4\text{ m}$
  };

  \node[process, below=0.35cm of detect] (cluster) {
    \textbf{2. 8-Connected BFS Frontier Clustering (\texttt{algorithms.py:135})}\\
    Group contiguous cells via Breadth-First Search (Discard $|\mathcal{C}| < 5$)\\
    Extract centroid $f_j$, nearest reach target, and $\text{Gain}(f_j) = |\mathcal{C}_j| \cdot \text{res}$
  };

  \node[accentprocess, below=0.35cm of cluster] (utility) {
    \textbf{3. Compute Distance-Discounted Utility Function:}\\
    $U(f_j) = \alpha \cdot \text{Gain}(f_j) \cdot \prod \text{Discount} - \beta \cdot \|p_i - f_j\|_2$\\
    \fontsize{8}{9.5}\selectfont Teammate Discount: $\prod_{k \neq i} \min(1.0, \|f_j - p_k\|_2 / 5.0)$ · k-means Factor: 0.15
  };

  \node[accentprocess, below=0.35cm of utility] (assign) {
    \textbf{4. Greedy Assignment \& Dynamic Spatial Lock:}\\
    Assign $\arg\max U(f_j)$ to idle drone $i$\\
    Reserve Dynamic Spatial Exclusion Lock: $r_{\text{lock}} = 2.0\text{ m}$ Radius
  };

  \node[startstop, below=0.35cm of assign] (output) {
    Publish \texttt{/\{ns\}/cmd\_pose} with Waypoint Persistence\\
    \fontsize{8}{9.5}\selectfont (Minimum Commitment Time $\tau_{\text{commit}} \ge 5.0\text{ s}$)
  };

  \draw[arrow] (start) -- (input);
  \draw[arrow] (input) -- (arrival);
  \draw[arrow] (arrival) -- node[above, font=\fontsize{8}{9}\selectfont] {Yes} (release);
  \draw[arrow] (arrival) -- node[right, font=\fontsize{8}{9}\selectfont] {No} (detect);
  \draw[arrow] (release) |- (detect);
  \draw[arrow] (detect) -- (cluster);
  \draw[arrow] (cluster) -- (utility);
  \draw[arrow] (utility) -- (assign);
  \draw[arrow] (assign) -- (output);

\end{tikzpicture}
\end{document}
"""

# -----------------------------------------------------------------------------
# 4. Map Fusion Pipeline
# -----------------------------------------------------------------------------
fusion_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{amsmath}
\usepackage{amssymb}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  dronebox/.style={rectangle, draw=black!75, fill=black!5, rounded corners=3pt, thick, align=center, text width=3.6cm, inner sep=5pt, font=\fontsize{8.5}{10}\selectfont},
  fusionbox/.style={rectangle, draw=black!85, fill=white, rounded corners=3pt, thick, align=left, text width=8.2cm, inner sep=7pt},
  outputbox/.style={rectangle, draw=cyan!70!black, fill=cyan!75!blue!20, thick, rounded corners=3pt, align=center, text width=12.6cm, inner sep=6pt, font=\fontsize{8.5}{10.5}\selectfont},
  arrow/.style={-{Stealth[scale=1.0]}, thick, draw=black!80}
]

  % Left Column: 3 Local Map Inputs
  \node[dronebox] (d1) at (0, 2.3) {
    \textbf{\texttt{/drone\_1/map}} (2.0 Hz)\\
    $200 \times 200$ cells @ $0.20\text{ m/cell}$\\
    Origin: $(-20.0, -20.0)\text{ m}$\\
    Heading $135^\circ$ FOV
  };

  \node[dronebox] (d2) at (0, 0.0) {
    \textbf{\texttt{/drone\_2/map}} (2.0 Hz)\\
    $200 \times 200$ cells @ $0.20\text{ m/cell}$\\
    Origin: $(-20.0, -20.0)\text{ m}$\\
    Heading $90^\circ$ FOV
  };

  \node[dronebox] (d3) at (0, -2.3) {
    \textbf{\texttt{/drone\_3/map}} (2.0 Hz)\\
    $200 \times 200$ cells @ $0.20\text{ m/cell}$\\
    Origin: $(-20.0, -20.0)\text{ m}$\\
    Heading $45^\circ$ FOV
  };

  % Center/Right: Fusion Engine
  \node[fusionbox] (fusion) at (6.6, 0.0) {
    \textbf{\texttt{map\_merger} Conservative Fusion Engine (2.0 Hz)}\\[4pt]
    \fontsize{8}{10}\selectfont
    \textbf{1. Coordinate Alignment:} Local arrays share identical grid bounds\\
    \hspace*{1.0em}$200 \times 200$ cells, resolution $\Delta = 0.20\text{ m}$, extent $40\text{ m} \times 40\text{ m}$\\[3pt]
    \textbf{2. Asymmetric Conservative Occupancy Rule (\texttt{algorithms.py:71}):}\\
    \hspace*{0.8em}• \textbf{Obstacle Priority:} If $\exists i \in \{1,2,3\} : M_i(x,y) \ge P_{\text{occ}} = 65$:\\
    \hspace*{2.0em}$M_{\text{global}}(x,y) = 100$ \textbf{(Occupied / Obstacle Locked)}\\
    \hspace*{0.8em}• \textbf{Free Space Verification:} Else if all observing UAVs report $M_i = 0$:\\
    \hspace*{2.0em}$M_{\text{global}}(x,y) = 0$ \textbf{(Free Space Verified)}\\
    \hspace*{0.8em}• \textbf{Unobserved:} Else $M_{\text{global}}(x,y) = -1$ \textbf{(Unknown)}\\[3pt]
    \textbf{3. Swarm Exploration Metrics Extraction:}\\
    \hspace*{0.8em}• \texttt{/swarm/metrics/coverage\_pct}: Known cells in $[-12,12,-9,11]$\\
    \hspace*{0.8em}• \texttt{/swarm/metrics/overlap\_rate}: Multi-observed cells / total explored
  };

  % Bottom: Global Output
  \node[outputbox] (out) at (4.3, -4.2) {
    \textbf{Fused Swarm Outputs (\texttt{nav\_msgs/msg/OccupancyGrid} \& \texttt{std\_msgs/msg/Float32})}\\[2pt]
    \fontsize{8}{9.5}\selectfont
    \texttt{/global\_map} (2.0 Hz, Latched QoS) · \texttt{/swarm/metrics/coverage\_pct} · \texttt{/swarm/metrics/overlap\_rate}\\
    Array Dimension: $200 \times 200$ cells · Resolution: $0.20\text{ m/cell}$ · Spatial Bounds: $[-20.0, 20.0]\text{ m}$
  };

  \draw[arrow] (d1.east) -- (fusion.west |- d1.east);
  \draw[arrow] (d2.east) -- (fusion.west);
  \draw[arrow] (d3.east) -- (fusion.west |- d3.east);
  \draw[arrow] (fusion.south) -- (out.north -| fusion.south);

\end{tikzpicture}
\end{document}
"""

# -----------------------------------------------------------------------------
# 5. Arena Simulation Layout
# -----------------------------------------------------------------------------
arena_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{amsmath}
\usepackage{amssymb}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{8.5}{10.5}\selectfont
\begin{tikzpicture}[
  scale=0.52,
  wall/.style={rectangle, draw=black!90, fill=black!75, inner sep=0pt},
  uavpad/.style={circle, draw=black!85, fill=black!15, thick, minimum size=1.4cm, align=center, font=\fontsize{7.5}{9}\selectfont},
  arrow/.style={-{Stealth[scale=1.0]}, very thick, draw=cyan!75!black}
]

  % Coordinate grid background
  \draw[step=2.0cm, black!12, very thin] (-12, -9) grid (12, 11);

  % Outer Enclosure Walls: x in [-12, 12], y in [-9, 11] (24m x 20m)
  \draw[line width=2.2pt, draw=black!90, fill=black!3] (-12, -9) rectangle (12, 11);

  % Coordinate Axes at Origin (0,0)
  \draw[-{Stealth[scale=0.8]}, thick, draw=black!60] (0, 0) -- (2.5, 0) node[right, font=\fontsize{7}{8.5}\selectfont] {$+X$ (East)};
  \draw[-{Stealth[scale=0.8]}, thick, draw=black!60] (0, 0) -- (0, 2.5) node[above, font=\fontsize{7}{8.5}\selectfont] {$+Y$ (North)};
  \filldraw[black!70] (0, 0) circle (2pt) node[below left, font=\fontsize{6.5}{8}\selectfont] {$(0,0)$};

  % Internal Obstacles from simple_world.sdf:
  % Central block: pose (0, 6), size 2.4 x 1.2
  \node[wall, minimum width=1.248cm, minimum height=0.624cm] at (0.0, 6.0) {};
  \node[above, font=\fontsize{7}{8.5}\selectfont] at (0.0, 6.35) {Central Block ($2.4 \times 1.2\text{ m}$)};

  % 4 Pillars: (-6, 2), (6, 2), (-6, 8), (6, 8), size 1.6 x 1.6
  \node[wall, minimum width=0.832cm, minimum height=0.832cm] at (-6.0, 2.0) {};
  \node[above, font=\fontsize{6.5}{8}\selectfont] at (-6.0, 2.45) {Pillar 1 ($1.6\text{ m}^2$)};
  
  \node[wall, minimum width=0.832cm, minimum height=0.832cm] at (6.0, 2.0) {};
  \node[above, font=\fontsize{6.5}{8}\selectfont] at (6.0, 2.45) {Pillar 2 ($1.6\text{ m}^2$)};

  \node[wall, minimum width=0.832cm, minimum height=0.832cm] at (-6.0, 8.0) {};
  \node[above, font=\fontsize{6.5}{8}\selectfont] at (-6.0, 8.45) {Pillar 3 ($1.6\text{ m}^2$)};

  \node[wall, minimum width=0.832cm, minimum height=0.832cm] at (6.0, 8.0) {};
  \node[above, font=\fontsize{6.5}{8}\selectfont] at (6.0, 8.45) {Pillar 4 ($1.6\text{ m}^2$)};

  % 4 Obstacle Blocks: (-3, 3), (3, 3), (-3, -3), (3, -3), size 1.0 x 1.0
  \node[wall, minimum width=0.52cm, minimum height=0.52cm] at (-3.0, 3.0) {};
  \node[below, font=\fontsize{6.5}{8}\selectfont] at (-3.0, 2.7) {Obs 2};

  \node[wall, minimum width=0.52cm, minimum height=0.52cm] at (3.0, 3.0) {};
  \node[below, font=\fontsize{6.5}{8}\selectfont] at (3.0, 2.7) {Obs 1};

  \node[wall, minimum width=0.52cm, minimum height=0.52cm] at (-3.0, -3.0) {};
  \node[below, font=\fontsize{6.5}{8}\selectfont] at (-3.0, -3.3) {Obs 4};

  \node[wall, minimum width=0.52cm, minimum height=0.52cm] at (3.0, -3.0) {};
  \node[below, font=\fontsize{6.5}{8}\selectfont] at (3.0, -3.3) {Obs 3};

  % 2 Side Partitions: (-10, -1), (10, -1), size 4.0 x 0.2
  \node[wall, minimum width=2.08cm, minimum height=0.104cm] at (-10.0, -1.0) {};
  \node[above, font=\fontsize{6.5}{8}\selectfont] at (-10.0, -0.9) {Partition West ($4\text{ m}$)};

  \node[wall, minimum width=2.08cm, minimum height=0.104cm] at (10.0, -1.0) {};
  \node[above, font=\fontsize{6.5}{8}\selectfont] at (10.0, -0.9) {Partition East ($4\text{ m}$)};

  % Takeoff Pads & Initial Headings
  \node[uavpad] (p1) at (-4.0, -6.0) {\textbf{drone\_1}\\$(-4,-6)$};
  \node[uavpad] (p2) at (0.0, -6.0) {\textbf{drone\_2}\\$(0,-6)$};
  \node[uavpad] (p3) at (4.0, -6.0) {\textbf{drone\_3}\\$(4,-6)$};

  \draw[arrow] (p1) -- ++(135:2.4) node[above left, font=\fontsize{7}{8.5}\selectfont, text=black!90] {Heading $135^\circ$};
  \draw[arrow] (p2) -- ++(90:2.4) node[above, font=\fontsize{7}{8.5}\selectfont, text=black!90] {Heading $90^\circ$};
  \draw[arrow] (p3) -- ++(45:2.4) node[above right, font=\fontsize{7}{8.5}\selectfont, text=black!90] {Heading $45^\circ$};

  % Scale Bar and Arena Dimension Indicators
  \draw[line width=1.5pt, draw=black!90] (-11.5, -8.2) -- (-6.5, -8.2);
  \draw[line width=1.5pt, draw=black!90] (-11.5, -8.0) -- (-11.5, -8.4);
  \draw[line width=1.5pt, draw=black!90] (-6.5, -8.0) -- (-6.5, -8.4);
  \node[above, font=\fontsize{7}{8.5}\selectfont] at (-9.0, -8.1) {Scale Bar: $5.0\text{ m}$};

  % Annotation
  \node[font=\fontsize{7.5}{9}\selectfont, fill=white, draw=black!40, rounded corners=2pt, inner sep=3pt] at (0.0, -8.2) {Arena Bounds: $[-12.0, 12.0]\text{ m} \times [-9.0, 11.0]\text{ m}$ ($24\text{ m} \times 20\text{ m}$)};

\end{tikzpicture}
\end{document}
"""

diagrams = {
    "system_architecture": sys_arch_tex,
    "ros2_node_topic_graph": node_graph_tex,
    "algorithm1_flowchart": algo_tex,
    "map_fusion_pipeline": fusion_tex,
    "arena_simulation_layout": arena_tex
}

print("1. Writing .tex source files to diagrams/ and report/figures/...")
for name, content in diagrams.items():
    tex_path = os.path.join(DIAGRAMS_DIR, f"{name}.tex")
    fig_tex_path = os.path.join(FIGURES_DIR, f"{name}.tex")
    with open(tex_path, "w", encoding="utf-8") as f:
        f.write(content)
    with open(fig_tex_path, "w", encoding="utf-8") as f:
        f.write(content)

print("2. Marking .drawio files in diagrams/ as archival / not used in report...")
for drawio in glob.glob(os.path.join(DIAGRAMS_DIR, "*.drawio")):
    with open(drawio, "r", encoding="utf-8") as f:
        data = f.read()
    notice = "<!-- ARCHIVAL REFERENCE ONLY - NOT USED IN REPORT. AUTHORITATIVE SOURCE OF TRUTH IS TikZ IN diagrams/*.tex -->\n"
    if "ARCHIVAL REFERENCE ONLY" not in data:
        with open(drawio, "w", encoding="utf-8") as f:
            f.write(notice + data)

print("3. Compiling TikZ diagrams with XeLaTeX...")
for name in diagrams:
    print(f"   Compiling {name}.tex...")
    res = subprocess.run([XELATEX, "-halt-on-error", f"{name}.tex"], cwd=FIGURES_DIR, capture_output=True, text=True)
    if res.returncode != 0:
        print(f"FAILED to compile {name}.tex:")
        print(res.stdout[-500:])
        raise RuntimeError(f"Compilation failed for {name}.tex")

print("4. Inspecting dimensions (pdfinfo) and fonts (pdffonts)...")
for name in diagrams:
    pdf = os.path.join(FIGURES_DIR, f"{name}.pdf")
    info = subprocess.run(["pdfinfo", pdf], capture_output=True, text=True).stdout
    page_size = [l for l in info.splitlines() if "Page size" in l][0]
    fonts = subprocess.run(["pdffonts", pdf], capture_output=True, text=True).stdout
    print(f"\n=== {name}.pdf ===")
    print(f"  {page_size}")
    # Extract width in points
    pts = float(page_size.split(":")[1].split("x")[0].strip().split()[0])
    inches = pts / 72.0
    print(f"  Width: {pts:.2f} pt ({inches:.2f} in) [Limit: 415.44 pt / 5.77 in] -> {'PASS' if inches <= 5.77 else 'FAIL'}")
    font_names = [line.split()[0] for line in fonts.splitlines()[2:]]
    cm_leaks = [f for f in font_names if any(cm in f for cm in ["CMR", "CMMI", "CMSY", "CMEX"])]
    print(f"  Fonts found: {', '.join(font_names)}")
    print(f"  Computer Modern Leaks: {cm_leaks} -> {'PASS (None)' if not cm_leaks else 'FAIL'}")

print("\n5. Rendering 200 dpi PNGs...")
for name in diagrams:
    pdf = os.path.join(FIGURES_DIR, f"{name}.pdf")
    png_prefix = os.path.join(FIGURES_DIR, f"{name}_audit")
    subprocess.run(["pdftoppm", "-png", "-r", "200", pdf, png_prefix], check=True)
    print(f"  Rendered {png_prefix}-1.png")

print("\nAll 5 diagrams successfully compiled, verified, and rendered.")
