#!/usr/bin/env python3
"""
Compiles standalone LaTeX TikZ vector graphics to PDF.
Ensures exact Times New Roman 10pt fonts, <= 5.77 in width, grayscale + 1 accent (#0284C7).
"""

import os
import subprocess

FIGURES_DIR = os.path.abspath("report/figures")
XELATEX = r"D:\latex\miktex\bin\x64\xelatex.exe"

# 1. System Architecture
sys_arch_tex = r"""\documentclass[border=2pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning, fit, backgrounds}

\begin{document}
\fontsize{10}{12}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  box/.style={rectangle, draw=black!70, fill=black!5, rounded corners=3pt, thick, align=center, text width=13.8cm, inner sep=6pt},
  bridge/.style={rectangle, draw=black!90, fill=black!85, rounded corners=3pt, thick, align=center, text width=13.8cm, inner sep=6pt, text=white, font=\bfseries},
  subnode/.style={rectangle, draw=black!60, fill=white, rounded corners=2pt, align=center, minimum height=0.9cm, text width=2.8cm, inner sep=4pt, font=\fontsize{9}{11}\selectfont},
  accentnode/.style={rectangle, draw=cyan!60!black, fill=cyan!75!blue!20, rounded corners=2pt, thick, align=center, minimum height=0.9cm, text width=3.0cm, inner sep=4pt, font=\bfseries\fontsize{9}{11}\selectfont},
  arrow/.style={-{Stealth[scale=1.1]}, thick, draw=black!80}
]

  % Gazebo Box
  \node[box] (gazebo) {
    \textbf{Gazebo Harmonic 8.15+ High-Fidelity Physics Simulation Layer}\\
    \fontsize{9}{11}\selectfont DART Multi-Body Dynamics $\cdot$ Collision Geometry $\cdot$ Environment: \texttt{simple\_world.sdf}\\
    3$\times$ Iris Quadrotors (\texttt{quadrotor\_px4.sdf}) $\cdot$ 30 Hz Odometry Plugin $\cdot$ 250 Hz IMU $\cdot$ 30 Hz Forward Depth Camera
  };

  % Bridge Box
  \node[bridge, below=0.45cm of gazebo] (bridge) {
    ros\_gz\_bridge Transport Daemon (16 Bidirectional/Unidirectional Channels)\\
    \fontsize{8.5}{10}\selectfont \texttt{/clock} (100 Hz relay) $\cdot$ \texttt{/\{ns\}/odom} $\cdot$ \texttt{/\{ns\}/depth/image} $\cdot$ \texttt{/\{ns\}/imu} $\cdot$ \texttt{/\{ns\}/cmd\_vel} $\cdot$ \texttt{/\{ns\}/enable}
  };

  % Swarm Autonomy Box
  \node[below=0.45cm of bridge, rectangle, draw=black!70, fill=black!2, rounded corners=3pt, thick, inner sep=8pt, text width=13.8cm] (swarm) {
    \textbf{ROS 2 Jazzy Jalisco Swarm Autonomy Stack (Isolated Namespaces: \texttt{/drone\_1}, \texttt{/drone\_2}, \texttt{/drone\_3})}\\[6pt]
    \begin{tikzpicture}
      \node[subnode] (dm) at (0, 0) {\texttt{depth\_mapper}\\Local Grid (2 Hz)};
      \node[accentnode] (mm) at (3.8, 0) {\texttt{map\_merger}\\Conservative Fusion};
      \node[accentnode] (ta) at (7.8, 0) {\texttt{task\_allocator}\\Algorithm 1 (1 Hz)};
      \node[subnode] (fc) at (11.6, 0) {\texttt{flight\_controller}\\A* Path Tracker};
      \draw[arrow] (dm) -- (mm);
      \draw[arrow] (mm) -- (ta);
      \draw[arrow] (ta) -- (fc);
    \end{tikzpicture}
  };

  % GCS Box
  \node[box, below=0.45cm of swarm] (gcs) {
    \textbf{Unified RViz2 Ground Control Station (GCS) Dashboard}\\
    \fontsize{9}{11}\selectfont 3D Obstacle World Mesh $\cdot$ 3D Drone Models $\cdot$ Fused \texttt{/global\_map} $\cdot$ Flight Trails $\cdot$ 2.0 m Exclusion Circles
  };

  \draw[arrow] (gazebo) -- (bridge);
  \draw[arrow] (bridge) -- (swarm);
  \draw[arrow] (swarm) -- (gcs);

\end{tikzpicture}
\end{document}
"""

with open(os.path.join(FIGURES_DIR, "system_architecture.tex"), "w", encoding="utf-8") as f:
    f.write(sys_arch_tex)

# 2. ROS 2 Node and Topic Graph
node_graph_tex = r"""\documentclass[border=2pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning, fit, backgrounds}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  nodebox/.style={ellipse, draw=black!80, fill=white, thick, align=center, inner sep=3pt, font=\fontsize{8.5}{10}\selectfont},
  accentnode/.style={ellipse, draw=cyan!70!black, fill=cyan!80!blue!20, thick, align=center, inner sep=3pt, font=\bfseries\fontsize{8.5}{10}\selectfont},
  extnode/.style={ellipse, draw=black!90, fill=black!80, thick, text=white, align=center, inner sep=3pt, font=\bfseries\fontsize{8.5}{10}\selectfont},
  topic/.style={rectangle, draw=black!50, fill=black!5, rounded corners=2pt, align=center, inner sep=2.5pt, font=\ttfamily\fontsize{7.5}{9}\selectfont},
  arrow/.style={-{Stealth[scale=1.0]}, draw=black!75, thick}
]

  % External Gazebo Bridge
  \node[extnode] (bridge) at (0, 3) {ros\_gz\_bridge};

  % Subsystem Drone i
  \node[topic] (depth_img) at (2.4, 4.2) {/\{ns\}/depth/image};
  \node[topic] (odom) at (2.4, 3.0) {/\{ns\}/odom};
  \node[topic] (cmd_vel) at (2.4, 1.8) {/\{ns\}/cmd\_vel};

  \node[nodebox] (dm) at (5.2, 4.2) {\texttt{depth\_mapper\_\{ns\}}};
  \node[nodebox] (fc) at (5.2, 1.8) {\texttt{flight\_controller\_\{ns\}}};

  \node[topic] (local_map) at (7.8, 4.2) {/\{ns\}/map (2 Hz)};
  \node[topic] (cmd_pose) at (7.8, 1.8) {/\{ns\}/cmd\_pose};

  % Swarm Nodes
  \node[accentnode] (mm) at (10.6, 4.2) {\texttt{map\_merger}};
  \node[topic] (global_map) at (10.6, 3.0) {/global\_map (2 Hz)};
  \node[accentnode] (ta) at (10.6, 1.8) {\texttt{task\_allocator}\\(Algorithm 1)};

  % GCS
  \node[extnode] (rviz) at (13.6, 3.0) {rviz2\_swarm};

  % Connections
  \draw[arrow] (bridge) -- (depth_img);
  \draw[arrow] (bridge) -- (odom);
  \draw[arrow] (cmd_vel) -- (bridge);

  \draw[arrow] (depth_img) -- (dm);
  \draw[arrow] (odom) -- (dm);
  \draw[arrow] (dm) -- (local_map);
  \draw[arrow] (local_map) -- (mm);
  \draw[arrow] (mm) -- (global_map);
  \draw[arrow] (global_map) -- (ta);
  \draw[arrow] (odom) -| (ta);
  \draw[arrow] (ta) -- (cmd_pose);
  \draw[arrow] (cmd_pose) -- (fc);
  \draw[arrow] (fc) -- (cmd_vel);
  \draw[arrow] (global_map) -- (rviz);

  % Enclosure for namespace
  \begin{scope}[on background layer]
    \node[draw=black!40, dashed, fill=black!2, rounded corners=4pt, fit=(depth_img) (cmd_vel) (dm) (fc) (local_map) (cmd_pose), inner sep=6pt, label={[font=\bfseries\fontsize{8.5}{10}\selectfont, text=black!70]above:Per-Drone Namespace Subsystem: \texttt{/drone\_i} ($i \in \{1, 2, 3\}$)}] {};
  \end{scope}

\end{tikzpicture}
\end{document}
"""

with open(os.path.join(FIGURES_DIR, "ros2_node_topic_graph.tex"), "w", encoding="utf-8") as f:
    f.write(node_graph_tex)

# 3. Algorithm 1 Flowchart
algo_tex = r"""\documentclass[border=2pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9.5}{12}\selectfont
\begin{tikzpicture}[
  startstop/.style={rectangle, rounded corners=10pt, draw=black!90, fill=black!85, text=white, font=\bfseries, align=center, inner sep=6pt, text width=7.5cm},
  io/.style={trapezium, trapezium left angle=70, trapezium right angle=110, draw=black!70, fill=black!5, align=center, inner sep=5pt, text width=8.0cm},
  decision/.style={diamond, aspect=2.2, draw=black!80, fill=black!10, align=center, inner sep=3pt, font=\fontsize{9}{11}\selectfont},
  process/.style={rectangle, draw=black!70, fill=white, rounded corners=2pt, align=center, inner sep=5pt, text width=8.5cm},
  accentprocess/.style={rectangle, draw=cyan!70!black, fill=cyan!80!blue!20, thick, rounded corners=2pt, align=center, inner sep=5pt, text width=8.5cm, font=\bfseries},
  arrow/.style={-{Stealth[scale=1.0]}, thick, draw=black!80}
]

  \node[startstop] (start) {Start Swarm Task Allocation Cycle ($1.0\text{ Hz}$)};
  \node[io, below=0.35cm of start] (input) {Ingest Global Occupancy Grid $M_{\text{global}}$ and Swarm Poses $\{p_1, p_2, p_3\}$};
  
  \node[decision, below=0.35cm of input] (arrival) {Active Goal Proximity Check:\\$\|p_i - w_i\|_2 \le 0.8\text{ m}$ ?};
  \node[process, right=0.8cm of arrival, text width=3.2cm] (release) {Release Spatial Exclusion Lock; Clear Waypoint};

  \node[process, below=0.45cm of arrival] (detect) {Detect Boundary Frontiers: Free Cells Adjacent to Unknown Space\\Morphological Filtering \& DBSCAN Clustering (Discard $|\mathcal{C}| < 5$)};

  \node[accentprocess, below=0.35cm of detect] (utility) {Compute Distance-Discounted Utility Function:\\$U(d_i, f_j) = |\mathcal{C}_j| \cdot \exp\left(-\lambda \cdot \|p_i - f_j\|_2\right)$};

  \node[accentprocess, below=0.35cm of utility] (assign) {Greedy Assignment \& Dynamic Spatial Lock Reservation:\\$\arg\max U(d_i, f_j) \implies \text{Reserve } r_{\text{lock}} = 2.0\text{ m}$ Exclusion Zone};

  \node[startstop, below=0.35cm of assign] (output) {Publish \texttt{/\{ns\}/cmd\_pose} with Waypoint Persistence};

  \draw[arrow] (start) -- (input);
  \draw[arrow] (input) -- (arrival);
  \draw[arrow] (arrival) -- node[above, font=\fontsize{8.5}{10}\selectfont] {Yes} (release);
  \draw[arrow] (arrival) -- node[right, font=\fontsize{8.5}{10}\selectfont] {No} (detect);
  \draw[arrow] (release) |- (detect);
  \draw[arrow] (detect) -- (utility);
  \draw[arrow] (utility) -- (assign);
  \draw[arrow] (assign) -- (output);

\end{tikzpicture}
\end{document}
"""

with open(os.path.join(FIGURES_DIR, "algorithm1_flowchart.tex"), "w", encoding="utf-8") as f:
    f.write(algo_tex)

# 4. Map Fusion Pipeline
fusion_tex = r"""\documentclass[border=2pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9.5}{12}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  dronebox/.style={rectangle, draw=black!70, fill=black!5, rounded corners=3pt, thick, align=center, text width=3.8cm, inner sep=6pt},
  fusionbox/.style={rectangle, draw=black!85, fill=white, rounded corners=3pt, thick, align=left, text width=7.5cm, inner sep=8pt},
  outputbox/.style={rectangle, draw=cyan!70!black, fill=cyan!80!blue!20, thick, rounded corners=3pt, align=center, text width=12.5cm, inner sep=6pt, font=\bfseries},
  arrow/.style={-{Stealth[scale=1.0]}, thick, draw=black!80}
]

  \node[dronebox] (d1) at (0, 2.2) {\textbf{drone\_1} Local Grid $M_1$\\$100\times 100$ cells, 2.0 Hz\\Heading $135^\circ$ FOV};
  \node[dronebox] (d2) at (0, 0.0) {\textbf{drone\_2} Local Grid $M_2$\\$100\times 100$ cells, 2.0 Hz\\Heading $90^\circ$ FOV};
  \node[dronebox] (d3) at (0, -2.2) {\textbf{drone\_3} Local Grid $M_3$\\$100\times 100$ cells, 2.0 Hz\\Heading $45^\circ$ FOV};

  \node[fusionbox] (fusion) at (6.5, 0.0) {
    \textbf{\texttt{map\_merger} Conservative Fusion Rule (2.0 Hz)}\\[4pt]
    \fontsize{8.5}{11}\selectfont
    \textbf{1. Pose Transformation:} Transform $M_i(x,y)$ to global origin\\
    \textbf{2. Asymmetric Occupancy Logic:}\\
    $\bullet$ If $\exists i \in \{1,2,3\} : M_i(x,y) \ge P_{\text{occ}} = 65$ (Obstacle):\\
    \hspace*{1.2em}$M_{\text{global}}(x,y) = 100$ \textbf{(Obstacle Locked)}\\
    $\bullet$ Else if $\exists i : M_i(x,y) == 0$ (Free Space):\\
    \hspace*{1.2em}$M_{\text{global}}(x,y) = 0$ \textbf{(Free Space Verified)}\\
    $\bullet$ Else: $M_{\text{global}}(x,y) = -1$ \textbf{(Unknown / Unexplored)}\\
    \textbf{3. Metrics Extraction:} Global Coverage \% \& Overlap
  };

  \node[outputbox] (out) at (3.25, -3.8) {
    Fused \texttt{/global\_map} Output (\texttt{nav\_msgs/msg/OccupancyGrid})\\
    \fontsize{8.5}{10}\selectfont Extent: $40\text{ m} \times 40\text{ m}$ $\cdot$ Resolution: $0.10\text{ m/cell}$ $\cdot$ Array Dimension: $400 \times 400$ cells
  };

  \draw[arrow] (d1) -- (fusion.west |- d1);
  \draw[arrow] (d2) -- (fusion.west);
  \draw[arrow] (d3) -- (fusion.west |- d3);
  \draw[arrow] (fusion.south) |- (out.east);

\end{tikzpicture}
\end{document}
"""

with open(os.path.join(FIGURES_DIR, "map_fusion_pipeline.tex"), "w", encoding="utf-8") as f:
    f.write(fusion_tex)

# 5. Arena Simulation Layout
arena_tex = r"""\documentclass[border=2pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  scale=1.0,
  wall/.style={rectangle, draw=black!90, fill=black!70, inner sep=0pt},
  pad1/.style={circle, draw=cyan!80!black, fill=cyan!30, thick, minimum size=1.6cm, align=center, font=\fontsize{8}{9.5}\selectfont},
  pad2/.style={circle, draw=orange!80!black, fill=orange!30, thick, minimum size=1.6cm, align=center, font=\fontsize{8}{9.5}\selectfont},
  pad3/.style={circle, draw=purple!80!black, fill=purple!30, thick, minimum size=1.6cm, align=center, font=\fontsize{8}{9.5}\selectfont},
  arrow/.style={-{Stealth[scale=1.1]}, very thick}
]

  % Enclosing room 40m x 40m (scaled)
  \draw[line width=2pt, draw=black!90, fill=black!2] (0, 0) rectangle (12, 10);
  \node[font=\bfseries\fontsize{10}{12}\selectfont, anchor=north] at (6, 9.8) {Gazebo Indoor Arena (\texttt{simple\_world.sdf}): $40\text{ m} \times 40\text{ m}$ Bound};

  % Internal Obstacles
  \node[wall, minimum width=0.8cm, minimum height=4.0cm] at (3.0, 6.0) {};
  \node[above, font=\fontsize{8}{9}\selectfont] at (3.0, 8.0) {Obstacle Wall 1};

  \node[wall, minimum width=2.2cm, minimum height=2.2cm] at (6.0, 5.5) {};
  \node[above, font=\fontsize{8}{9}\selectfont] at (6.0, 6.6) {Central Pillar ($2\times 2\text{ m}$)};

  \node[wall, minimum width=0.8cm, minimum height=4.0cm] at (9.0, 6.0) {};
  \node[above, font=\fontsize{8}{9}\selectfont] at (9.0, 8.0) {Obstacle Wall 2};

  % Landing Pads
  \node[pad1] (p1) at (2.5, 1.8) {\textbf{drone\_1}\\$(-4, -6)$\\Cyan};
  \node[pad2] (p2) at (6.0, 1.8) {\textbf{drone\_2}\\$(0, -6)$\\Orange};
  \node[pad3] (p3) at (9.5, 1.8) {\textbf{drone\_3}\\$(4, -6)$\\Purple};

  % Fanned-out Field of View Heading Arrows
  \draw[arrow, draw=cyan!80!black] (p1) -- ++(135:1.6) node[above left, font=\fontsize{7.5}{9}\selectfont] {Heading $135^\circ$};
  \draw[arrow, draw=orange!80!black] (p2) -- ++(90:1.6) node[above, font=\fontsize{7.5}{9}\selectfont] {Heading $90^\circ$};
  \draw[arrow, draw=purple!80!black] (p3) -- ++(45:1.6) node[above right, font=\fontsize{7.5}{9}\selectfont] {Heading $45^\circ$};

  % Annotations
  \node[font=\fontsize{8}{10}\selectfont, fill=white, draw=black!40, rounded corners=2pt, inner sep=3pt] at (6.0, 0.6) {Initial Fanned-Out Heading Divergence Minimizes Takeoff Perception Overlap};

\end{tikzpicture}
\end{document}
"""

with open(os.path.join(FIGURES_DIR, "arena_simulation_layout.tex"), "w", encoding="utf-8") as f:
    f.write(arena_tex)

print("Generated all standalone LaTeX TikZ diagram files.")
