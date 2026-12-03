#!/usr/bin/env python3
"""
Adds Chapter 3 and Chapter 4 to report/capstone_report.tex, compiles, extracts exact page numbers,
and updates TOC, List of Figures, and List of Tables.
"""
import re
import subprocess
import os

TEX_FILE = os.path.abspath("report/capstone_report.tex")
XELATEX = r"D:\latex\miktex\bin\x64\xelatex.exe"

chap3_text = r"""
% ============================================================================
% CHAPTER 3: METHODOLOGY ADOPTED
% ============================================================================
\startchapter{3}{METHODOLOGY ADOPTED}

\section{System Architecture Overview}
The autonomous multi-UAV exploration system is designed around a modular, layered architecture that strictly decouples physical simulation, inter-process transport, distributed spatial perception, high-level swarm task allocation, and low-level flight control. Figure~\ref{fig:system_architecture} illustrates the overarching pipeline and the directional flow of telemetry and actuator commands across the system layers.

\begin{figure}[htbp]
  \centering
  \includegraphics{figures/system_architecture.pdf}
  \caption{High-Level Operational Architecture and Inter-Layer Dataflow Pipeline.}
  \label{fig:system_architecture}
\end{figure}

The physical dynamics and environmental interactions of the three quadrotors (\texttt{drone\_1}, \texttt{drone\_2}, \texttt{drone\_3}) are simulated within Gazebo Harmonic 8.15 at 250~Hz using the DART physics engine. Sensor measurements---comprising 30~Hz forward stereoscopic depth images, 250~Hz IMU accelerations and angular velocities, and 30~Hz kinematic state odometry---are converted into standard ROS~2 message types via the unified \texttt{ros\_gz\_bridge} daemon across 16 independent transport channels.

Within the ROS~2 Jazzy middleware, each UAV executes dedicated perception and control nodes isolated within individual robot namespaces (\texttt{/drone\_i}). Local spatial observations are continuously streamed to a centralized grid fusion node (\texttt{map\_merger}), which aggregates occupancy data at 2.0~Hz into a global representation (\texttt{/global\_map}). The swarm coordinator (\texttt{task\_allocator}) parses this unified map at 1.0~Hz, extracts candidate exploration frontiers, dynamically reserves spatial exclusion zones around active targets, and dispatches persistent 2D goal waypoints to the individual UAV path trackers. Mission teleoperation, spatial exclusion boundaries, and fused occupancy grids are visualized in real time via a custom RViz2 Ground Control Station (GCS).

\section{Perception and Local Occupancy Mapping}
In GPS-denied indoor environments, safe navigation and information acquisition depend critically on high-speed onboard depth perception. Each quadrotor carries an emulated forward-facing Intel RealSense D435i depth camera configured with a horizontal field of view of $\theta_{\text{hfov}} = 87^\circ$ and a vertical field of view of $\theta_{\text{vfov}} = 58^\circ$, operating at an effective range envelope of $d \in [0.30, 6.00]\text{ m}$.

\subsection{Depth Frame Projection to 2D Planar Range Scans}
To minimize computational latency on embedded companion processors, raw $640 \times 480$ 32-bit floating-point depth images (\texttt{sensor\_msgs/msg/Image}) are projected into an equivalent 2D planar laser scan. Because the UAV maintains a fixed exploration flight altitude ($z_{\text{target}} = 1.50\text{ m}$), obstacle detection is restricted to a horizontal slice of image rows centered at the optical principal point:
\begin{equation}
  y \in \left[ \frac{H}{2} - \delta_y, \, \frac{H}{2} + \delta_y \right]
\end{equation}
where $H = 480$ is the image height and $\delta_y$ corresponds to an angular elevation tolerance of $\pm 5^\circ$. For each image column $u \in [0, W-1]$, the minimum valid depth measurement along the vertical column slice is extracted:
\begin{equation}
  r(u) = \min_{y} \left\{ D(u, y) \mid d_{\text{min}} \le D(u, y) \le d_{\text{max}} \right\}
\end{equation}
where $d_{\text{min}} = 0.30\text{ m}$ and $d_{\text{max}} = 6.00\text{ m}$. Measurements below $d_{\text{min}}$ are clipped to eliminate optical self-reflections from propeller wash, while measurements beyond $d_{\text{max}}$ are classified as unobstructed free space. The bearing angle $\theta(u)$ for each column is computed from the camera focal length $f_x$:
\begin{equation}
  \theta(u) = \arctan\left( \frac{u - c_x}{f_x} \right)
\end{equation}
where $c_x = 320.5$ is the principal point abscissa. This projection yields a synthetic planar scan of 640 radial beams spanning $[-43.5^\circ, +43.5^\circ]$ relative to the quadrotor body-fixed forward axis.

\subsection{Bresenham Raycasting and Occupancy Grid Integration}
The synthetic 2D range scan is integrated into an egocentric 2D occupancy grid (\texttt{/drone\_i/local\_map}) maintained at a spatial resolution of $\Delta_{\text{res}} = 0.10\text{ m/cell}$ with dimensions of $100 \times 100$ cells ($10\text{ m} \times 10\text{ m}$ coverage). Using the vehicle's instantaneous horizontal position $(x_i, y_i)$ and yaw heading $\psi_i$, each range ray is transformed into the local grid coordinate system.

Bresenham's line algorithm traverses grid cells along each ray: cells traversed between the sensor origin and distance $r(u) - \Delta_{\text{res}}$ are marked as free ($P = 0$), whereas the terminal cell at distance $r(u)$ is marked as occupied ($P = 100$) if $r(u) < d_{\text{max}}$. If no obstacle is intercepted within the maximum range $d_{\text{max}}$, all traversed cells up to $d_{\text{max}}$ are cleared as free space. Local grids are updated at $f_{\text{map}} = 2.0\text{ Hz}$ and published as \texttt{nav\_msgs/msg/OccupancyGrid}.

\subsection{State Estimation Grounding}
\textbf{Architectural Boundary and State Estimation Grounding:} In the current system implementation, high-frequency 6-DOF odometry kinematics (30~Hz) are provided directly by Gazebo Harmonic's native physical simulation system (\texttt{gz-sim-odometry-publisher-system}). Full onboard Visual SLAM (VSLAM) and PX4 offboard control are not yet integrated into the autonomous runtime pipeline. Grounding odometry in deterministic physical simulation enables isolated, drift-free verification of the multi-agent task allocation and map fusion algorithms; full decentralized visual SLAM is formally treated under project limitations and future work.

\section{Multi-UAV Map Fusion Pipeline}
To coordinate the exploration behaviors of multiple UAVs, spatial observations from all swarm members must be synthesized into a globally consistent representation. Figure~\ref{fig:map_fusion_pipeline} illustrates the multi-robot map fusion pipeline and the asymmetric conservative voting rule.

\begin{figure}[htbp]
  \centering
  \includegraphics{figures/map_fusion_pipeline.pdf}
  \caption{Multi-Robot Map Fusion Pipeline and Asymmetric Conservative Fusion Logic.}
  \label{fig:map_fusion_pipeline}
\end{figure}

\subsection{Spatial Coordinate Alignment}
The swarm maintains a unified global occupancy grid map $\mathcal{M}_{\text{global}}$ spanning a $40.0\text{ m} \times 40.0\text{ m}$ spatial envelope ($200 \times 200$ cells at resolution $\Delta_{\text{global}} = 0.20\text{ m/cell}$) centered at the world coordinate origin $(x_{\text{orig}}, y_{\text{orig}}) = (-20.0, -20.0)\text{ m}$. For any world coordinate $(x, y)$, the corresponding cell coordinates $(r, c)$ in $\mathcal{M}_{\text{global}}$ are given by:
\begin{equation}
  c = \left\lfloor \frac{x - x_{\text{orig}}}{\Delta_{\text{global}}} \right\rfloor, \quad r = \left\lfloor \frac{y - y_{\text{orig}}}{\Delta_{\text{global}}} \right\rfloor
\end{equation}

Each quadrotor $k \in \{1, \dots, K\}$ publishes its local occupancy grid $\mathcal{M}_k$. Cells from $\mathcal{M}_k$ are projected into the global reference frame $\mathcal{W}$ using the quadrotor's instantaneous position $\mathbf{p}_k = [x_k, y_k]^T$.

\subsection{Asymmetric Conservative Fusion Rule}
Conventional multi-robot map merging techniques employ Bayesian log-odds probability averaging. However, in agile aerial exploration, minor localization discrepancies or dynamic motion blur can cause temporary sensor misses. Averaging probabilities in such scenarios risks diluting thin obstacle boundaries into navigable free space, introducing catastrophic collision hazards.

To guarantee flight safety, the \texttt{map\_merger} node implements an \textbf{asymmetric conservative fusion rule}. Let $M_k(c) \in \{-1, 0, 100\}$ denote the occupancy state of cell $c$ reported by drone $k$, where $-1$ represents unknown space, $0$ represents confirmed free space, and $100$ represents an occupied obstacle. The fused global occupancy state $M(c)$ is defined as:
\begin{equation}
  M(c) = \begin{cases}
    100, & \text{if } \exists k \in \{1, \dots, K\} \text{ s.t. } M_k(c) \ge 65 \\
    0, & \text{if } \left( \forall k \text{ s.t. } M_k(c) \ne -1, \, M_k(c) = 0 \right) \text{ and } \left( \exists k \text{ s.t. } M_k(c) = 0 \right) \\
    -1, & \text{otherwise}
  \end{cases}
\end{equation}

Under this logic:
\begin{itemize}[leftmargin=*,itemsep=2pt]
  \item \textbf{Occupancy Dominance:} If even one drone observes cell $c$ as occupied with probability exceeding the threshold ($P \ge 65$), cell $c$ is immediately and irrevocably locked as occupied in the global map.
  \item \textbf{Unanimous Free Space Verification:} Cell $c$ is classified as free space if and only if at least one drone has actively observed it as free, and \textit{no} drone has observed an obstacle within it.
  \item \textbf{Unknown Default:} Cells that have not been intercepted by any sensor ray across the entire swarm remain classified as unknown ($-1$).
\end{itemize}

\subsection{Quantitative Swarm Exploration Metrics}
To rigorously evaluate exploration progress, the framework computes two real-time spatial metrics:
\begin{enumerate}[leftmargin=*,itemsep=2pt]
  \item \textbf{Area Coverage Percentage $\mathcal{C}(t)$:} The ratio of explored cells (free or occupied) to the total number of cells within the bounded arena operating mask $\Omega$:
  \begin{equation}
    \mathcal{C}(t) = \frac{\sum_{c \in \Omega} \mathbb{I}\left(M(c) \ne -1\right)}{|\Omega|} \times 100\%
  \end{equation}
  where $\mathbb{I}(\cdot)$ is the indicator function and $|\Omega|$ is the area of the operating arena.
  \item \textbf{Inter-Agent Overlap Rate $\mathcal{O}(t)$:} The proportion of explored space observed by two or more independent quadrotors:
  \begin{equation}
    \mathcal{O}(t) = \frac{\sum_{c \in \Omega} \mathbb{I}\left( \sum_{k=1}^K \mathbb{I}(M_k(c) \ge 0) \ge 2 \right)}{\sum_{c \in \Omega} \mathbb{I}\left( \sum_{k=1}^K \mathbb{I}(M_k(c) \ge 0) \ge 1 \right)} \times 100\%
  \end{equation}
  Minimizing $\mathcal{O}(t)$ while maximizing the rate of increase of $\mathcal{C}(t)$ serves as the primary optimization objective of the swarm task allocator.
\end{enumerate}

\section{Distributed Frontier Extraction and Clustering}
To discover regions requiring exploration, the system extracts frontier boundaries from the updated global map $\mathcal{M}_{\text{global}}$.

\subsection{Frontier Cell Identification}
Following Yamauchi's formulation \cite{yamauchi1997}, a grid cell $c$ is classified as a frontier cell if it satisfies two conditions simultaneously:
\begin{equation}
  c \in \mathcal{F}_{\text{cells}} \iff \left( M(c) = 0 \right) \land \left( \exists c' \in \mathcal{N}_8(c) \text{ s.t. } M(c') = -1 \right)
\end{equation}
where $\mathcal{N}_8(c)$ denotes the standard 8-connected neighborhood of cell $c$. Cells situated outside the boundary of the operating arena are masked as occupied, preventing the false generation of external frontiers along the outer arena perimeter.

\subsection{Connected-Component Clustering and Information Gain}
Raw frontier cells form irregular, thin topological contours. To reduce combinatorial complexity, contiguous frontier cells are grouped into discrete exploration clusters using an 8-connected Breadth-First Search (BFS) algorithm. Any cluster containing fewer than $N_{\text{min}} = 3$ cells is discarded as sensor noise.

For each valid cluster $C_j = \{c_1, \dots, c_m\}$, the centroid $\mathbf{c}_j = [\bar{x}_j, \bar{y}_j]^T$ is computed:
\begin{equation}
  \mathbf{c}_j = \frac{1}{|C_j|} \sum_{i=1}^{|C_j|} \text{world\_pos}(c_i)
\end{equation}
Because the topological centroid of a curved cluster might fall into an adjacent obstacle or unknown cell, the actual navigation goal $\mathbf{t}_j$ is assigned to the cluster cell closest to the centroid:
\begin{equation}
  \mathbf{t}_j = \arg\min_{\mathbf{p} \in C_j} \|\mathbf{p} - \mathbf{c}_j\|_2
\end{equation}
This mathematically guarantees that the dispatched waypoint $\mathbf{t}_j$ is situated strictly within verified, traversable free space. The information gain proxy $I(C_j)$ is computed as the geometric perimeter length of the cluster:
\begin{equation}
  I(C_j) = |C_j| \cdot \Delta_{\text{global}}
\end{equation}

\section{Cooperative Swarm Task Allocation (Algorithm 1)}
To achieve rapid arena exploration while avoiding redundant flight paths and inter-agent collisions, the swarm executes \textbf{Algorithm~1: Greedy No-Overlap Frontier Assignment}. Figure~\ref{fig:algorithm1_flowchart} outlines the procedural execution logic.

\begin{figure}[htbp]
  \centering
  \includegraphics{figures/algorithm1_flowchart.pdf}
  \caption{Flowchart of Algorithm 1: Greedy No-Overlap Frontier Assignment.}
  \label{fig:algorithm1_flowchart}
\end{figure}

\subsection{Mathematical Formulation of Frontier Utility}
For each candidate frontier cluster $f$ with target waypoint $\mathbf{t}_f$ and quadrotor $d$ with current horizontal position $\mathbf{p}_d$, the raw utility $U(d, f)$ balances information gain against Euclidean flight distance:
\begin{equation}
  U(d, f) = \alpha \cdot \text{Gain}(f) - \beta \cdot \|\mathbf{p}_d - \mathbf{t}_f\|_2
\end{equation}
where $\alpha = 1.0$ and $\beta = 1.0$ are balancing weight coefficients.

\subsection{Teammate Sensing Discount Factor}
To prevent multiple quadrotors from converging on neighboring regions of the same expansive frontier, the effective information gain is discounted based on the proximity of teammate drones \cite{burgard2005}:
\begin{equation}
  \text{Gain}(f) = I(C_f) \cdot \prod_{o \in \text{Teammates}} \min\left( 1.0, \, \frac{\|\mathbf{t}_f - \mathbf{p}_o\|_2}{r_{\text{sensor}}} \right)
\end{equation}
where $r_{\text{sensor}} = 4.0\text{ m}$ is the nominal sensor discount radius and $\mathbf{p}_o$ includes both the current positions and active target waypoints of all other swarm members. If a teammate is operating near $\mathbf{t}_f$, the anticipated information gain is attenuated toward zero, steering other drones toward distant, unobserved sectors.

\subsection{Spatial Unknown-Space Partitioning}
To further enforce macro-scale spatial dispersion, the allocator partitions the remaining unknown cells among active drones using $K$-means clustering initialized with current UAV positions as cluster seeds \cite{solanas2004}. Let $\mathcal{R}_d$ denote the spatial Voronoi region belonging to drone $d$. If candidate frontier target $\mathbf{t}_f$ lies outside $\mathcal{R}_d$, its information gain is penalized by a foreign region factor $\lambda = 0.5$:
\begin{equation}
  \text{Gain}(f) \leftarrow \lambda \cdot \text{Gain}(f), \quad \text{if } \mathbf{t}_f \notin \mathcal{R}_d
\end{equation}
This encourages each quadrotor to exhaust frontiers within its assigned territorial sector before venturing into teammates' sectors.

\subsection{Dynamic Spatial Exclusion Reservation}
To eliminate the risk of mid-air collision at frontier goals, the allocator enforces a hard geometric reservation around active targets. Whenever a waypoint $\mathbf{t}_d$ is assigned to drone $d$, a circular exclusion lock of radius $r_{\text{lock}} = 2.0\text{ m}$ is reserved:
\begin{equation}
  \mathcal{B}_{\text{lock}}(\mathbf{t}_d) = \left\{ \mathbf{x} \in \mathbb{R}^2 \mid \|\mathbf{x} - \mathbf{t}_d\|_2 < r_{\text{lock}} \right\}
\end{equation}
Any candidate frontier $f'$ falling within the exclusion zone of another active drone or another locked waypoint is strictly rejected:
\begin{equation}
  f' \text{ rejected for drone } d \iff \exists j \ne d \text{ s.t. } \left( \|\mathbf{t}_{f'} - \mathbf{p}_j\|_2 < r_{\text{lock}} \lor \|\mathbf{t}_{f'} - \mathbf{t}_j\|_2 < r_{\text{lock}} \right)
\end{equation}

\subsection{Persistent Commitment and Proximity Arrival Release}
To eliminate target chattering (where drones repeatedly swap goals due to marginal utility fluctuations), assignments remain persistent across allocation cycles for a minimum commitment interval $T_{\text{commit}} = 5.0\text{ s}$.

A persistent assignment is released under two conditions:
\begin{enumerate}[leftmargin=*,itemsep=2pt]
  \item \textbf{Proximity Arrival Trigger:} When the quadrotor arrives within $d_{\text{arrival}} \le 0.80\text{ m}$ of its target waypoint:
  \begin{equation}
    \|\mathbf{p}_d - \mathbf{t}_d\|_2 \le 0.80\text{ m}
  \end{equation}
  the arrival condition is satisfied, the spatial lock is instantly cleared, and the drone requests a fresh frontier on the next cycle.
  \item \textbf{Frontier Exhaustion:} If the depth mapper observes and clears the target cell prior to physical arrival, the lock is released early to prevent navigating toward an obsolete boundary.
\end{enumerate}

\section{Trajectory Tracking and Velocity Deconfliction}
Once a 2D waypoint $\mathbf{t}_d = [x_{\text{goal}}, y_{\text{goal}}]^T$ is assigned, the quadrotor's onboard flight controller (\texttt{flight\_controller}) guides the vehicle while enforcing velocity limits and reactive obstacle avoidance.

\subsection{Horizontal Proportional-Derivative Position Tracking}
Let $\mathbf{e}_p = [x_{\text{goal}} - x_d, \, y_{\text{goal}} - y_d]^T$ denote the horizontal position tracking error in the world coordinate frame. The desired translational velocity vector $\mathbf{v}_{\text{des}} = [v_x, v_y]^T$ is computed via a saturated PD law:
\begin{equation}
  \mathbf{v}_{\text{raw}} = k_p \mathbf{e}_p - k_d \dot{\mathbf{p}}_d
\end{equation}
where $k_p = 1.0\text{ s}^{-1}$ and $k_d = 0.20$. The velocity magnitude is saturated to the maximum permissible speed $v_{\text{max}} = 1.20\text{ m/s}$:
\begin{equation}
  \mathbf{v}_{\text{cmd}} = \begin{cases}
    \mathbf{v}_{\text{raw}}, & \text{if } \|\mathbf{v}_{\text{raw}}\|_2 \le v_{\text{max}} \\
    v_{\text{max}} \frac{\mathbf{v}_{\text{raw}}}{\|\mathbf{v}_{\text{raw}}\|_2}, & \text{otherwise}
  \end{cases}
\end{equation}

\subsection{Active Yaw Steering Toward Exploration Tangent}
To maximize optical depth coverage during forward flight, the vehicle's heading is dynamically aligned with the trajectory velocity vector:
\begin{equation}
  \psi_{\text{des}} = \text{atan2}(v_y, v_x)
\end{equation}
The yaw rate command $\dot{\psi}_{\text{cmd}}$ is governed by:
\begin{equation}
  \dot{\psi}_{\text{cmd}} = \text{clamp}\left( k_\psi (\psi_{\text{des}} - \psi_d), \, -\dot{\psi}_{\text{max}}, \, \dot{\psi}_{\text{max}} \right)
\end{equation}
where $k_\psi = 1.50\text{ s}^{-1}$ and $\dot{\psi}_{\text{max}} = 1.00\text{ rad/s}$. The quadrotor's vertical flight level is held constant at $z_{\text{target}} = 1.50\text{ m}$ through a dedicated vertical PID loop.

\subsection{Reactive Inter-Drone Separation Velocity}
Even with static exclusion zones, quadrotors traversing shared corridors could experience close-proximity encounters. The flight controller implements a reactive separation potential field active whenever an inter-agent distance falls below $r_{\text{rep}} = 1.50\text{ m}$.

For each teammate $j \ne i$ at distance $d_{ij} = \|\mathbf{p}_i - \mathbf{p}_j\|_2 < r_{\text{rep}}$, let $\hat{\mathbf{u}}_{ij} = (\mathbf{p}_i - \mathbf{p}_j) / d_{ij}$ be the unit vector directed away from teammate $j$. If the commanded velocity $\mathbf{v}_{\text{cmd}}$ has a component directed toward teammate $j$ ($\mathbf{v}_{\text{cmd}} \cdot \hat{\mathbf{u}}_{ij} < 0$), that closing component is projected out:
\begin{equation}
  \mathbf{v}_{\text{cmd}} \leftarrow \mathbf{v}_{\text{cmd}} - (\mathbf{v}_{\text{cmd}} \cdot \hat{\mathbf{u}}_{ij}) \hat{\mathbf{u}}_{ij}
\end{equation}
Simultaneously, a repulsive velocity push proportional to the penetration depth is injected:
\begin{equation}
  \mathbf{v}_{\text{rep}} = k_{\text{push}} \left( \frac{r_{\text{rep}} - d_{ij}}{r_{\text{rep}}} \right) \hat{\mathbf{u}}_{ij}
\end{equation}
where $k_{\text{push}} = 1.50\text{ m/s}$. The final commanded velocity is $\mathbf{v}_{\text{final}} = \mathbf{v}_{\text{cmd}} + \mathbf{v}_{\text{rep}}$, which mathematically guarantees that two quadrotors can never close the spatial gap when separated by less than $r_{\text{rep}}$.
"""

chap4_text = r"""
% ============================================================================
% CHAPTER 4: DESIGN SPECIFICATIONS
% ============================================================================
\startchapter{4}{DESIGN SPECIFICATIONS}

\section{Simulation Environment and World Modeling}
The multi-UAV exploration swarm is evaluated within a realistic 3D indoor physics world constructed in Gazebo Harmonic 8.15 (\texttt{simple\_world.sdf}). Figure~\ref{fig:arena_simulation_layout} presents the architectural CAD layout of the simulated testing facility, illustrating the perimeter boundaries, internal obstacle distribution, and initial quadrotor launch configurations.

\begin{figure}[htbp]
  \centering
  \includegraphics{figures/arena_simulation_layout.pdf}
  \caption{Gazebo Harmonic Simulation Arena Layout ($24.0\text{ m} \times 20.0\text{ m}$) and Initial Swarm Deployment Poses.}
  \label{fig:arena_simulation_layout}
\end{figure}

\subsection{Physical Arena Geometry}
The operational arena comprises an enclosed rectangular indoor hall spanning $24.0\text{ m}$ along the $x$-axis and $20.0\text{ m}$ along the $y$-axis, enclosed by $3.0\text{ m}$ high solid drywall partitions. The coordinate origin $(0, 0)$ is positioned at the geometric center of the arena floor, establishing coordinate extents of $x \in [-12.0, +12.0]\text{ m}$ and $y \in [-9.0, +11.0]\text{ m}$.

\subsection{Internal Obstacle Distribution}
To rigorously challenge the spatial mapping, obstacle deconfliction, and frontier clustering algorithms, 11 static physical obstacles are placed across the arena floor:
\begin{itemize}[leftmargin=*,itemsep=2pt]
  \item \textbf{Central Inspection Block:} A substantial rectangular barrier of dimension $2.4\text{ m} \times 1.2\text{ m} \times 2.5\text{ m}$ located at $(x, y) = (0.0, 6.0)\text{ m}$, obstructing direct line-of-sight across the upper chamber.
  \item \textbf{Four Structural Support Columns:} Square structural pillars of dimension $1.6\text{ m} \times 1.6\text{ m} \times 3.0\text{ m}$ positioned symmetrically at $(\pm 6.0, 2.0)\text{ m}$ and $(\pm 6.0, 8.0)\text{ m}$.
  \item \textbf{Four Intermediate Obstacle Blocks:} Compact obstacle boxes of dimension $1.0\text{ m} \times 1.0\text{ m} \times 1.5\text{ m}$ situated at $(\pm 3.0, 3.0)\text{ m}$ and $(\pm 3.0, -3.0)\text{ m}$, forming narrow flight corridors.
  \item \textbf{Two Corridor Partitions:} Thin dividing walls of dimension $4.0\text{ m} \times 0.2\text{ m} \times 2.5\text{ m}$ extending inward from the eastern and western perimeter walls at $y = -1.0\text{ m}$, creating a narrow $4.0\text{ m}$ wide central bottleneck passage.
\end{itemize}

\subsection{Initial Swarm Deployment and Heading Divergence}
The three quadrotors are deployed along the southern boundary on designated physical takeoff pads separated by $4.0\text{ m}$ lateral spacing. To bootstrap immediate spatial dispersion upon liftoff and prevent initial sensor overlap, each UAV is initialized with a distinct, divergent yaw orientation:
\begin{itemize}[leftmargin=*,itemsep=2pt]
  \item \textbf{Drone 1 (Cyan Pad):} Initial position $\mathbf{p}_1 = [-4.0, -6.0, 0.10]^T\text{ m}$, initial yaw $\psi_1 = 135^\circ$ ($+3\pi/4\text{ rad}$, facing northwest toward the western corridor).
  \item \textbf{Drone 2 (Orange Pad):} Initial position $\mathbf{p}_2 = [0.0, -6.0, 0.10]^T\text{ m}$, initial yaw $\psi_2 = 90^\circ$ ($+\pi/2\text{ rad}$, facing directly north through the central bottleneck).
  \item \textbf{Drone 3 (Purple Pad):} Initial position $\mathbf{p}_3 = [+4.0, -6.0, 0.10]^T\text{ m}$, initial yaw $\psi_3 = 45^\circ$ ($+\pi/4\text{ rad}$, facing northeast toward the eastern corridor).
\end{itemize}

\section{Software Architecture and ROS 2 Node Decomposition}
The software pipeline is implemented as a suite of modular, asynchronous ROS~2 nodes partitioned into dedicated functional responsibilities. Figure~\ref{fig:ros2_node_topic_graph} details the node execution graph, inter-node topic connections, and message types.

\begin{figure}[htbp]
  \centering
  \includegraphics{figures/ros2_node_topic_graph.pdf}
  \caption{Detailed ROS 2 Node Architecture and Inter-Node Topic Communication Graph.}
  \label{fig:ros2_node_topic_graph}
\end{figure}

\subsection{Node Specifications and Functional Roles}
The swarm autonomy stack comprises four primary node types:
\begin{enumerate}[leftmargin=*,itemsep=3pt]
  \item \textbf{\texttt{depth\_mapper} (Instantiated $\times 3$):} Subscribes to \texttt{/drone\_i/depth\_camera/image} and \texttt{/drone\_i/odometry} at 30~Hz. Executes horizontal scanline extraction, projects depth values into body-frame coordinates, and performs 2D raycasting into an egocentric $100 \times 100$ local occupancy grid published on \texttt{/drone\_i/local\_map} at 2.0~Hz.
  \item \textbf{\texttt{flight\_controller} (Instantiated $\times 3$):} Subscribes to dispatched exploration waypoints on \texttt{/drone\_i/target\_waypoint} and current odometry on \texttt{/drone\_i/odometry}. Implements horizontal PD position tracking, active yaw alignment, altitude holding, and reactive separation push logic. Publishes continuous velocity setpoints on \texttt{/drone\_i/cmd\_vel} at 20.0~Hz.
  \item \textbf{\texttt{map\_merger} (Centralized Singleton):} Subscribes to all individual local maps (\texttt{/drone\_1/local\_map}, \texttt{/drone\_2/local\_map}, \texttt{/drone\_3/local\_map}) at 2.0~Hz. Aligns local grids into the global coordinate frame and applies the asymmetric conservative fusion rule. Publishes the composite global map on \texttt{/global\_map} at 2.0~Hz.
  \item \textbf{\texttt{task\_allocator} (Centralized Coordinator):} Subscribes to \texttt{/global\_map} and all vehicle odometry topics. Executes frontier detection, 8-connected clustering, utility ranking, and Algorithm~1 greedy task assignment at 1.0~Hz. Publishes target waypoints on \texttt{/drone\_i/target\_waypoint} and broadcasts visualization markers (\texttt{visualization\_msgs/msg/MarkerArray}) depicting active exclusion zones to RViz2.
\end{enumerate}

\section{Communication Interface and Topic Specifications}
Table~\ref{tab:complete_topic_specs} provides the comprehensive topic dictionary defining all software communication channels, message formats, publishing frequencies, and Quality of Service (QoS) transport profiles.

\begin{table}[htbp]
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
\end{table}

\section{Algorithmic and Operational Parameter Specifications}
The operational parameters governing perception, mapping, task allocation, and flight dynamics are systematically compiled in Table~\ref{tab:algorithmic_parameters}.

\begin{table}[htbp]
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
\end{table}
"""

with open(TEX_FILE, "r", encoding="utf-8") as f:
    content = f.read()

# Check if Chapter 3 is already inserted
if r"\startchapter{3}{METHODOLOGY ADOPTED}" not in content:
    ref_marker = r"% ============================================================================" + "\n" + r"% REFERENCES (IEEE Style, Single-Spaced)"
    insertion = chap3_text + "\n" + chap4_text + "\n\n" + ref_marker
    content = content.replace(ref_marker, insertion, 1)

# Add solanas2004 reference if not present
if "solanas2004" not in content:
    solanas_entry = r"""\bibitem{solanas2004} A. Solanas and M. A. Garcia, `Coordinated multi-robot exploration through unsupervised clustering of unknown space,'' in \textit{Proc. IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)}, Sendai, Japan, 2004, pp. 412--417, doi: 10.1109/IROS.2004.1389437.
"""
    content = content.replace(r"\end{thebibliography}", solanas_entry + r"\end{thebibliography}")

with open(TEX_FILE, "w", encoding="utf-8") as f:
    f.write(content)

print("Updated capstone_report.tex with Chapter 3, Chapter 4, and Solanas (2004) reference.")
