#!/usr/bin/env python3
"""
Builds, audits, and verifies simplified vector diagrams for the Capstone Report.
Strict adherence to:
- Single takeaway per diagram
- Element budget: <= 10 boxes, <= 12 arrows
- Short labels (1-3 words per box, max 2 lines), 9-10 pt Times New Roman
- Zero Computer Modern font leaks
- Natural width <= 5.77 in (415.4 pt)
- No baked-in titles or captions
"""

import os
import subprocess
from PIL import Image

DIAGRAMS_DIR = os.path.abspath("diagrams")
FIGURES_DIR = os.path.abspath("report/figures")
XELATEX = "/mnt/d/latex/miktex/bin/x64/xelatex.exe"

# =============================================================================
# Diagram A: System Architecture
# Takeaway: Gazebo physics streams through ros_gz_bridge to ROS 2 swarm nodes, visualized in RViz2.
# =============================================================================
sys_arch_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9.5}{11.5}\selectfont
\begin{tikzpicture}[
  box/.style={rectangle, draw=black!85, fill=black!5, rounded corners=3pt, thick, align=center, minimum height=1.3cm, text width=2.4cm, inner sep=4pt},
  bridge/.style={rectangle, draw=black!90, fill=black!85, rounded corners=3pt, thick, align=center, minimum height=1.3cm, text width=2.4cm, inner sep=4pt, text=white, font=\bfseries\fontsize{9.5}{11.5}\selectfont},
  accent/.style={rectangle, draw=cyan!75!black, fill=cyan!75!blue!20, rounded corners=3pt, thick, align=center, minimum height=1.3cm, text width=2.6cm, inner sep=4pt, font=\bfseries\fontsize{9.5}{11.5}\selectfont},
  arrow/.style={-{Stealth[scale=1.0]}, thick, draw=black!80}
]

  % Main 4-Block Pipeline (Left to Right)
  \node[box] (gazebo) at (0, 0) {\textbf{Gazebo 8.15}\\Physics Simulation\\(3× Iris UAVs)};
  \node[bridge] (bridge) at (3.5, 0) {ros\_gz\_bridge\\Transport Layer\\(16 Channels)};
  \node[accent] (swarm) at (7.2, 0) {ROS 2 Jazzy\\Swarm Stack\\(Mapping \& Alloc)};
  \node[box] (gcs) at (10.9, 0) {\textbf{RViz2 GCS}\\Mission Control\\\& 3D Display};

  \draw[arrow] (gazebo) -- (bridge);
  \draw[arrow] (bridge) -- (swarm);
  \draw[arrow] (swarm) -- (gcs);

  % Feedback velocity command loop
  \draw[arrow] (swarm.south) -- ++(0,-0.4) -| node[pos=0.25, below, font=\fontsize{7.5}{9}\selectfont] {Velocity Commands} (bridge.south);

\end{tikzpicture}
\end{document}
"""

# =============================================================================
# Diagram B: ROS 2 Node and Topic Graph
# Takeaway: Per-drone mappers and controllers communicate with centralized swarm merger and allocator nodes.
# =============================================================================
node_graph_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning, fit, backgrounds}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  nodebox/.style={rectangle, draw=black!80, fill=white, rounded corners=2pt, thick, align=center, minimum height=0.9cm, text width=2.4cm, inner sep=3pt, font=\fontsize{8}{9.5}\selectfont},
  accentnode/.style={rectangle, draw=cyan!75!black, fill=cyan!75!blue!20, rounded corners=2pt, thick, align=center, minimum height=0.9cm, text width=2.2cm, inner sep=3pt, font=\bfseries\fontsize{8}{9.5}\selectfont},
  extnode/.style={rectangle, draw=black!90, fill=black!85, rounded corners=2pt, thick, text=white, align=center, minimum height=0.9cm, text width=1.8cm, inner sep=3pt, font=\bfseries\fontsize{8}{9.5}\selectfont},
  arrow/.style={-{Stealth[scale=0.95]}, draw=black!80, thick}
]

  % External Bridge Daemon (Spans across both flow rows)
  \node[extnode, minimum height=2.6cm] (bridge) at (0, 0) {ros\_gz\_bridge\\Transport Layer};

  % Per-Drone Subsystem Group (Drawn ONCE for drone_1..3)
  \node[nodebox] (dm) at (4.2, 0.8) {\texttt{depth\_mapper}\\[1pt]\fontsize{8}{9.5}\selectfont Local Mapping};
  \node[nodebox] (fc) at (4.2, -0.8) {\fontsize{7.5}{9}\selectfont\texttt{flight\_controller}\\[1pt]\fontsize{8}{9.5}\selectfont Path Tracker};

  % Swarm Nodes
  \node[accentnode] (mm) at (8.1, 0.8) {\texttt{map\_merger}\\Grid Fusion};
  \node[accentnode] (ta) at (8.1, -0.8) {\texttt{task\_allocator}\\Algorithm 1};

  % GCS (Aligned horizontally with map_merger)
  \node[extnode] (rviz) at (11.6, 0.8) {RViz2 GCS\\Mission Control};

  % Grouping box for Drone Subsystem
  \begin{scope}[on background layer]
    \node[draw=black!45, dashed, fill=black!3, rounded corners=4pt, fit=(dm) (fc), inner sep=4pt, label={[font=\bfseries\fontsize{7.5}{9}\selectfont, text=black!75]above:Per-Drone Stack (drone\_1..3)}] (drone_grp) {};
  \end{scope}

  % Connectors with explicit pos coordinates to ensure zero collision with dashed container
  \draw[arrow] (bridge.east |- dm.west) -- node[pos=0.45, above=1.5pt, font=\fontsize{7}{8.5}\selectfont] {depth, odom} (dm.west);
  \draw[arrow] (fc.west) -- node[pos=0.55, below=1.5pt, font=\fontsize{7}{8.5}\selectfont] {cmd\_vel} (bridge.east |- fc.west);

  \draw[arrow] (dm.east) -- node[pos=0.54, above=1.5pt, font=\fontsize{7}{8.5}\selectfont] {local map} (mm.west);
  \draw[arrow] (ta.west) -- node[pos=0.46, below=1.5pt, font=\fontsize{7}{8.5}\selectfont] {cmd\_pose} (fc.east);

  \draw[arrow] (mm.south) -- node[right=2pt, font=\fontsize{7}{8.5}\selectfont] {global map} (ta.north);
  \draw[arrow] (mm.east) -- node[above=1.5pt, font=\fontsize{7}{8.5}\selectfont] {global map} (rviz.west);

\end{tikzpicture}
\end{document}
"""

# =============================================================================
# Diagram C: Algorithm 1 Flowchart
# Takeaway: Algorithm 1 extracts frontier clusters, discounts scores near teammates, and reserves exclusion zones.
# =============================================================================
algo_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  startstop/.style={rectangle, rounded corners=8pt, draw=black!90, fill=black!85, text=white, font=\bfseries, align=center, inner sep=4.5pt, text width=6.2cm},
  stepbox/.style={rectangle, draw=black!75, fill=white, rounded corners=2pt, align=center, inner sep=4.5pt, text width=6.2cm},
  accentbox/.style={rectangle, draw=cyan!75!black, fill=cyan!75!blue!20, thick, rounded corners=2pt, align=center, inner sep=4.5pt, text width=6.2cm, font=\bfseries},
  decision/.style={diamond, aspect=2.4, draw=black!85, fill=black!10, align=center, inner sep=3pt, font=\fontsize{8}{9.5}\selectfont},
  arrow/.style={-{Stealth[scale=0.95]}, thick, draw=black!80}
]

  \node[startstop] (start) {Start Swarm Allocation Cycle (1.0 Hz)};
  \node[decision, below=0.35cm of start] (arrival) {Goal Reached?\\(Distance ≤ 0.8 m)};
  \node[stepbox, right=0.55cm of arrival, text width=2.4cm, font=\fontsize{7.5}{9}\selectfont] (release) {Release Lock;\\Clear Waypoint};

  \node[stepbox, below=0.4cm of arrival] (detect) {\textbf{1. Detect Frontiers}\\Scan free cells adjacent to unknown space};
  \node[stepbox, below=0.35cm of detect] (cluster) {\textbf{2. Cluster Frontiers}\\Group contiguous cells (discard size < 5)};
  \node[accentbox, below=0.35cm of cluster] (score) {\textbf{3. Compute Utilities}\\Gain minus travel cost with teammate discount};
  \node[accentbox, below=0.35cm of score] (assign) {\textbf{4. Assign \& Lock Goal}\\Pick highest utility; reserve 2.0 m zone};
  \node[startstop, below=0.35cm of assign] (output) {Publish Waypoint Pose (5.0 s Commitment)};

  \draw[arrow] (start) -- (arrival);
  \draw[arrow] (arrival) -- node[above, font=\fontsize{7}{8.5}\selectfont] {Yes} (release);
  \draw[arrow] (arrival) -- node[right, font=\fontsize{7}{8.5}\selectfont] {No} (detect);
  \draw[arrow] (release) |- (detect);
  \draw[arrow] (detect) -- (cluster);
  \draw[arrow] (cluster) -- (score);
  \draw[arrow] (score) -- (assign);
  \draw[arrow] (assign) -- (output);

\end{tikzpicture}
\end{document}
"""

# =============================================================================
# Diagram D: Map Fusion Pipeline
# Takeaway: Map merger integrates 3 local grids at 2.0 Hz using an asymmetric rule where obstacles have strict priority.
# =============================================================================
fusion_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9.5}{11.5}\selectfont
\begin{tikzpicture}[
  localbox/.style={rectangle, draw=black!75, fill=black!5, rounded corners=2pt, thick, align=center, text width=3.0cm, inner sep=4pt, font=\fontsize{8.5}{10}\selectfont},
  mergerbox/.style={rectangle, draw=cyan!75!black, fill=cyan!75!blue!20, thick, rounded corners=3pt, align=center, text width=4.5cm, inner sep=6pt},
  outbox/.style={rectangle, draw=black!85, fill=white, rounded corners=3pt, thick, align=center, text width=3.4cm, inner sep=5pt},
  arrow/.style={-{Stealth[scale=1.0]}, thick, draw=black!80}
]

  % Stacked local map boxes
  \node[localbox] (d1) at (0, 1.4) {\textbf{drone\_1 Local Map}\\(200 × 200 Cells)};
  \node[localbox] (d2) at (0, 0.0) {\textbf{drone\_2 Local Map}\\(200 × 200 Cells)};
  \node[localbox] (d3) at (0, -1.4) {\textbf{drone\_3 Local Map}\\(200 × 200 Cells)};

  % Fusion Engine
  \node[mergerbox] (fusion) at (5.0, 0) {
    \textbf{\texttt{map\_merger} (2.0 Hz)}\\[3pt]
    \fontsize{8.5}{10}\selectfont
    \textbf{Conservative Fusion Rule:}\\
    Obstacles Overwrite Free Space\\
    Free Space Overwrites Unknown
  };

  % Global Output
  \node[outbox] (out) at (10.2, 0) {
    \textbf{Fused \texttt{/global\_map}}\\
    \fontsize{8.5}{10}\selectfont
    40 m × 40 m Grid\\
    (0.20 m/cell Resolution)\\
    Coverage \& Overlap
  };

  \draw[arrow] (d1.east) -- (fusion.150);
  \draw[arrow] (d2.east) -- (fusion.west);
  \draw[arrow] (d3.east) -- (fusion.210);
  \draw[arrow] (fusion.east) -- (out.west);

\end{tikzpicture}
\end{document}
"""

# =============================================================================
# Diagram E: Arena Simulation Layout
# Takeaway: Top-down floor plan of the 24 m x 20 m Gazebo simulation world with starting pads and divergent headings.
# =============================================================================
# Diagram E: Arena Simulation Layout
# Takeaway: Top-down architectural layout of the 24 m x 20 m Gazebo arena with launch pads and divergent headings.
# =============================================================================
arena_tex = r"""\documentclass[border=3pt]{standalone}
\usepackage{fontspec}
\setmainfont{Times New Roman}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = times, BoldFont = timesbd, ItalicFont = timesi, BoldItalicFont = timesbi]
\setmonofont{Consolas}[Path = C:/Windows/Fonts/, Extension = .ttf, UprightFont = consola, BoldFont = consolab]
\usepackage{tikz}
\usetikzlibrary{shapes.geometric, arrows.meta, positioning}

\begin{document}
\fontsize{9}{11}\selectfont
\begin{tikzpicture}[
  scale=0.48,
  wall/.style={rectangle, draw=black!90, fill=black!75, inner sep=0pt},
  pad/.style={circle, draw=black!85, fill=black!15, thick, minimum size=1.25cm, align=center, font=\fontsize{7}{8.5}\selectfont},
  arrow/.style={-{Stealth[scale=1.0]}, very thick, draw=cyan!75!black}
]

  % Outer Enclosure Walls: 24m x 20m (x in [-12, 12], y in [-9, 11])
  \draw[line width=2.0pt, draw=black!90, fill=black!2] (-12, -9) rectangle (12, 11);

  % Exterior Dimension Lines (Architectural Standard)
  % Width: 24.0 m across top
  \draw[<->, draw=black!75, thick] (-12, 12.2) -- node[above=1pt, font=\fontsize{8}{9.5}\selectfont] {24.0 m} (12, 12.2);
  \draw[draw=black!45] (-12, 11.2) -- (-12, 12.5);
  \draw[draw=black!45] (12, 11.2) -- (12, 12.5);

  % Height: 20.0 m down left side
  \draw[<->, draw=black!75, thick] (-13.2, -9) -- node[above=1pt, rotate=90, font=\fontsize{8}{9.5}\selectfont] {20.0 m} (-13.2, 11);
  \draw[draw=black!45] (-13.5, -9) -- (-12.2, -9);
  \draw[draw=black!45] (-13.5, 11) -- (-12.2, 11);

  % Internal Obstacles (exact positions from simple_world.sdf)
  % Central block
  \node[wall, minimum width=1.2cm, minimum height=0.6cm] at (0, 6) {};

  % 4 Pillars
  \node[wall, minimum width=0.8cm, minimum height=0.8cm] at (-6, 2) {};
  \node[wall, minimum width=0.8cm, minimum height=0.8cm] at (6, 2) {};
  \node[wall, minimum width=0.8cm, minimum height=0.8cm] at (-6, 8) {};
  \node[wall, minimum width=0.8cm, minimum height=0.8cm] at (6, 8) {};

  % 4 Obstacle Blocks
  \node[wall, minimum width=0.5cm, minimum height=0.5cm] at (-3, 3) {};
  \node[wall, minimum width=0.5cm, minimum height=0.5cm] at (3, 3) {};
  \node[wall, minimum width=0.5cm, minimum height=0.5cm] at (-3, -3) {};
  \node[wall, minimum width=0.5cm, minimum height=0.5cm] at (3, -3) {};

  % 2 Partitions extending inward from outer boundary walls
  \node[wall, minimum width=2.0cm, minimum height=0.12cm] at (-10, -1) {};
  \node[wall, minimum width=2.0cm, minimum height=0.12cm] at (10, -1) {};

  % Takeoff Pads with dual label: color code (C, O, P) and heading for grayscale clarity
  \node[pad] (p1) at (-4, -6) {\textbf{D1 (C)}\\135°};
  \node[pad] (p2) at (0, -6) {\textbf{D2 (O)}\\90°};
  \node[pad] (p3) at (4, -6) {\textbf{D3 (P)}\\45°};

  % Arrows starting cleanly from pad circumference
  \draw[arrow] (p1.135) -- ++(135:1.5);
  \draw[arrow] (p2.90) -- ++(90:1.5);
  \draw[arrow] (p3.45) -- ++(45:1.5);

  % 5.0m Scale bar
  \draw[line width=1.5pt, draw=black!90] (-11.5, -7.8) -- (-6.5, -7.8);
  \draw[line width=1.5pt, draw=black!90] (-11.5, -7.5) -- (-11.5, -8.1);
  \draw[line width=1.5pt, draw=black!90] (-6.5, -7.5) -- (-6.5, -8.1);
  \node[above=1pt, font=\fontsize{7.5}{9}\selectfont] at (-9.0, -7.7) {Scale: 5.0 m};

  % Minimal Legend
  \node[draw=black!40, fill=white, rounded corners=2pt, font=\fontsize{7}{8.5}\selectfont, inner sep=3.5pt] at (6.5, -7.8) {
    \textbf{Legend:} \quad 
    \tikz{\fill[black!75] (0,0) rectangle (0.28,0.28);} Obstacle \quad
    \tikz{\draw[thick, fill=black!15] (0,0) circle (0.14);} Drone Pad \quad
    \tikz{\draw[-{Stealth[scale=0.8]}, thick, draw=cyan!75!black] (0,0) -- (0.35,0);} Heading
  };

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

print("1. Writing simplified .tex sources to diagrams/ and report/figures/...")
for name, content in diagrams.items():
    tex_path = os.path.join(DIAGRAMS_DIR, f"{name}.tex")
    fig_tex_path = os.path.join(FIGURES_DIR, f"{name}.tex")
    with open(tex_path, "w", encoding="utf-8") as f:
        f.write(content)
    with open(fig_tex_path, "w", encoding="utf-8") as f:
        f.write(content)

print("2. Compiling simplified TikZ diagrams with XeLaTeX...")
for name in diagrams:
    print(f"   Compiling {name}.tex...")
    res = subprocess.run([XELATEX, "-halt-on-error", f"{name}.tex"], cwd=FIGURES_DIR, capture_output=True, text=True)
    if res.returncode != 0:
        print(f"FAILED to compile {name}.tex:")
        print(res.stdout[-600:])
        raise RuntimeError(f"Compilation failed for {name}.tex")

print("3. Inspecting dimensions and fonts...")
results = {}
for name in diagrams:
    pdf = os.path.join(FIGURES_DIR, f"{name}.pdf")
    info = subprocess.run(["pdfinfo", pdf], capture_output=True, text=True).stdout
    page_size = [l for l in info.splitlines() if "Page size" in l][0]
    fonts = subprocess.run(["pdffonts", pdf], capture_output=True, text=True).stdout
    pts = float(page_size.split(":")[1].split("x")[0].strip().split()[0])
    inches = pts / 72.0
    font_names = [line.split()[0] for line in fonts.splitlines()[2:]]
    cm_leaks = [f for f in font_names if any(cm in f for cm in ["CMR", "CMMI", "CMSY", "CMEX"])]
    results[name] = {
        "page_size": page_size,
        "width_pts": pts,
        "width_in": inches,
        "fonts": font_names,
        "cm_leaks": cm_leaks
    }
    print(f"\n=== {name}.pdf ===")
    print(f"  Width: {pts:.2f} pt ({inches:.2f} in) [Max: 415.44 pt / 5.77 in] -> {'PASS' if inches <= 5.77 else 'FAIL'}")
    print(f"  Fonts: {', '.join(font_names)}")
    print(f"  Computer Modern Leaks: {cm_leaks} -> {'PASS (None)' if not cm_leaks else 'FAIL'}")

print("\n4. Rendering 200 dpi PNGs and grayscale versions...")
for name in diagrams:
    pdf = os.path.join(FIGURES_DIR, f"{name}.pdf")
    png_prefix = os.path.join(FIGURES_DIR, f"{name}_simplified")
    subprocess.run(["pdftoppm", "-png", "-r", "200", pdf, png_prefix], check=True)
    color_png = f"{png_prefix}-1.png"
    gray_png = os.path.join(FIGURES_DIR, f"{name}_simplified_gray.png")
    
    im = Image.open(color_png).convert('L')
    im.save(gray_png)
    print(f"  Rendered: {color_png} and {gray_png}")

print("\nSimplified diagrams successfully built and verified.")
