#!/usr/bin/env python3
"""
Replaces \\ with \newline inside Table 4.1 message format cells in report/capstone_report.tex
"""
import os
import re

TEX_FILE = os.path.abspath("report/capstone_report.tex")

with open(TEX_FILE, "r", encoding="utf-8") as f:
    text = f.read()

table_4_1_fixed = r"""\begin{table}[htbp]
\centering
\caption{ROS 2 Middleware Topic Dictionary and Interface Specifications.}
\label{tab:complete_topic_specs}
\begin{spacing}{1.0}\fontsize{8.5}{10.5}\selectfont
\begin{tabularx}{\textwidth}{|p{1.3in}|p{0.75in}|>{\raggedright\arraybackslash\fontsize{8}{9.5}\selectfont}X|c|p{1.1in}|}
\hline
\textbf{Topic Identifier} & \textbf{Namespace} & \textbf{Message Format} & \textbf{Rate} & \textbf{QoS Profile} \\ \hline
\texttt{/clock} & Global & \texttt{rosgraph\_msgs/}\newline\texttt{msg/Clock} & 250 Hz & Best Effort \\ \hline
\texttt{depth\_camera/image} & \texttt{/drone\_i} & \texttt{sensor\_msgs/}\newline\texttt{msg/Image} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{depth\_camera/info} & \texttt{/drone\_i} & \texttt{sensor\_msgs/}\newline\texttt{msg/CameraInfo} & 30 Hz & Reliable (Transient) \\ \hline
\texttt{odometry} & \texttt{/drone\_i} & \texttt{nav\_msgs/}\newline\texttt{msg/Odometry} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{imu} & \texttt{/drone\_i} & \texttt{sensor\_msgs/}\newline\texttt{msg/Imu} & 250 Hz & Best Effort (Sensor) \\ \hline
\texttt{cmd\_vel} & \texttt{/drone\_i} & \texttt{geometry\_msgs/}\newline\texttt{msg/Twist} & 20 Hz & Reliable (Volatile) \\ \hline
\texttt{local\_map} & \texttt{/drone\_i} & \texttt{nav\_msgs/}\newline\texttt{msg/OccupancyGrid} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{/global\_map} & Global & \texttt{nav\_msgs/}\newline\texttt{msg/OccupancyGrid} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{target\_waypoint} & \texttt{/drone\_i} & \texttt{geometry\_msgs/}\newline\texttt{msg/PointStamped} & Event & Reliable (Transient) \\ \hline
\texttt{/swarm/markers} & Global & \texttt{visualization\_msgs/}\newline\texttt{msg/MarkerArray} & 2.0 Hz & Reliable (Volatile) \\ \hline
\end{tabularx}
\end{spacing}
\end{table}"""

pattern = re.compile(r"\\begin\{table\}\[htbp\].*?\\caption\{ROS 2 Middleware Topic Dictionary and Interface Specifications\.\}.*?\\end\{table\}", re.DOTALL)
text = pattern.sub(table_4_1_fixed, text)

with open(TEX_FILE, "w", encoding="utf-8") as f:
    f.write(text)

print("Updated Table 4.1 with newline inside cells successfully.")
