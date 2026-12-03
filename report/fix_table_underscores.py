#!/usr/bin/env python3
"""
Fixes underscores in Table 4.1 in report/capstone_report.tex
"""
import os

TEX_FILE = os.path.abspath("report/capstone_report.tex")

with open(TEX_FILE, "r", encoding="utf-8") as f:
    text = f.read()

bad_table = r"""\begin{table}[htbp]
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

clean_table = r"""\begin{table}[htbp]
\centering
\caption{ROS 2 Middleware Topic Dictionary and Interface Specifications.}
\label{tab:complete_topic_specs}
\begin{spacing}{1.0}\fontsize{8.5}{10.5}\selectfont
\begin{tabularx}{\textwidth}{|p{1.4in}|p{0.8in}|>{\raggedright\arraybackslash\fontsize{8}{9.5}\selectfont}X|c|p{1.1in}|}
\hline
\textbf{Topic Identifier} & \textbf{Namespace} & \textbf{Message Format} & \textbf{Rate} & \textbf{QoS Profile} \\ \hline
\texttt{/clock} & Global & \texttt{rosgraph\_msgs/}\\\texttt{msg/Clock} & 250 Hz & Best Effort \\ \hline
\texttt{depth\_camera/image} & \texttt{/drone\_i} & \texttt{sensor\_msgs/}\\\texttt{msg/Image} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{depth\_camera/info} & \texttt{/drone\_i} & \texttt{sensor\_msgs/}\\\texttt{msg/CameraInfo} & 30 Hz & Reliable (Transient) \\ \hline
\texttt{odometry} & \texttt{/drone\_i} & \texttt{nav\_msgs/}\\\texttt{msg/Odometry} & 30 Hz & Best Effort (Sensor) \\ \hline
\texttt{imu} & \texttt{/drone\_i} & \texttt{sensor\_msgs/}\\\texttt{msg/Imu} & 250 Hz & Best Effort (Sensor) \\ \hline
\texttt{cmd\_vel} & \texttt{/drone\_i} & \texttt{geometry\_msgs/}\\\texttt{msg/Twist} & 20 Hz & Reliable (Volatile) \\ \hline
\texttt{local\_map} & \texttt{/drone\_i} & \texttt{nav\_msgs/}\\\texttt{msg/OccupancyGrid} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{/global\_map} & Global & \texttt{nav\_msgs/}\\\texttt{msg/OccupancyGrid} & 2.0 Hz & Reliable (Transient) \\ \hline
\texttt{target\_waypoint} & \texttt{/drone\_i} & \texttt{geometry\_msgs/}\\\texttt{msg/PointStamped} & Event & Reliable (Transient) \\ \hline
\texttt{/swarm/markers} & Global & \texttt{visualization\_msgs/}\\\texttt{msg/MarkerArray} & 2.0 Hz & Reliable (Volatile) \\ \hline
\end{tabularx}
\end{spacing}
\end{table}"""

if bad_table in text:
    text = text.replace(bad_table, clean_table)
    with open(TEX_FILE, "w", encoding="utf-8") as f:
        f.write(text)
    print("Fixed underscores in Table 4.1 successfully.")
else:
    print("Could not find exact bad_table match, checking regex...")
    # fallback regex replacement
    pattern = re.compile(r"\\begin\{table\}\[htbp\].*?\\caption\{ROS 2 Middleware Topic Dictionary and Interface Specifications\.\}.*?\\end\{table\}", re.DOTALL)
    text = pattern.sub(clean_table, text)
    with open(TEX_FILE, "w", encoding="utf-8") as f:
        f.write(text)
    print("Regex replaced Table 4.1 successfully.")
