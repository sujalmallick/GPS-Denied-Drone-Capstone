#!/usr/bin/env python3
"""
Diagram Generator for Capstone Project Report
Generates:
1. Valid .drawio XML files in /diagrams
2. Standalone LaTeX TikZ vector graphics compiled to PDF in report/figures/
Style: Times New Roman, 10 pt equivalent, grayscale + 1 accent color (#0284C7), width <= 5.77 in (146.5 mm).
"""

import os
import subprocess

DIAGRAMS_DIR = os.path.abspath("diagrams")
FIGURES_DIR = os.path.abspath("report/figures")
os.makedirs(DIAGRAMS_DIR, exist_ok=True)
os.makedirs(FIGURES_DIR, exist_ok=True)

# ---------------------------------------------------------------------------
# 1. System Block Diagram
# ---------------------------------------------------------------------------
system_arch_drawio = """<mxfile host="Electron" modified="2026-11-30T17:15:00.000Z" agent="Antigravity" version="21.0.0" type="device">
  <diagram id="system_architecture" name="System Architecture">
    <mxGraphModel dx="1000" dy="800" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="827" pageHeight="1169" math="0" shadow="0">
      <root>
        <mxCell id="0"/>
        <mxCell id="1" parent="0"/>
        
        <!-- Gazebo Simulation Layer -->
        <mxCell id="box_gazebo" value="Gazebo Harmonic 8.15+ (Physics &amp; Sensors)&#xa;DART Physics Engine | World: simple_world.sdf&#xa;3x Iris Quadrotors (quadrotor_px4.sdf)&#xa;Odometry Plugin (30 Hz) | IMU (250 Hz) | Depth Camera (30 Hz)" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fontColor=#000000;fillColor=#F3F4F6;strokeColor=#4B5563;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="40" width="500" height="70" as="geometry"/>
        </mxCell>
        
        <!-- ros_gz_bridge -->
        <mxCell id="box_bridge" value="ros_gz_bridge (16 Bidirectional / Unidirectional Channels)&#xa;/clock (100 Hz relay) | /{ns}/odom | /{ns}/depth/image | /{ns}/imu | /{ns}/cmd_vel" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fontColor=#FFFFFF;fillColor=#1F2937;strokeColor=#111827;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="140" width="500" height="50" as="geometry"/>
        </mxCell>
        
        <!-- ROS 2 Swarm Autonomy Layer -->
        <mxCell id="box_swarm" value="ROS 2 Jazzy Jalisco Swarm Autonomy Stack&#xa;(Isolated Namespaces: /drone_1, /drone_2, /drone_3)" style="swimlane;fontFamily=Times New Roman;fontSize=10;fontStyle=1;startSize=23;fillColor=#F9FAFB;strokeColor=#6B7280;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="220" width="500" height="150" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_depth" value="depth_mapper&#xa;Local Grid (2 Hz)" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#FFFFFF;strokeColor=#4B5563;" vertex="1" parent="box_swarm">
          <mxGeometry x="20" y="40" width="120" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_merger" value="map_merger&#xa;Conservative Fusion (2 Hz)" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#0284C7;fontColor=#FFFFFF;strokeColor=#0369A1;fontStyle=1;" vertex="1" parent="box_swarm">
          <mxGeometry x="190" y="40" width="130" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_allocator" value="task_allocator&#xa;Algorithm 1 (1 Hz)" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#0284C7;fontColor=#FFFFFF;strokeColor=#0369A1;fontStyle=1;" vertex="1" parent="box_swarm">
          <mxGeometry x="350" y="40" width="130" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_flight" value="flight_controller&#xa;A* Path Planner &amp; Tracking" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#FFFFFF;strokeColor=#4B5563;" vertex="1" parent="box_swarm">
          <mxGeometry x="190" y="100" width="130" height="40" as="geometry"/>
        </mxCell>
        
        <!-- Ground Control Station -->
        <mxCell id="box_gcs" value="RViz2 Single-Window Ground Control Station (GCS)&#xa;3D Quadrotor Models | /global_map | Trajectory Trails | 2.0 m Exclusion Circles" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fontColor=#000000;fillColor=#E5E7EB;strokeColor=#374151;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="400" width="500" height="50" as="geometry"/>
        </mxCell>
        
        <!-- Connectors -->
        <mxCell id="edge1" style="edgeStyle=orthogonalEdgeStyle;rounded=0;orthogonalLoop=1;jettySize=auto;html=1;endArrow=classic;strokeWidth=1.5;strokeColor=#111827;" edge="1" parent="1" source="box_gazebo" target="box_bridge">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="edge2" style="edgeStyle=orthogonalEdgeStyle;rounded=0;orthogonalLoop=1;jettySize=auto;html=1;endArrow=classic;strokeWidth=1.5;strokeColor=#111827;" edge="1" parent="1" source="box_bridge" target="box_swarm">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="edge3" style="edgeStyle=orthogonalEdgeStyle;rounded=0;orthogonalLoop=1;jettySize=auto;html=1;endArrow=classic;strokeWidth=1.5;strokeColor=#111827;" edge="1" parent="1" source="box_swarm" target="box_gcs">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>"""

with open(os.path.join(DIAGRAMS_DIR, "system_architecture.drawio"), "w", encoding="utf-8") as f:
    f.write(system_arch_drawio)

# ---------------------------------------------------------------------------
# 2. ROS 2 Node and Topic Graph (Derived from real codebase)
# ---------------------------------------------------------------------------
node_topic_drawio = """<mxfile host="Electron" modified="2026-11-30T17:15:00.000Z" agent="Antigravity" version="21.0.0" type="device">
  <diagram id="ros2_node_topic_graph" name="ROS 2 Node and Topic Graph">
    <mxGraphModel dx="1000" dy="800" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="827" pageHeight="1169" math="0" shadow="0">
      <root>
        <mxCell id="0"/>
        <mxCell id="1" parent="0"/>
        
        <!-- External Bridge -->
        <mxCell id="node_bridge" value="ros_gz_bridge" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#1F2937;fontColor=#FFFFFF;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="30" y="100" width="100" height="50" as="geometry"/>
        </mxCell>
        
        <!-- Drone Subsystem (Template for drone_1, drone_2, drone_3) -->
        <mxCell id="ns_drone" value="Namespace: /drone_i (i in {1, 2, 3})" style="swimlane;fontFamily=Times New Roman;fontSize=10;fontStyle=1;startSize=23;fillColor=#F9FAFB;strokeColor=#4B5563;" vertex="1" parent="1">
          <mxGeometry x="160" y="40" width="360" height="170" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_dm" value="depth_mapper_{ns}" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#E5E7EB;strokeColor=#374151;" vertex="1" parent="ns_drone">
          <mxGeometry x="20" y="40" width="110" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_fc" value="flight_controller_{ns}" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#E5E7EB;strokeColor=#374151;" vertex="1" parent="ns_drone">
          <mxGeometry x="230" y="100" width="110" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="topic_localmap" value="/{ns}/map (2 Hz)" style="shape=parallelogram;perimeter=parallelogramPerimeter;whiteSpace=wrap;html=1;fixedSize=1;fontFamily=Times New Roman;fontSize=8;fillColor=#FFFFFF;strokeColor=#6B7280;" vertex="1" parent="ns_drone">
          <mxGeometry x="20" y="110" width="110" height="30" as="geometry"/>
        </mxCell>
        
        <!-- Swarm Nodes -->
        <mxCell id="node_merger" value="map_merger" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#0284C7;fontColor=#FFFFFF;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="180" y="250" width="110" height="50" as="geometry"/>
        </mxCell>
        
        <mxCell id="topic_globalmap" value="/global_map (2.0 Hz)" style="shape=parallelogram;perimeter=parallelogramPerimeter;whiteSpace=wrap;html=1;fixedSize=1;fontFamily=Times New Roman;fontSize=9;fillColor=#FFFFFF;strokeColor=#0284C7;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="340" y="255" width="140" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="node_allocator" value="task_allocator&#xa;(Algorithm 1)" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#0284C7;fontColor=#FFFFFF;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="350" y="340" width="120" height="50" as="geometry"/>
        </mxCell>
        
        <!-- RViz2 -->
        <mxCell id="node_rviz" value="rviz2_swarm" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#374151;fontColor=#FFFFFF;" vertex="1" parent="1">
          <mxGeometry x="180" y="340" width="110" height="50" as="geometry"/>
        </mxCell>
        
        <!-- Topic Edges -->
        <mxCell id="e1" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="node_bridge" target="node_dm">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="e2" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="ns_drone" source="node_dm" target="topic_localmap">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="e3" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#0284C7;strokeWidth=1.5;" edge="1" parent="1" source="topic_localmap" target="node_merger">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="e4" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#0284C7;strokeWidth=1.5;" edge="1" parent="1" source="node_merger" target="topic_globalmap">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="e5" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#0284C7;strokeWidth=1.5;" edge="1" parent="1" source="topic_globalmap" target="node_allocator">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="e6" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="node_allocator" target="node_fc">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        <mxCell id="e7" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="node_fc" target="node_bridge">
          <mxGeometry relative="1" as="geometry">
            <Array points="510, 160; 540, 160; 540, 20; 80, 20; 80, 100"/>
          </mxGeometry>
        </mxCell>
        <mxCell id="e8" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="topic_globalmap" target="node_rviz">
          <mxGeometry relative="1" as="geometry"/>
        </mxCell>
        
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>"""

with open(os.path.join(DIAGRAMS_DIR, "ros2_node_topic_graph.drawio"), "w", encoding="utf-8") as f:
    f.write(node_topic_drawio)

# ---------------------------------------------------------------------------
# 3. Algorithm 1 Flowchart
# ---------------------------------------------------------------------------
algo_flowchart_drawio = """<mxfile host="Electron" modified="2026-11-30T17:15:00.000Z" agent="Antigravity" version="21.0.0" type="device">
  <diagram id="algorithm1_flowchart" name="Algorithm 1 Flowchart">
    <mxGraphModel dx="1000" dy="800" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="827" pageHeight="1169" math="0" shadow="0">
      <root>
        <mxCell id="0"/>
        <mxCell id="1" parent="0"/>
        
        <mxCell id="step_start" value="Start / Timer Trigger (1.0 Hz)" style="rounded=1;arcSize=50;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#1F2937;fontColor=#FFFFFF;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="190" y="30" width="160" height="35" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_input" value="Ingest /global_map &amp; Drone Poses p_i&#xa;(i in {1, 2, 3})" style="shape=parallelogram;perimeter=parallelogramPerimeter;whiteSpace=wrap;html=1;fixedSize=1;fontFamily=Times New Roman;fontSize=9;fillColor=#F3F4F6;strokeColor=#4B5563;" vertex="1" parent="1">
          <mxGeometry x="160" y="90" width="220" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_arrival" value="Check Active Target:&#xa;||p_i - w_i|| &lt;= 0.8 m ?" style="rhombus;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#E5E7EB;strokeColor=#374151;" vertex="1" parent="1">
          <mxGeometry x="180" y="155" width="180" height="60" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_release" value="Release Spatial Exclusion Lock;&#xa;Mark Frontier Explored" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#FFFFFF;strokeColor=#4B5563;" vertex="1" parent="1">
          <mxGeometry x="390" y="165" width="140" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_detect" value="Frontier Extraction &amp; DBSCAN Clustering:&#xa;Detect Free-Unknown Boundary Cells;&#xa;Filter Clusters &lt; 5 Cells -&gt; Centroids F" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#F3F4F6;strokeColor=#4B5563;" vertex="1" parent="1">
          <mxGeometry x="170" y="240" width="200" height="50" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_utility" value="Compute Distance-Discounted Utility:&#xa;U(d_i, f_j) = |C_j| * exp(-lambda * dist(p_i, f_j))" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#0284C7;fontColor=#FFFFFF;strokeColor=#0369A1;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="165" y="315" width="210" height="45" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_assign" value="Greedy Allocation with Spatial Lock:&#xa;Assign max U(d_i, f_j);&#xa;Reserve Exclusion Radius r_lock = 2.0 m" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#0284C7;fontColor=#FFFFFF;strokeColor=#0369A1;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="165" y="385" width="210" height="50" as="geometry"/>
        </mxCell>
        
        <mxCell id="step_pub" value="Publish /{ns}/cmd_pose Setpoint;&#xa;Commit Waypoint Persistently" style="rounded=1;arcSize=50;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#1F2937;fontColor=#FFFFFF;fontStyle=1;" vertex="1" parent="1">
          <mxGeometry x="180" y="460" width="180" height="40" as="geometry"/>
        </mxCell>
        
        <!-- Arrows -->
        <mxCell id="a1" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;" edge="1" parent="1" source="step_start" target="step_input"/>
        <mxCell id="a2" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;" edge="1" parent="1" source="step_input" target="step_arrival"/>
        <mxCell id="a3" value="Yes" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;fontFamily=Times New Roman;fontSize=9;" edge="1" parent="1" source="step_arrival" target="step_release"/>
        <mxCell id="a4" value="No" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;fontFamily=Times New Roman;fontSize=9;" edge="1" parent="1" source="step_arrival" target="step_detect"/>
        <mxCell id="a5" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;" edge="1" parent="1" source="step_release" target="step_detect">
          <mxGeometry relative="1" as="geometry">
            <Array points="460, 265"/>
          </mxGeometry>
        </mxCell>
        <mxCell id="a6" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;" edge="1" parent="1" source="step_detect" target="step_utility"/>
        <mxCell id="a7" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;" edge="1" parent="1" source="step_utility" target="step_assign"/>
        <mxCell id="a8" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;strokeWidth=1.2;" edge="1" parent="1" source="step_assign" target="step_pub"/>
        
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>"""

with open(os.path.join(DIAGRAMS_DIR, "algorithm1_flowchart.drawio"), "w", encoding="utf-8") as f:
    f.write(algo_flowchart_drawio)

# ---------------------------------------------------------------------------
# 4. Map Fusion Pipeline Diagram
# ---------------------------------------------------------------------------
map_fusion_drawio = """<mxfile host="Electron" modified="2026-11-30T17:15:00.000Z" agent="Antigravity" version="21.0.0" type="device">
  <diagram id="map_fusion_pipeline" name="Conservative Map Fusion Pipeline">
    <mxGraphModel dx="1000" dy="800" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="827" pageHeight="1169" math="0" shadow="0">
      <root>
        <mxCell id="0"/>
        <mxCell id="1" parent="0"/>
        
        <mxCell id="m1" value="drone_1 Local Grid&#xa;M_1(x, y) at 2.0 Hz" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#F3F4F6;strokeColor=#0284C7;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="40" width="130" height="40" as="geometry"/>
        </mxCell>
        <mxCell id="m2" value="drone_2 Local Grid&#xa;M_2(x, y) at 2.0 Hz" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#F3F4F6;strokeColor=#D97706;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="100" width="130" height="40" as="geometry"/>
        </mxCell>
        <mxCell id="m3" value="drone_3 Local Grid&#xa;M_3(x, y) at 2.0 Hz" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#F3F4F6;strokeColor=#7C3AED;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="40" y="160" width="130" height="40" as="geometry"/>
        </mxCell>
        
        <mxCell id="box_fusion" value="map_merger Core: Conservative Fusion Logic (2.0 Hz)&#xa;&#xa;1. Transform local grid poses to global 'map' frame&#xa;2. Cell-wise Asymmetric Fusion Operator:&#xa;   If ANY drone observes cell == OCCUPIED (P &gt;= 65):&#xa;      M_global(x, y) = 100 (Obstacle Locked)&#xa;   Else if ANY drone observes cell == FREE (P == 0):&#xa;      M_global(x, y) = 0 (Free Space)&#xa;   Else: M_global(x, y) = -1 (Unknown)&#xa;3. Compute Exploration Coverage % &amp; Overlap Ratio" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;align=left;spacingLeft=10;fillColor=#FFFFFF;strokeColor=#1F2937;strokeWidth=1.5;" vertex="1" parent="1">
          <mxGeometry x="220" y="30" width="310" height="180" as="geometry"/>
        </mxCell>
        
        <mxCell id="box_output" value="/global_map (nav_msgs/OccupancyGrid)&#xa;400 x 400 cells | 0.10 m/cell | Extent: 40 m x 40 m" style="rounded=1;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fillColor=#0284C7;fontColor=#FFFFFF;fontStyle=1;strokeColor=#0369A1;" vertex="1" parent="1">
          <mxGeometry x="130" y="240" width="320" height="45" as="geometry"/>
        </mxCell>
        
        <mxCell id="c1" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="m1" target="box_fusion"/>
        <mxCell id="c2" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="m2" target="box_fusion"/>
        <mxCell id="c3" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#374151;" edge="1" parent="1" source="m3" target="box_fusion"/>
        <mxCell id="c4" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=classic;strokeColor=#0284C7;strokeWidth=1.5;" edge="1" parent="1" source="box_fusion" target="box_output"/>
        
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>"""

with open(os.path.join(DIAGRAMS_DIR, "map_fusion_pipeline.drawio"), "w", encoding="utf-8") as f:
    f.write(map_fusion_drawio)

# ---------------------------------------------------------------------------
# 5. Arena Simulation Layout Diagram
# ---------------------------------------------------------------------------
arena_drawio = """<mxfile host="Electron" modified="2026-11-30T17:15:00.000Z" agent="Antigravity" version="21.0.0" type="device">
  <diagram id="arena_simulation_layout" name="Arena Simulation Layout">
    <mxGraphModel dx="1000" dy="800" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="827" pageHeight="1169" math="0" shadow="0">
      <root>
        <mxCell id="0"/>
        <mxCell id="1" parent="0"/>
        
        <!-- Arena Boundary -->
        <mxCell id="arena_wall" value="Bounded Indoor Arena (simple_world.sdf): 40 m x 40 m Bounding Enclosure" style="rounded=0;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=10;fontStyle=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=2;verticalAlign=top;spacingTop=8;" vertex="1" parent="1">
          <mxGeometry x="40" y="30" width="480" height="340" as="geometry"/>
        </mxCell>
        
        <!-- Static Obstacles -->
        <mxCell id="obs1" value="Obstacle Wall 1&#xa;(Concrete)" style="rounded=0;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#4B5563;fontColor=#FFFFFF;strokeColor=#1F2937;" vertex="1" parent="arena_wall">
          <mxGeometry x="80" y="60" width="40" height="120" as="geometry"/>
        </mxCell>
        
        <mxCell id="obs2" value="Center Pillar&#xa;(Structural)" style="rounded=0;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#4B5563;fontColor=#FFFFFF;strokeColor=#1F2937;" vertex="1" parent="arena_wall">
          <mxGeometry x="220" y="110" width="60" height="60" as="geometry"/>
        </mxCell>
        
        <mxCell id="obs3" value="Obstacle Wall 2&#xa;(Partition)" style="rounded=0;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#4B5563;fontColor=#FFFFFF;strokeColor=#1F2937;" vertex="1" parent="arena_wall">
          <mxGeometry x="360" y="60" width="40" height="120" as="geometry"/>
        </mxCell>
        
        <!-- Landing Pads & Initial Headings -->
        <mxCell id="pad1" value="Pad 1: drone_1&#xa;(-4.0, -6.0)&#xa;Heading: 135 deg" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#E0F2FE;strokeColor=#0284C7;strokeWidth=1.5;fontColor=#0369A1;" vertex="1" parent="arena_wall">
          <mxGeometry x="70" y="240" width="100" height="60" as="geometry"/>
        </mxCell>
        
        <mxCell id="pad2" value="Pad 2: drone_2&#xa;(0.0, -6.0)&#xa;Heading: 90 deg" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#FEF3C7;strokeColor=#D97706;strokeWidth=1.5;fontColor=#B45309;" vertex="1" parent="arena_wall">
          <mxGeometry x="200" y="240" width="100" height="60" as="geometry"/>
        </mxCell>
        
        <mxCell id="pad3" value="Pad 3: drone_3&#xa;(4.0, -6.0)&#xa;Heading: 45 deg" style="shape=ellipse;whiteSpace=wrap;html=1;fontFamily=Times New Roman;fontSize=9;fillColor=#F3E8FF;strokeColor=#7C3AED;strokeWidth=1.5;fontColor=#6D28D9;" vertex="1" parent="arena_wall">
          <mxGeometry x="330" y="240" width="100" height="60" as="geometry"/>
        </mxCell>
        
        <!-- Heading Arrows -->
        <mxCell id="h1" value="Depth FOV (87 deg)" style="endArrow=classic;html=1;strokeColor=#0284C7;strokeWidth=1.5;fontFamily=Times New Roman;fontSize=8;" edge="1" parent="arena_wall" source="pad1">
          <mxGeometry relative="1" as="geometry">
            <mxPoint x="80" y="200" as="targetPoint"/>
          </mxGeometry>
        </mxCell>
        <mxCell id="h2" value="Depth FOV (87 deg)" style="endArrow=classic;html=1;strokeColor=#D97706;strokeWidth=1.5;fontFamily=Times New Roman;fontSize=8;" edge="1" parent="arena_wall" source="pad2">
          <mxGeometry relative="1" as="geometry">
            <mxPoint x="250" y="190" as="targetPoint"/>
          </mxGeometry>
        </mxCell>
        <mxCell id="h3" value="Depth FOV (87 deg)" style="endArrow=classic;html=1;strokeColor=#7C3AED;strokeWidth=1.5;fontFamily=Times New Roman;fontSize=8;" edge="1" parent="arena_wall" source="pad3">
          <mxGeometry relative="1" as="geometry">
            <mxPoint x="420" y="200" as="targetPoint"/>
          </mxGeometry>
        </mxCell>
        
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>"""

with open(os.path.join(DIAGRAMS_DIR, "arena_simulation_layout.drawio"), "w", encoding="utf-8") as f:
    f.write(arena_drawio)

print("Generated all 5 .drawio files in /diagrams successfully.")
