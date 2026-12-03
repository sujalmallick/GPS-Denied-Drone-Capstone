import re

def update_report_toc_and_labels():
    with open('report/capstone_report.tex', 'r', encoding='utf-8') as f:
        text = f.read()

    # Front matter labels
    if '\\label{page:lot}' not in text:
        text = text.replace('\\pghead{LIST OF TABLES}', '\\pghead{LIST OF TABLES}\\label{page:lot}')
    if '\\label{page:lof}' not in text:
        text = text.replace('\\pghead{LIST OF FIGURES}', '\\pghead{LIST OF FIGURES}\\label{page:lof}')
    if '\\label{page:loa}' not in text:
        text = text.replace('\\pghead{LIST OF ABBREVIATIONS}', '\\pghead{LIST OF ABBREVIATIONS}\\label{page:loa}')

    # Add chapter labels
    text = text.replace('\\startchapter{1}{INTRODUCTION}', '\\startchapter{1}{INTRODUCTION}\\label{chap:1}')
    text = text.replace('\\startchapter{2}{REQUIREMENT ANALYSIS}', '\\startchapter{2}{REQUIREMENT ANALYSIS}\\label{chap:2}')
    text = text.replace('\\startchapter{3}{METHODOLOGY ADOPTED}', '\\startchapter{3}{METHODOLOGY ADOPTED}\\label{chap:3}')
    text = text.replace('\\startchapter{4}{DESIGN SPECIFICATIONS}', '\\startchapter{4}{DESIGN SPECIFICATIONS}\\label{chap:4}')

    # Add section and subsection labels
    sec_labels = [
        # Chapter 1
        ('\\section{Project Overview}', '\\section{Project Overview}\\label{sec:project_overview}'),
        ('\\subsection{Technical Terminology}', '\\subsection{Technical Terminology}\\label{sec:technical_terminology}'),
        ('\\subsection{Problem Statement}', '\\subsection{Problem Statement}\\label{sec:problem_statement}'),
        ('\\subsection{Goal}', '\\subsection{Goal}\\label{sec:goal}'),
        ('\\subsection{Solution}', '\\subsection{Solution}\\label{sec:solution}'),
        ('\\section{Need Analysis}', '\\section{Need Analysis}\\label{sec:need_analysis}'),
        ('\\section{Research Gaps}', '\\section{Research Gaps}\\label{sec:research_gaps}'),
        ('\\section{Problem Definition and Scope}', '\\section{Problem Definition and Scope}\\label{sec:problem_scope}'),
        ('\\section{Assumptions and Constraints}', '\\section{Assumptions and Constraints}\\label{sec:assumptions_constraints}'),
        ('\\section{Standards}', '\\section{Standards}\\label{sec:standards}'),
        ('\\section{Objectives}', '\\section{Objectives}\\label{sec:objectives}'),
        ('\\section{Methodology Used}', '\\section{Methodology Used}\\label{sec:methodology_used}'),
        ('\\section{Project Outcomes and Deliverables}', '\\section{Project Outcomes and Deliverables}\\label{sec:outcomes_deliverables}'),
        ('\\section{Novelty of Work}', '\\section{Novelty of Work}\\label{sec:novelty}'),

        # Chapter 2
        ('\\section{Literature Survey}', '\\section{Literature Survey}\\label{sec:literature_survey}'),
        ('\\subsection{Preliminary Studies}', '\\subsection{Preliminary Studies}\\label{sec:preliminary_studies}'),
        ('\\subsection{Review of Methodologies}', '\\subsection{Review of Methodologies}\\label{sec:review_methodologies}'),
        ('\\subsubsection{GPS-Denied Aerial Navigation and State Estimation}', '\\subsubsection{GPS-Denied Aerial Navigation and State Estimation}\\label{sec:gps_denied_nav}'),
        ('\\subsubsection{Multi-Robot SLAM and Distributed Map Merging}', '\\subsubsection{Multi-Robot SLAM and Distributed Map Merging}\\label{sec:multi_robot_slam}'),
        ('\\subsection{Summary of Literature Survey}', '\\subsection{Summary of Literature Survey}\\label{sec:summary_lit_survey}'),
        ('\\section{Hardware and System Environment Requirements}', '\\section{Hardware and System Environment Requirements}\\label{sec:hardware_requirements}'),
        ('\\subsection{Quadrotor Airframe and Dynamic Parameters}', '\\subsection{Quadrotor Airframe and Dynamic Parameters}\\label{sec:quadrotor_parameters}'),
        ('\\subsection{Sensor Payload Specifications}', '\\subsection{Sensor Payload Specifications}\\label{sec:sensor_payload}'),
        ('\\subsection{Computational and Simulation Platform Requirements}', '\\subsection{Computational and Simulation Platform Requirements}\\label{sec:platform_requirements}'),
        ('\\section{Software Requirements Specification (SRS)}', '\\section{Software Requirements Specification (SRS)}\\label{sec:srs}'),
        ('\\subsection{User Interfaces}', '\\subsection{User Interfaces}\\label{sec:user_interfaces}'),
        ('\\subsection{Hardware Interfaces}', '\\subsection{Hardware Interfaces}\\label{sec:hardware_interfaces}'),
        ('\\subsection{Software Interfaces}', '\\subsection{Software Interfaces}\\label{sec:software_interfaces}'),
        ('\\subsection{Communication Interfaces}', '\\subsection{Communication Interfaces}\\label{sec:communication_interfaces}'),
        ('\\subsection{Functional Requirements}', '\\subsection{Functional Requirements}\\label{sec:functional_requirements}'),
        ('\\subsection{Non-Functional Requirements}', '\\subsection{Non-Functional Requirements}\\label{sec:non_functional_requirements}'),
        ('\\section{Cost Analysis}', '\\section{Cost Analysis}\\label{sec:cost_analysis}'),
        ('\\subsection{Simulation Software Environment Costs}', '\\subsection{Simulation Software Environment Costs}\\label{sec:software_costs}'),
        ('\\subsection{Projected Physical Hardware Deployment BOM}', '\\subsection{Projected Physical Hardware Deployment BOM}\\label{sec:hardware_bom}'),
        ('\\section{Risk Analysis}', '\\section{Risk Analysis}\\label{sec:risk_analysis}'),

        # Chapter 3
        ('\\section{System Architecture Overview}', '\\section{System Architecture Overview}\\label{sec:system_architecture}'),
        ('\\section{Perception and Local Occupancy Mapping}', '\\section{Perception and Local Occupancy Mapping}\\label{sec:perception_mapping}'),
        ('\\subsection{Depth Frame Projection to 2D Planar Range Scans}', '\\subsection{Depth Frame Projection to 2D Planar Range Scans}\\label{sec:depth_projection}'),
        ('\\subsection{Bresenham Raycasting and Occupancy Grid Integration}', '\\subsection{Bresenham Raycasting and Occupancy Grid Integration}\\label{sec:raycasting}'),
        ('\\subsection{State Estimation Grounding}', '\\subsection{State Estimation Grounding}\\label{sec:state_estimation_grounding}'),
        ('\\section{Multi-UAV Map Fusion Pipeline}', '\\section{Multi-UAV Map Fusion Pipeline}\\label{sec:map_fusion}'),
        ('\\subsection{Spatial Coordinate Alignment}', '\\subsection{Spatial Coordinate Alignment}\\label{sec:coord_alignment}'),
        ('\\subsection{Asymmetric Conservative Fusion Rule}', '\\subsection{Asymmetric Conservative Fusion Rule}\\label{sec:fusion_rule}'),
        ('\\subsection{Quantitative Swarm Exploration Metrics}', '\\subsection{Quantitative Swarm Exploration Metrics}\\label{sec:exploration_metrics}'),
        ('\\section{Distributed Frontier Extraction and Clustering}', '\\section{Distributed Frontier Extraction and Clustering}\\label{sec:frontier_extraction}'),
        ('\\subsection{Frontier Cell Identification}', '\\subsection{Frontier Cell Identification}\\label{sec:frontier_identification}'),
        ('\\subsection{Connected-Component Clustering and Information Gain}', '\\subsection{Connected-Component Clustering and Information Gain}\\label{sec:frontier_clustering}'),
        ('\\section{Cooperative Swarm Task Allocation (Algorithm 1)}', '\\section{Cooperative Swarm Task Allocation (Algorithm 1)}\\label{sec:task_allocation}'),
        ('\\subsection{Mathematical Formulation of Frontier Utility}', '\\subsection{Mathematical Formulation of Frontier Utility}\\label{sec:frontier_utility}'),
        ('\\subsection{Teammate Sensing Discount Factor}', '\\subsection{Teammate Sensing Discount Factor}\\label{sec:sensing_discount}'),
        ('\\subsection{Spatial Unknown-Space Partitioning}', '\\subsection{Spatial Unknown-Space Partitioning}\\label{sec:spatial_partitioning}'),
        ('\\subsection{Dynamic Spatial Exclusion Reservation}', '\\subsection{Dynamic Spatial Exclusion Reservation}\\label{sec:exclusion_reservation}'),
        ('\\subsection{Persistent Commitment and Proximity Arrival Release}', '\\subsection{Persistent Commitment and Proximity Arrival Release}\\label{sec:commitment_release}'),
        ('\\section{Trajectory Tracking and Velocity Deconfliction}', '\\section{Trajectory Tracking and Velocity Deconfliction}\\label{sec:trajectory_tracking}'),
        ('\\subsection{Horizontal Proportional-Derivative Position Tracking}', '\\subsection{Horizontal Proportional-Derivative Position Tracking}\\label{sec:pd_tracking}'),
        ('\\subsection{Active Yaw Steering Toward Exploration Tangent}', '\\subsection{Active Yaw Steering Toward Exploration Tangent}\\label{sec:yaw_steering}'),
        ('\\subsection{Reactive Inter-Drone Separation Velocity}', '\\subsection{Reactive Inter-Drone Separation Velocity}\\label{sec:reactive_separation}'),

        # Chapter 4
        ('\\section{Simulation Environment and World Modeling}', '\\section{Simulation Environment and World Modeling}\\label{sec:sim_environment}'),
        ('\\subsection{Physical Arena Geometry}', '\\subsection{Physical Arena Geometry}\\label{sec:arena_geometry}'),
        ('\\subsection{Internal Obstacle Distribution}', '\\subsection{Internal Obstacle Distribution}\\label{sec:obstacle_distribution}'),
        ('\\subsection{Initial Swarm Deployment and Heading Divergence}', '\\subsection{Initial Swarm Deployment and Heading Divergence}\\label{sec:spawn_divergence}'),
        ('\\section{Software Architecture and ROS 2 Node Decomposition}', '\\section{Software Architecture and ROS 2 Node Decomposition}\\label{sec:software_architecture}'),
        ('\\subsection{Node Specifications and Functional Roles}', '\\subsection{Node Specifications and Functional Roles}\\label{sec:node_specs}'),
        ('\\section{Communication Interface and Topic Specifications}', '\\section{Communication Interface and Topic Specifications}\\label{sec:comm_interfaces}'),
        ('\\section{Algorithmic and Operational Parameter Specifications}', '\\section{Algorithmic and Operational Parameter Specifications}\\label{sec:swarm_parameters_sec}')
    ]

    for target, repl in sec_labels:
        if repl not in text and target in text:
            text = text.replace(target, repl, 1)

    # Dynamic TOC
    dynamic_toc = """% ─── TABLE OF CONTENTS (Pages iv-vi) ────────────────────────────────────────
\\pghead{TABLE OF CONTENTS}
\\vspace{-10pt}
\\begin{spacing}{1.15}
\\noindent\\textbf{ABSTRACT} \\dotfill \\textbf{i}\\par
\\noindent\\textbf{DECLARATION} \\dotfill \\textbf{ii}\\par
\\noindent\\textbf{ACKNOWLEDGEMENT} \\dotfill \\textbf{iii}\\par
\\noindent\\textbf{LIST OF TABLES} \\dotfill \\textbf{\\pageref{page:lot}}\\par
\\noindent\\textbf{LIST OF FIGURES} \\dotfill \\textbf{\\pageref{page:lof}}\\par
\\noindent\\textbf{LIST OF ABBREVIATIONS} \\dotfill \\textbf{\\pageref{page:loa}}\\par
\\vspace{10pt}
\\noindent\\textbf{CHAPTER} \\hfill \\textbf{Page No.}\\par
\\vspace{6pt}
\\noindent\\textbf{1 -- INTRODUCTION} \\dotfill \\textbf{\\pageref{chap:1}}\\par
\\noindent\\hspace*{1.5em}1.1 Project Overview \\dotfill \\pageref{sec:project_overview}\\par
\\noindent\\hspace*{3.0em}1.1.1 Technical Terminology \\dotfill \\pageref{sec:technical_terminology}\\par
\\noindent\\hspace*{3.0em}1.1.2 Problem Statement \\dotfill \\pageref{sec:problem_statement}\\par
\\noindent\\hspace*{3.0em}1.1.3 Goal \\dotfill \\pageref{sec:goal}\\par
\\noindent\\hspace*{3.0em}1.1.4 Solution \\dotfill \\pageref{sec:solution}\\par
\\noindent\\hspace*{1.5em}1.2 Need Analysis \\dotfill \\pageref{sec:need_analysis}\\par
\\noindent\\hspace*{1.5em}1.3 Research Gaps \\dotfill \\pageref{sec:research_gaps}\\par
\\noindent\\hspace*{1.5em}1.4 Problem Definition and Scope \\dotfill \\pageref{sec:problem_scope}\\par
\\noindent\\hspace*{1.5em}1.5 Assumptions and Constraints \\dotfill \\pageref{sec:assumptions_constraints}\\par
\\noindent\\hspace*{1.5em}1.6 Standards \\dotfill \\pageref{sec:standards}\\par
\\noindent\\hspace*{1.5em}1.7 Objectives \\dotfill \\pageref{sec:objectives}\\par
\\noindent\\hspace*{1.5em}1.8 Methodology Used \\dotfill \\pageref{sec:methodology_used}\\par
\\noindent\\hspace*{1.5em}1.9 Project Outcomes and Deliverables \\dotfill \\pageref{sec:outcomes_deliverables}\\par
\\noindent\\hspace*{1.5em}1.10 Novelty of Work \\dotfill \\pageref{sec:novelty}\\par
\\vspace{6pt}
\\noindent\\textbf{2 -- REQUIREMENT ANALYSIS} \\dotfill \\textbf{\\pageref{chap:2}}\\par
\\noindent\\hspace*{1.5em}2.1 Literature Survey \\dotfill \\pageref{sec:literature_survey}\\par
\\noindent\\hspace*{3.0em}2.1.1 Preliminary Studies \\dotfill \\pageref{sec:preliminary_studies}\\par
\\noindent\\hspace*{3.0em}2.1.2 Review of Methodologies \\dotfill \\pageref{sec:review_methodologies}\\par
\\noindent\\hspace*{3.0em}2.1.3 Summary of Literature Survey \\dotfill \\pageref{sec:summary_lit_survey}\\par
\\noindent\\hspace*{1.5em}2.2 Hardware and System Environment Requirements \\dotfill \\pageref{sec:hardware_requirements}\\par
\\noindent\\hspace*{3.0em}2.2.1 Quadrotor Airframe and Dynamic Parameters \\dotfill \\pageref{sec:quadrotor_parameters}\\par
\\noindent\\hspace*{3.0em}2.2.2 Sensor Payload Specifications \\dotfill \\pageref{sec:sensor_payload}\\par
\\noindent\\hspace*{3.0em}2.2.3 Computational and Simulation Platform Requirements \\dotfill \\pageref{sec:platform_requirements}\\par
\\noindent\\hspace*{1.5em}2.3 Software Requirements Specification (SRS) \\dotfill \\pageref{sec:srs}\\par
\\noindent\\hspace*{3.0em}2.3.1 User Interfaces \\dotfill \\pageref{sec:user_interfaces}\\par
\\noindent\\hspace*{3.0em}2.3.2 Hardware Interfaces \\dotfill \\pageref{sec:hardware_interfaces}\\par
\\noindent\\hspace*{3.0em}2.3.3 Software Interfaces \\dotfill \\pageref{sec:software_interfaces}\\par
\\noindent\\hspace*{3.0em}2.3.4 Communication Interfaces \\dotfill \\pageref{sec:communication_interfaces}\\par
\\noindent\\hspace*{3.0em}2.3.5 Functional Requirements \\dotfill \\pageref{sec:functional_requirements}\\par
\\noindent\\hspace*{3.0em}2.3.6 Non-Functional Requirements \\dotfill \\pageref{sec:non_functional_requirements}\\par
\\noindent\\hspace*{1.5em}2.4 Cost Analysis \\dotfill \\pageref{sec:cost_analysis}\\par
\\noindent\\hspace*{3.0em}2.4.1 Simulation Software Environment Costs \\dotfill \\pageref{sec:software_costs}\\par
\\noindent\\hspace*{3.0em}2.4.2 Projected Physical Hardware Deployment BOM \\dotfill \\pageref{sec:hardware_bom}\\par
\\noindent\\hspace*{1.5em}2.5 Risk Analysis \\dotfill \\pageref{sec:risk_analysis}\\par
\\vspace{6pt}
\\noindent\\textbf{3 -- METHODOLOGY ADOPTED} \\dotfill \\textbf{\\pageref{chap:3}}\\par
\\noindent\\hspace*{1.5em}3.1 System Architecture Overview \\dotfill \\pageref{sec:system_architecture}\\par
\\noindent\\hspace*{1.5em}3.2 Perception and Local Occupancy Mapping \\dotfill \\pageref{sec:perception_mapping}\\par
\\noindent\\hspace*{3.0em}3.2.1 Depth Frame Projection to 2D Planar Range Scans \\dotfill \\pageref{sec:depth_projection}\\par
\\noindent\\hspace*{3.0em}3.2.2 Bresenham Raycasting and Occupancy Grid Integration \\dotfill \\pageref{sec:raycasting}\\par
\\noindent\\hspace*{3.0em}3.2.3 State Estimation Grounding \\dotfill \\pageref{sec:state_estimation_grounding}\\par
\\noindent\\hspace*{1.5em}3.3 Multi-UAV Map Fusion Pipeline \\dotfill \\pageref{sec:map_fusion}\\par
\\noindent\\hspace*{3.0em}3.3.1 Spatial Coordinate Alignment \\dotfill \\pageref{sec:coord_alignment}\\par
\\noindent\\hspace*{3.0em}3.3.2 Asymmetric Conservative Fusion Rule \\dotfill \\pageref{sec:fusion_rule}\\par
\\noindent\\hspace*{3.0em}3.3.3 Quantitative Swarm Exploration Metrics \\dotfill \\pageref{sec:exploration_metrics}\\par
\\noindent\\hspace*{1.5em}3.4 Distributed Frontier Extraction and Clustering \\dotfill \\pageref{sec:frontier_extraction}\\par
\\noindent\\hspace*{3.0em}3.4.1 Frontier Cell Identification \\dotfill \\pageref{sec:frontier_identification}\\par
\\noindent\\hspace*{3.0em}3.4.2 Connected-Component Clustering and Information Gain \\dotfill \\pageref{sec:frontier_clustering}\\par
\\noindent\\hspace*{1.5em}3.5 Cooperative Swarm Task Allocation (Algorithm 1) \\dotfill \\pageref{sec:task_allocation}\\par
\\noindent\\hspace*{3.0em}3.5.1 Mathematical Formulation of Frontier Utility \\dotfill \\pageref{sec:frontier_utility}\\par
\\noindent\\hspace*{3.0em}3.5.2 Teammate Sensing Discount Factor \\dotfill \\pageref{sec:sensing_discount}\\par
\\noindent\\hspace*{3.0em}3.5.3 Spatial Unknown-Space Partitioning \\dotfill \\pageref{sec:spatial_partitioning}\\par
\\noindent\\hspace*{3.0em}3.5.4 Dynamic Spatial Exclusion Reservation \\dotfill \\pageref{sec:exclusion_reservation}\\par
\\noindent\\hspace*{3.0em}3.5.5 Persistent Commitment and Proximity Arrival Release \\dotfill \\pageref{sec:commitment_release}\\par
\\noindent\\hspace*{1.5em}3.6 Trajectory Tracking and Velocity Deconfliction \\dotfill \\pageref{sec:trajectory_tracking}\\par
\\noindent\\hspace*{3.0em}3.6.1 Horizontal Proportional-Derivative Position Tracking \\dotfill \\pageref{sec:pd_tracking}\\par
\\noindent\\hspace*{3.0em}3.6.2 Active Yaw Steering Toward Exploration Tangent \\dotfill \\pageref{sec:yaw_steering}\\par
\\noindent\\hspace*{3.0em}3.6.3 Reactive Inter-Drone Separation Velocity \\dotfill \\pageref{sec:reactive_separation}\\par
\\vspace{6pt}
\\noindent\\textbf{4 -- DESIGN SPECIFICATIONS} \\dotfill \\textbf{\\pageref{chap:4}}\\par
\\noindent\\hspace*{1.5em}4.1 Simulation Environment and World Modeling \\dotfill \\pageref{sec:sim_environment}\\par
\\noindent\\hspace*{3.0em}4.1.1 Physical Arena Geometry \\dotfill \\pageref{sec:arena_geometry}\\par
\\noindent\\hspace*{3.0em}4.1.2 Internal Obstacle Distribution \\dotfill \\pageref{sec:obstacle_distribution}\\par
\\noindent\\hspace*{3.0em}4.1.3 Initial Swarm Deployment and Heading Divergence \\dotfill \\pageref{sec:spawn_divergence}\\par
\\noindent\\hspace*{1.5em}4.2 Software Architecture and ROS 2 Node Decomposition \\dotfill \\pageref{sec:software_architecture}\\par
\\noindent\\hspace*{3.0em}4.2.1 Node Specifications and Functional Roles \\dotfill \\pageref{sec:node_specs}\\par
\\noindent\\hspace*{1.5em}4.3 Communication Interface and Topic Specifications \\dotfill \\pageref{sec:comm_interfaces}\\par
\\noindent\\hspace*{1.5em}4.4 Algorithmic and Operational Parameter Specifications \\dotfill \\pageref{sec:swarm_parameters_sec}\\par
\\vspace{6pt}
\\noindent\\textbf{5 -- IMPLEMENTATION AND EXPERIMENTAL RESULTS} \\dotfill [TODO]\\par
\\noindent\\textbf{6 -- CONCLUSIONS AND FUTURE DIRECTIONS} \\dotfill [TODO]\\par
\\noindent\\textbf{7 -- PROJECT METRICS} \\dotfill [TODO]\\par
\\vspace{6pt}
\\noindent\\textbf{REFERENCES} \\dotfill \\textbf{\\pageref{sec:references}}\\par
\\noindent\\textbf{APPENDIX A: PLAGIARISM REPORT} \\dotfill [TODO]\\par
\\noindent\\textbf{APPENDIX B: SUSTAINABLE DEVELOPMENT GOALS (SDG) REPORT} \\dotfill [TODO]\\par
\\end{spacing}"""

    # Replace old TOC block
    start_toc = text.find('% ─── TABLE OF CONTENTS (Pages iv-vi) ────────────────────────────────────────')
    end_toc = text.find('\\clearpage\n\n% ─── LIST OF TABLES', start_toc)
    if start_toc != -1 and end_toc != -1:
        text = text[:start_toc] + dynamic_toc + '\n\n' + text[end_toc:]
        print("Replaced TOC with dynamic \\pageref TOC")
    else:
        print("WARNING: Could not find TOC bounds")

    # Dynamic LOT
    dynamic_lot = """% ─── LIST OF TABLES (Page iv) ───────────────────────────────────────────────
\\pghead{LIST OF TABLES}\\label{page:lot}
\\vspace{10pt}
\\begin{spacing}{1.2}
\\noindent\\begin{tabularx}{\\textwidth}{p{1.0in}Xp{0.8in}}
\\hline
\\textbf{Table No.} & \\textbf{Caption} & \\textbf{Page No.} \\\\ \\hline
Table 1.1 & System Assumptions and Operational Constraints & \\pageref{tab:assumptions_constraints} \\\\
Table 2.1 & Comparative Analysis of Exploration, SLAM, and Swarm Methodologies & \\pageref{tab:lit_survey_summary} \\\\
Table 2.2 & Physical and Dynamic Parameters of the Simulated Iris Quadrotor & \\pageref{tab:iris_parameters} \\\\
Table 2.3 & Sensor Payload Specifications and Operational Characteristics & \\pageref{tab:sensor_specifications} \\\\
Table 2.4 & ROS 2 -- Gazebo Harmonic Bridge Topic Specifications & \\pageref{tab:bridge_topics} \\\\
Table 2.5 & Software Platform Licensing Cost Analysis & \\pageref{tab:software_cost} \\\\
Table 2.6 & Estimated Bill of Materials (BOM) for Physical 3-UAV Hardware Swarm Deployment & \\pageref{tab:hardware_bom} \\\\
Table 2.7 & Operational Risk Assessment and Architectural Mitigation Matrix & \\pageref{tab:risk_matrix} \\\\
Table 4.1 & ROS 2 Middleware Topic Dictionary and Interface Specifications & \\pageref{tab:complete_topic_specs} \\\\
Table 4.2 & Algorithmic and Physical Parameter Specifications Governing Swarm Autonomy & \\pageref{tab:algorithmic_parameters} \\\\
\\hline
\\end{tabularx}
\\end{spacing}"""

    start_lot = text.find('% ─── LIST OF TABLES')
    end_lot = text.find('\\clearpage\n\n% ─── LIST OF FIGURES', start_lot)
    if start_lot != -1 and end_lot != -1:
        text = text[:start_lot] + dynamic_lot + '\n\n' + text[end_lot:]
        print("Replaced LOT with dynamic \\pageref LOT")

    # Dynamic LOF
    dynamic_lof = """% ─── LIST OF FIGURES (Page v) ───────────────────────────────────────────────
\\pghead{LIST OF FIGURES}\\label{page:lof}
\\vspace{10pt}
\\begin{spacing}{1.2}
\\noindent\\begin{tabularx}{\\textwidth}{p{1.0in}Xp{0.8in}}
\\hline
\\textbf{Figure No.} & \\textbf{Caption} & \\textbf{Page No.} \\\\ \\hline
Figure 1.1 & High-Level Operational Architecture of the 3-UAV Exploration Swarm & \\pageref{fig:high_level_arch} \\\\
Figure 3.1 & High-Level Operational Architecture and Inter-Layer Dataflow Pipeline & \\pageref{fig:system_architecture} \\\\
Figure 3.2 & Multi-Robot Map Fusion Pipeline and Asymmetric Conservative Fusion Logic & \\pageref{fig:map_fusion_pipeline} \\\\
Figure 3.3 & Flowchart of Algorithm 1: Greedy No-Overlap Frontier Assignment & \\pageref{fig:algorithm1_flowchart} \\\\
Figure 4.1 & Gazebo Harmonic Simulation Arena Layout (24.0 m $\\times$ 20.0 m) and Initial Swarm Deployment Poses & \\pageref{fig:arena_simulation_layout} \\\\
Figure 4.2 & Detailed ROS 2 Node Architecture and Inter-Node Topic Communication Graph & \\pageref{fig:ros2_node_topic_graph} \\\\
\\hline
\\end{tabularx}
\\end{spacing}"""

    start_lof = text.find('% ─── LIST OF FIGURES')
    end_lof = text.find('\\clearpage\n\n% ─── LIST OF ABBREVIATIONS', start_lof)
    if start_lof != -1 and end_lof != -1:
        text = text[:start_lof] + dynamic_lof + '\n\n' + text[end_lof:]
        print("Replaced LOF with dynamic \\pageref LOF")

    with open('report/capstone_report.tex', 'w', encoding='utf-8') as f:
        f.write(text)
    print("Updated capstone_report.tex with dynamic labels and TOC/LOT/LOF.")

if __name__ == '__main__':
    update_report_toc_and_labels()
