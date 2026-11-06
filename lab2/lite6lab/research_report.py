"""Academic report for the research redesign, retaining the validated Task 1 text."""
import json,re,shutil
import numpy as np
from .experiments import LAB,RESULTS,FINAL,save_json,load_final
from .reporting import TEMPLATE,frame_diagram,read

def esc(text):return str(text).replace('_',r'\_')
def figure(name,caption,width='.96'):
    return '\n'+r'\begin{figure}[H]\centering'+'\n'+r'\includegraphics[width='+width+r'\linewidth]{figures/'+name+'}\n'+r'\caption{'+caption+'}\n'+r'\end{figure}'+'\n'
def table(headers,rows):
    return (r'\begin{center}\small\begin{tabular}{'+'l'+'r'*(len(headers)-1)+r'}\toprule'+'\n'+
        ' & '.join(headers)+r'\\\midrule'+'\n'+'\n'.join(' & '.join(map(str,row))+r'\\' for row in rows)+
        '\n'+r'\bottomrule\end{tabular}\end{center}'+'\n')

def generate_research_report():
    physical=read(RESULTS/'hardware_session_20261105.json')
    motion=physical['motion_review'];ik=physical['controller_ik']
    s,plan=load_final();pm=read(FINAL/'plan_metrics.json');sm=read(FINAL/'simulation_metrics.json')
    k=read(RESULTS/'kinematics_metrics.json');comp=read(FINAL/'baseline_comparison.json');old,new=comp['previous'],comp['redesigned']
    candidates=read(RESULTS/'research/candidate_comparison.json');task=read(FINAL/'task4_simulation_only_analysis.json')
    audit=read(FINAL/'research_audit.json');dry=read(FINAL/'dry_run.json');chosen=next(r for r in candidates if r['parameters']['name']==s.name)
    testlog=LAB/'verification/readiness_tests.log'
    if not testlog.exists():testlog=RESULTS/'tests_research.log'
    raw=testlog.read_bytes() if testlog.exists() else b''
    log=raw.decode('utf-16' if raw[:2]==b'\xff\xfe' else 'utf-8',errors='replace')
    tests=re.search(r'Ran (\d+) tests',log);count=tests.group(1) if tests and re.search(r'\bOK\b',log) else 'PENDING'
    source=r'''\documentclass[10pt,a4paper]{article}
\usepackage[margin=22mm]{geometry}
\usepackage[T1]{fontenc}
\usepackage{lmodern,amsmath,amssymb,booktabs,graphicx,float,caption,tikz}
\usepackage[hidelinks]{hyperref}
\usepackage{microtype}
\title{Robotics Laboratory 2\\Research-Driven Whole-Arm Golf Swing with the Lite 6}
\author{Simulation and implementation report}
\date{5 November 2026}
\begin{document}\maketitle
\begin{abstract}
The independently validated Lite 6 forward kinematics is retained. A supplied
animated golf swing and phase image inform a new high backswing, continuous
reversal, low noncontact passage and elevated finish. Several distinct robot
posture families are compared under full-path kinematic, collision and dynamic
checks. Orientation is free during task design and fully specified afterwards;
no redundancy is assumed for a fixed six-dimensional pose. Model-based results
are distinguished from a logged physical mode-0 trial with the stock gripper
and no club. The trial completed, but stopped between intermediate targets.
Controller-level blending experiments remain planned; diagnostic controller IK
results do not establish calibrated physical accuracy.
\end{abstract}
'''
    # Reuse the complete validated frame/DH derivation, including all six matrices.
    task1=TEMPLATE[TEMPLATE.index(r'\section{Scope,'):TEMPLATE.index(r'\section{Task 2:')]
    for name,value in {'FRAMES':frame_diagram(),'FKPOS':f"{k['matched_position_m']['max']:.3g}",
        'FKROT':f"{k['matched_orientation_rad']['max']:.3g}",'JAC':f"{k['jacobian_absolute_max']:.3g}",
        'FD':f"{k['finite_difference_absolute_max']:.3g}",'NOMINAL':f"{1000*k['nominal_position_m']['max']:.4f}"}.items():
        task1=task1.replace('@@'+name+'@@',value)
    source+=task1+(LAB/'report/validation_strategy.tex').read_text(encoding='utf-8')+r'''
\section{Task 2: visual evidence and robot-specific task design}
\subsection{References actually inspected}
The user-supplied MP4 is 17.6472 s long. Native Windows decoding produced a
whole-clip contact sheet and 0.1 s samples of the first uninterrupted view.
The manually annotated events are address 0.1 s, takeaway 0.5 s, mid-backswing
0.9 s, top approximately 1.2--1.5 s, transition 1.6 s, descent 1.8 s, ball region
1.9 s, follow-through 2.2 s and finish 3.0 s. Uncertainty is approximately
$\pm0.1$ s. These are animation playback times, not measured human dynamics.
The conversation's three-row phase image confirms the low/high/low/high
progression from multiple views. Club length and human joint angles are not
transferred to the robot. The attributed excerpts remain in the local review
folder, not redistributed in this report.

The biomechanics review \cite{bourgain} supports explicit phase definitions and
cautions against a universal planar trajectory. GolfDB \cite{golfdb} motivates
event annotation without confusing events with a continuous 3D path. GolfPose
\cite{golfpose} explains why self-occlusion makes uncalibrated image-to-joint
mapping unreliable. Its dataset requires author authorization and was not
downloaded. The Camarano abstract \cite{camarano} supports the DH/IK/dynamics
workflow for a different six-axis golf mechanism; its full text was unavailable.
The TOPP-RA paper \cite{toppra} motivates separating geometry from timing, and
the Ruckig paper \cite{ruckig} motivates explicit derivative constraints.
Neither algorithm is claimed as implemented. CHOMP's institutional abstract
motivates whole-path collision checks; full-PDF requests timed out.
UpstreamDrift and Simple Golf Simulator READMEs were inspected for architecture
and plotting ideas; no third-party robot trajectories or code were copied.
Detailed access, attribution and decisions are in REFERENCE\_ANALYSIS.md.

\subsection{Six axes and whole-arm elevation}
The old circular task fixes all six pose coordinates and therefore leaves no
continuous posture null space. Its elbow joint moves only about 6.5 degrees;
the distal arm stays folded. We instead redesign the position and orientation
together. A bounded position-only solve finds a negative-wrist address posture
at the same TCP position and fixed ball location as the baseline. Robot-specific
high top and finish configurations define different spatial families. Orientation
freedom exists during this design, not during execution of the completed task.

The elbow origin (link3) can reach at most approximately
$0.2435+0.2002=0.4437$ m. The previous top already nearly achieves this geometric
ceiling. The substantial improvement must therefore occur in the forearm and
distal links. We report link4/link5/link6 origins and their mean height as well
as TCP height and elbow-joint excursion. Shoulder-origin height is fixed by the
base geometry, and is not presented as an adjustable visual objective.

\subsection{Explicit time functions for position and orientation}
Let $q_d(\tau)$ be the authored configuration-space curve, $\tau=t/\lambda$,
and $F_i$ the unchanged fixed-body transformations of the audited MJCF chain.
The complete task is
\[
 T_d(t)=T_{\rm base}\prod_{i=1}^{6}\left(F_iR_z(q_{d,i}(t/\lambda))\right)
             T_{F,\rm TCP},\quad
 p_d(t)=T_d(t)_{1:3,4},\quad R_d(t)=T_d(t)_{1:3,1:3}.
\]
This is a fully specified continuous six-dimensional Cartesian reference,
not an orientation-free execution command. It is an authored robot motion,
not a reconstructed human motion-capture trajectory.

Each phase polynomial is seventh degree. With local $u=(\tau-\tau_i)/\Delta_i$,
$q_{d,j}(u)=\sum_{k=0}^7 a_{jk}u^k$. Its eight coefficients are the unique solution
of the endpoint conditions
\[
 \frac{d^rq_{d,j}}{du^r}(0)=\Delta_i^r b_{i,j}^{(r)},\qquad
 \frac{d^rq_{d,j}}{du^r}(1)=\Delta_i^r b_{i+1,j}^{(r)},\quad r=0,1,2,3.
\]
The same position, velocity, acceleration and jerk values are shared across
phase boundaries, so the authored curve is $C^3$. Initial and final rests have
zero derivatives. The top has nonzero velocity in several joints and no
stationary interval. The passage position equals the address position but its
velocity is nonzero; follow-through continues to a different elevated finish.
All endpoint constants, timing and derivatives are stored in parameters.json.
'''
    source+=f"The selected family is \\texttt{{{esc(s.name)}}}, with time dilation $\\lambda={s.scale:.8f}$ and duration {s.duration:.4f} s.\n"
    source+=table(['Joint','Address (deg)','Top (deg)','Finish (deg)'],[[f'J{i+1}',f'{a:.4f}',f'{b:.4f}',f'{f:.4f}'] for i,(a,b,f) in enumerate(zip(s.address_deg,s.top_deg,s.finish_deg))])
    source+=table(['Event','Time (s)'],[[esc(label),f'{t:.4f}'] for t,label in s.phase_samples()])
    source+=table(['Joint','Top velocity (rad/s)','Top acceleration (rad/s$^2$)','Pass velocity (rad/s)'],
        [[f'J{i+1}',f'{v/s.scale:.7f}',f'{a/s.scale**2:.7f}',f'{p/s.scale:.7f}']
         for i,(v,a,p) in enumerate(zip(s.top_velocity,s.top_acceleration,s.passage_velocity))])
    source+='All other endpoint velocities and accelerations are zero, as are all endpoint jerk values. The phase named Transition is an observation inside the continuous top-to-passage polynomial, not an extra hold or polynomial boundary.\n'
    source+=r'''
Cartesian twist is $[\dot p;\omega]=J(q_d)\dot q_d$ and
$\ddot p=J_p\ddot q_d+\dot J_p\dot q_d$. The serial-chain $\dot J_p$ uses the
parent angular velocities and joint-origin velocities; it is independently
checked by central differences. The command plan is recovered with bounded,
continuity-aware full-pose IK, then represented by a clamped $C^2$ cubic spline
at intervals no greater than 20 ms. The sampled command spline is not claimed
to be $C^3$; its finite one-sided jerk is bounded and its fine-grid pose error
is checked. Since the desired pose was authored from a joint curve, recovering
that curve by IK is a consistency check, not independent physical validation.
Independent MuJoCo poses and dynamic tracking provide the separate numerical check.

\subsection{Timing, optimization and candidate selection}
Each spatial family is uniformly slowed by the largest factor required by
0.85 rad/s joint speed, 0.235 m/s TCP speed, 0.8 rad/s$^2$ reference acceleration
and 4 rad/s$^3$ reference jerk, followed by 1.5 percent additional dilation.
The geometry is invariant to this operation. Dense validation uses the larger
hard gates below. This is conservative scaling, not a time-optimal solution.
Backswing takes longer than downswing; both are much slower than a human swing.

A fourth family explicitly maximizes top/finish TCP height using bounded SLSQP
on shoulder/elbow coordinates, with radial reach at least 0.27 m and scaled
smallest singular value at least 0.16 at those endpoints. This is a local
endpoint optimization, not a proof of a global optimum or whole-path feasibility.
It must pass exactly the same full-path checks as the other candidates.
The experiment records feasibility and interpretable physical measures instead
of a weighted aesthetic score. A final candidate must also have sufficient
height, distal elevation, span, proximal contribution and speed contrast.
Among those with passage speed at least 0.17 m/s, maximize the lower of top and
finish TCP height. Thus an even higher but slow near-pass can lose to a more
coherent swing. Every serious candidate was simulated.
'''
    source+=table(['Candidate','Top (mm)','Finish (mm)','Span (mm)','Pass (m/s)','Dynamic'],
        [[esc(r['parameters']['name']),f"{1000*r['actual_visual']['top_tcp_height_m']:.1f}",f"{1000*r['actual_visual']['finish_tcp_height_m']:.1f}",
          f"{1000*r['actual_visual']['top_to_finish_span_m']:.1f}",f"{r['visual']['passage_speed_m_s']:.3f}",'pass' if r['simulation']['passed'] else 'fail'] for r in candidates])
    source+=figure('14_candidate_poses.png','Actual simulated top and finish of every candidate, identical camera and scale.')
    source+=figure('01_trajectory.png','Complete position and orientation task, with actual tracking and projected spatial path.')
    source+=figure('07_configurations.png','Nine chronological phases from actual simulated states. No independently animated geometry.')
    source+=figure('02_tcp_profiles.png','Time-varying TCP position, orientation and velocity. Time axes are not normalized.')
    source+=figure('03_joint_angles.png','All six reference and actual joint angles, nominal limits and detailed insets.')
    source+=figure('04_joint_rates.png','Reference/actual joint rates. Acceleration limits used here are declared engineering caps, not verified manufacturer ratings.')
    source+=r'''
\subsection{Full-path validation and modeling uncertainty}
All original gates remain: 5 degrees joint-limit reserve, 1 rad/s joint speed,
0.25 m/s TCP speed, scaled singular value at least 0.08, continuous IK,
2 micrometres/20 microradians interpolated pose residual, and no forbidden
contacts. All 65 audited full-geometry pairs remain active. Adjacent mechanical
assembly exclusions are unchanged. The new family adds an 8 mm nominal gap:
3 mm more than the original 5 mm gate. Reference acceleration/jerk caps are
1 rad/s$^2$/6 rad/s$^3$; actual instantaneous acceleration is limited to
3 rad/s$^2$. Modeled actuator force must stay below 80 percent of the MJCF
range. These additional conservative project constraints are not certified
manufacturer limits. No trustworthy physical jerk/torque calibration is claimed.
'''
    source+=table(['Measure','Final result','Gate'],[
        ['Reference samples',str(pm['sample_count']),r'$\Delta t\leq5$ ms'],
        ['Actual joint speed',f"{sm['max_joint_speed_rad_s']:.5f} rad/s",r'$\leq1$'],
        ['Actual TCP speed',f"{sm['max_tcp_speed_m_s']:.5f} m/s",r'$\leq0.25$'],
        ['Reference acceleration',f"{pm['max_joint_acceleration_rad_s2']:.5f} rad/s$^2$",r'$\leq1$'],
        ['Reference spline jerk',f"{pm['max_joint_jerk_rad_s3']:.5f} rad/s$^3$",r'$\leq6$'],
        ['Instantaneous actual acceleration',f"{sm['max_joint_acceleration_rad_s2']:.5f} rad/s$^2$",r'$\leq3$'],
        ['Modeled torque fraction',f"{sm['max_torque_fraction']:.5f}",r'$\leq0.8$'],
        ['Joint-limit reserve',f"{np.rad2deg(sm['minimum_joint_margin_rad']):.3f} deg",r'$\geq5$'],
        ['Scaled minimum singular value',f"{pm['minimum_scaled_singular_value']:.5f}",r'$\geq0.08$'],
        ['Minimum actual gap',f"{1000*sm['minimum_clearance_m']:.4f} mm",r'$\geq8$'],
        ['Ball / environment gap',f"{1000*sm['minimum_ball_clearance_m']:.2f} / {1000*sm['minimum_environment_clearance_m']:.2f} mm",r'$\geq8$'],
        ['Forbidden contacts',str(len(sm['forbidden_contacts'])),'0']])
    ua=audit['uncertainty']
    source+=f"An additional uncertainty sweep evaluates {ua['configuration_count']} configurations: all 64 corners of assumed $\\pm0.25$ degree joint offsets at {ua['time_count']} times. After subtracting 2 mm for an assumed 1 mm displacement of each contacting surface, the worst gap is {1000*ua['gap_after_assumed_surface_erosion_m']:.4f} mm. These assumptions are not measured calibration bounds. Interior offset extrema and continuous swept volumes remain uncertified. A separate 0.2 ms local refinement checks the closest-clearance interval.\n"
    source+=figure('06_safety_conditioning.png','Full-geometry distances, conditioning and contact counts. The old 5 mm line remains visible for comparison.')
    source+=figure('12_ball_environment_clearance.png','Separate ball and environmental surface distances.')
    source+=r'''
\subsection{Dynamic tracking and numerical reproducibility}
The stock MuJoCo position servo has proportional/derivative gains 2000/200.
Simulation-only compensation uses $u=q_r+0.1\dot q_r+q_{\rm bias}/2000$.
The physical model and collision geometry are unchanged. Physics, commands
and saved distances use 2 ms intervals, exactly as in the immediate baseline.
This simulator command rate is not a claim about Windows or SDK hardware timing.
Two fresh model instances reproduce every stored final array exactly.
'''
    source+=f"Maximum/RMS position errors are {1000*sm['position_error_m']['max']:.5f}/{1000*sm['position_error_m']['rms']:.5f} mm; orientation errors are {np.rad2deg(sm['orientation_error_rad']['max']):.5f}/{np.rad2deg(sm['orientation_error_rad']['rms']):.5f} degrees. The final joint speed is {sm['end_joint_speed_rad_s']:.3g} rad/s. No controller or physical measurement is inferred from these small residuals.\n"
    source+=figure('05_tracking.png','Actual TCP tracking and explicit simulation-only servo compensation.')
    source+=r'\subsection{Matched before/after evidence}'+'\n'
    comparison_fields=[('TCP top (mm)','top_tcp_height_m',1000),('TCP finish (mm)','finish_tcp_height_m',1000),
        ('Distal mean top (mm)','top_distal_mean_height_m',1000),('Distal mean finish (mm)','finish_distal_mean_height_m',1000),
        ('Backswing displacement (mm)','backswing_displacement_m',1000),('Follow-through displacement (mm)','followthrough_displacement_m',1000),
        ('Top--finish span (mm)','top_to_finish_span_m',1000),('Cartesian path length (m)','tcp_path_length_m',1),('Duration (s)','duration_s',1)]
    source+=table(['Measure','Previous','New'],[[label,f'{old[key]*factor:.3f}',f'{new[key]*factor:.3f}'] for label,key,factor in comparison_fields])
    source+=f"Elbow-joint excursion increases from {old['joint_excursion_deg'][2]:.2f} to {new['joint_excursion_deg'][2]:.2f} degrees. The new descent/back peak-speed ratio is {new['downswing_speed_ratio']:.3f}. The larger path takes longer under the same speed caps; no playback acceleration hides that tradeoff. Baseline and new animations use identical fixed cameras, coordinates, physical scale, ball position and real-time playback.\n"
    source+=figure('10_baseline_comparison.png','Quantitative matched comparison: height, joint participation, speed and clearance.')
    source+=figure('11_visual_comparison.png','Previous/new actual states at address, top, passage and finish; identical three-quarter camera.')
    source+=figure('15_side_comparison.png','The same phase comparison in an identical fixed side camera.')
    source+=figure('13_link_elevation.png','The distal links rise substantially; the elbow origin remains near its geometric ceiling.')
    source+=r'''
\section{Task 3: SDK implementation and physical execution}
The laboratory entry point is \texttt{robot\_lab.py}. Default commands are
disconnected. Mode-0 rehearsals use the built-in \texttt{set\_servo\_angle}
function with explicit joint speed and acceleration, no blending and one
outstanding target. They stop at waypoints and do not reproduce the reference
time law. Reference geometry, timing and saved simulations remain unchanged.
The legacy slow rehearsal consumes controller IK records. The separate
\texttt{swing-fast} profile instead uses a sparse sample of the frozen joint
reference, plans an approach from fresh measured joints to address, and then
executes the swing targets. It shares a 30-second software budget between
approach and swing; ideal timing estimates are distinguished from measured
controller timing. Neither the geometry between sparse targets nor the time
law is identical to the original continuous reference. Entry checks include
identity, active frames/payload, reduced settings, mode 0/state 2, start-pose
agreement, operator confirmations and a typed serial. No automatic home,
fault clearing or recovery is provided. A successful final target remains
settled and ready for a separately confirmed run; faults, timeout or Ctrl+C
request a software stop. This request is not an independent real-time stop.
The pinned SDK's automatic connection-time warning clear is suppressed by a
per-instance guard and regression-tested against its installed version-check
routine with a fake transport; warnings remain available for diagnosis.

The historical mode-1 resampling draft remains available as an offline
100 Hz schedule at 25 percent reference speed. Live timed streaming is disabled:
Windows timing, controller interpolation and independent stopping have not
been qualified. This follows the distinction between SDK position mode and
servo mode \cite{servo,sdk}. The 500 Hz simulation compensation is never
exported to the robot. Fault, timeout, connection-loss and interruption behavior
is exercised with mocks; the completed trial does not validate every failure
case or measure physical emergency-stop performance.
'''
    source+=f"The updated disconnected command report is stored in dry\\_run.json for the complete {s.duration:.4f} s reference (four times longer at the default speed fraction). Socket guards cover dry-run, execute without flags, and controller-IK acquisition without flags.\n"
    source+=r'\section{Task 4: independent reconstruction and controller diagnostics}'+'\n'
    source+=f"The pose request set contains {task['requested_count']} samples, including phase events and worst conditioning/clearance times. Each target includes position and orientation. Saved demonstration records are explicitly SIMULATION\\_ONLY. Their independent nominal-DH reconstruction has maximum mismatch {1000*task['position_error_m']['max']:.5f} mm and {np.rad2deg(task['orientation_error_rad']['max']):.6f} degrees. These simulation results remain separate from the controller diagnostics below.\n"
    source+=figure('08_task4_simulation_only.png','Independent nominal-DH reconstruction of simulated IK records, not controller results.')
    source+=r'''
Controller acquisition calls \texttt{get\_inverse\_kinematics} without enabling
or motion. Raw return codes, failed requests, timestamps, stationary readback
and calibration metadata are retained. Analysis exports JSON, CSV and error
plots, including unsuccessful-request counts. Numerical round-off, nominal
model calibration, joint offsets and TCP/base definitions must be distinguished
before interpreting residuals as built-in IK accuracy.

'''
    source+=r'\subsection{Measured laboratory evidence: 5 November 2026}'+'\n'
    source+=table(['Evidence','Recorded result'],[
        ['Firmware / SDK',f"{physical['firmware']} / {physical['sdk_version']}"],
        ['Approach plus swing',f"{motion['measured_total_s']:.3f} s"],
        ['Automatic approach',f"{motion['measured_approach_s']:.3f} s"],
        ['Swing after approach',f"{motion['measured_swing_s']:.3f} s"],
        ['Swing segments / intermediate settled targets',f"{motion['swing_segment_count']} / {motion['intermediate_settled_swing_targets']}"],
        ['Controller-reported reduced joint / TCP caps',r'37 deg/s / 0.250 m/s'],
        ['Logged feedback samples',str(physical['feedback_count'])],
        ['Error / warning codes in logged feedback','0 / 0'],
        ['Read-only controller IK successes / requests',f"{ik['successes']} / {ik['requests']}"],
        ['Studio blending / physical blending trials','Not performed / not performed']])
    source+=f"The selected completed execution contains {physical['commanded_segment_count']} commanded joint moves including the approach. Its source is \\texttt{{{esc(physical['motion_log']['file'])}}}; SHA-256: \\path{{{physical['motion_log']['sha256']}}}. The recorded feedback establishes completion and intermediate settling, not independent metrology of TCP tracking. The supplied physical-trial video is {physical['video']['duration_s']:.2f} s long and is distinct from the animated design reference discussed in Task 2.\n"
    source+=figure('16_physical_fluidity.png','Logged physical joint positions and finite-difference rates versus the original continuous offline reference. Vertical lines mark intermediate settled targets; grey denotes the approach. Reference and hardware time laws differ. Four duplicate host-clock timestamps are omitted from differentiation; the raw log is unchanged. Velocity estimates contain sampling noise and are not calibrated speed-limit verification.')
    source+=f"The separate read-only IK diagnostic reports {ik['successes']} successful return codes from {ik['requests']} requests. Nominal reconstruction maxima are {ik['max_nominal_reconstruction_position_error_mm']:.4f} mm and {ik['max_nominal_reconstruction_orientation_error_deg']:.4f} degrees; {ik['branch_jump_count']} adjacent raw solutions were flagged for branch jumps by that diagnostic. Raw solutions were not silently accepted as a continuous motion plan. These residuals use a nominal tool definition, not a measured calibration, and do not establish physical IK accuracy.\n"
    source+=r'''The machine-readable evidence summary is
\texttt{results/hardware\_session\_20261105.json}; it records source hashes,
timing events, diagnostic provenance and the distinction between completed
and pending experiments. Raw logs and video remain in local storage; the
tracked summary does not replace them for independent replay. No Studio or
physical blending result is reported as completed.

\subsection{Physical measurements pending}
Calibrated TCP tracking accuracy, physical clearance, identified dynamics,
acceleration/jerk metrology and emergency-stop performance remain unverified.
The planned Studio comparison and subsequent reviewed physical blending test
must supply their own evidence, as specified in Section~\ref{sec:validation-strategy}.
'''
    source+=r'\section{Reproduction, preservation and limitations}'+'\n'
    source+=f"The publication regression suite records {count} passing tests. Original FK, pinned model assets and frozen numerical evidence are retained. Historical comparison inputs retain their original SHA-256 hashes; full earlier snapshots remain in Git history.\n"
    source+=r'''
Reproduce using the existing environment and run\_lab.py: search, simulate,
figures --animation, report, dry-run and preservation. The complete numerical
pipeline is all --animation. Run unittest discovery and verify\_outputs.py
after generating final artifacts. Source and package hashes accompany results.

Simulation success does not qualify a physical setup. Collision checks are
sampled, uncertainty bounds are assumptions, inertial/servo properties are not
identified hardware dynamics, and absolute physical acceleration/jerk limits
remain unverified. The measured trial is explicitly separated from simulation
and does not qualify modified controller trajectories.
No local TeX engine was available; figure paths and source structure are checked
but local PDF compilation is not claimed.
'''
    bibliography=TEMPLATE[TEMPLATE.index(r'\begin{thebibliography}'):TEMPLATE.index(r'\end{thebibliography}')]
    bibliography=bibliography.replace('{thebibliography}{9}','{thebibliography}{99}')
    source+=bibliography+r'''
\bibitem{bourgain} Bourgain et al. (2022), Golf Swing Biomechanics.
\url{https://pmc.ncbi.nlm.nih.gov/articles/PMC9227529/}.
\bibitem{golfdb} McNally et al. (2019), GolfDB.
\url{https://arxiv.org/pdf/1903.06528}.
\bibitem{golfpose} Lee et al., GolfPose, ICPR 2024.
\url{https://minghanlee.github.io/papers/ICPR_2024_GolfPose.pdf}.
\bibitem{camarano} Camarano et al. (2015), Kinematic and Dynamic Modeling of
Robot Manipulator for Golf Swing Training System. Abstract inspected.
\url{https://stars.library.ucf.edu/scopus2015/1935/}.
\bibitem{toppra} Pham and Pham, A New Approach to Time-Optimal Path
Parameterization based on Reachability Analysis.
\url{https://arxiv.org/pdf/1707.07239}.
\bibitem{ruckig} Berscheid and Kroeger (2021), Jerk-limited Real-time
Trajectory Generation with Arbitrary Target States.
\url{https://www.roboticsproceedings.org/rss17/p015.pdf}.
\bibitem{studio-live} UFACTORY Studio Manual, Live Control, Real and Simulation.
\url{https://docs.ufactory.cc/user_manual/ufactoryStudio/4.live_control.html}.
\bibitem{studio-motion} UFACTORY Studio Manual, Motion Characteristics.
\url{https://docs.ufactory.cc/user_manual/ufactoryStudio/9.motion_characteristics.html}.
\bibitem{studio-docker} UFACTORY, How to install UFACTORY Studio in Docker.
\url{https://docs.supportarticle.ufactory.cc/support_articles/software/how-to-install-ufactory-studio-in-docker.html}.
\end{thebibliography}\end{document}
'''
    if '@@' in source:raise ValueError('Unexpanded research report fields')
    (LAB/'report/main.tex').write_text(source,encoding='utf-8')
    figures=re.findall(r'\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}',source)
    missing=[f for f in figures if not (LAB/'report'/f).exists()]
    stack=[];balanced=True
    for mode,name in re.findall(r'\\(begin|end)\{([^}]+)\}',source):
        if mode=='begin':stack.append(name)
        elif not stack or stack.pop()!=name:balanced=False
    checks={'source':'report/main.tex','figure_count':len(figures),'missing_figures':missing,
        'environments_balanced':balanced and not stack,'unexpanded_fields':False,'test_count':count,
        'latex_engine':shutil.which('pdflatex') or shutil.which('tectonic'),'compiled':False,
        'limitation':'No local typesetting engine; static checks are not PDF compilation.'}
    save_json(RESULTS/'report_checks.json',checks)
    if missing or not checks['environments_balanced'] or count=='PENDING':raise ValueError(checks)
    print('Research report generated from measured evidence; static checks passed.',flush=True)
