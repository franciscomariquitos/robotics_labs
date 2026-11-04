"""Generate the self-contained report from saved numerical evidence."""
from pathlib import Path
import json,re,shutil
import numpy as np
from .experiments import LAB,RESULTS,FINAL,save_json
from .kinematics import Kinematics

def read(path):return json.loads(Path(path).read_text(encoding="utf-8-sig"))

def frame_diagram():
    """Original nominal-DH origins and orientation insets, at q=0."""
    state=Kinematics("nominal").state(np.zeros(6))
    project=lambda p:np.array([p[0]-.45*p[1],p[2]-.30*p[1]])
    lines=[r"\begin{tikzpicture}[>=stealth]",
           r"\node[anchor=west] at (-1,5.5) {Nominal origins at $q=0$};"]
    pts=[project(p)*10 for p in state.frames[:,:3,3]]
    for a,b in zip(pts[:-1],pts[1:]):
        lines.append(r"\draw[very thick,gray] (%.4f,%.4f)--(%.4f,%.4f);" % (*a,*b))
    offsets=[(-.7,-.2),(-.9,.2),(-.9,.3),(.7,.2),(.7,0),(.7,0),(.7,-.15)]
    for i,(pt,off) in enumerate(zip(pts,offsets)):
        if i==5:continue
        label=r"$O_4=O_5$" if i==4 else "$O_%d$"%i
        lines.append(r"\fill (%.4f,%.4f) circle (1.7pt);" % tuple(pt))
        lines.append(r"\draw (%.4f,%.4f)--(%.4f,%.4f) node[anchor=west] {%s};"%(*pt,*(pt+off),label))
    lines.append(r"\node[anchor=west,align=left] at (-1,-.8) {Actual origins;\\$O_4$ and $O_5$ coincide.};")
    lines.append(r"\node[anchor=west] at (3.3,5.5) {Frame orientations (translated insets)};")
    for i,T in enumerate(state.frames):
        x=3.8+(i%4)*1.7;y=4.3-(i//4)*2.1
        for j,color in enumerate(["red","green!55!black","blue"]):
            end=project(T[:3,j])*.65
            lines.append(r"\draw[->,thick,%s] (%.4f,%.4f)--(%.4f,%.4f) node[font=\scriptsize] {$%s_%d$};"%
                         (color,x,y,x+end[0],y+end[1],"xyz"[j],i))
        lines.append(r"\node at (%.4f,%.4f) {$\mathcal F_%d$};"%(x,y-.9,i))
    return "\n".join(lines+[r"\end{tikzpicture}"])

def generate_report():
    if read(FINAL/'parameters.json').get('kind')=='research_swing_v3':
        from .research_report import generate_research_report
        return generate_research_report()
    s=read(FINAL/"parameters.json");p=read(FINAL/"plan_metrics.json");m=read(FINAL/"simulation_metrics.json")
    k=read(RESULTS/"kinematics_metrics.json");task=read(FINAL/"task4_simulation_only_analysis.json")
    comp=read(FINAL/"baseline_comparison.json");rows=read(RESULTS/"redesign"/"candidate_comparison.json")
    hold=read(RESULTS/"redesign"/"sample_hold_100hz"/"simulation_metrics.json")
    raw=read(FINAL/"stock_servo_baseline_metrics.json")
    chosen=next(r for r in rows if r["parameters"]["name"]==s["name"])
    v=chosen["visual"];quality=v["quality"]
    # The mathematical exposition names the selected constants explicitly.
    if s["name"]!="diagonal_balanced":raise ValueError("Update the report's explicit parameter derivation for this new selection")
    log=(RESULTS/"tests_redesign.log").read_bytes()
    tests=log.decode("utf-16" if log[:2]==b"\xff\xfe" else "utf-8",errors="replace")
    count=re.search(r"Ran (\d+) tests",tests)
    values={"TESTS":count.group(1) if count else "see test log","FRAMES":frame_diagram()}
    values.update(FKPOS=f"{k['matched_position_m']['max']:.3g}",FKROT=f"{k['matched_orientation_rad']['max']:.3g}",
        NOMINAL=f"{1000*k['nominal_position_m']['max']:.4f}",JAC=f"{k['jacobian_absolute_max']:.3g}",
        FD=f"{k['finite_difference_absolute_max']:.3g}",RESID=f"{p['position_residual_m']['max']:.3g}",
        SIGMA=f"{p['minimum_scaled_singular_value']:.4f}",COND=f"{p['maximum_scaled_condition']:.3f}",
        MARGIN=f"{np.rad2deg(m['minimum_joint_margin_rad']):.2f}",QV=f"{m['max_joint_speed_rad_s']:.4f}",
        PV=f"{m['max_tcp_speed_m_s']:.4f}",REFACC=f"{p['max_joint_acceleration_rad_s2']:.4f}",
        SIMACC=f"{m['finite_difference_acceleration_max_rad_s2']:.4f}",INSTANTACC=f"{m['max_joint_acceleration_rad_s2']:.3f}",
        PE=f"{1000*m['position_error_m']['max']:.4f}",PRMS=f"{1000*m['position_error_m']['rms']:.4f}",
        OE=f"{np.rad2deg(m['orientation_error_rad']['max']):.4f}",ORMS=f"{np.rad2deg(m['orientation_error_rad']['rms']):.4f}",
        CLEAR=f"{1000*m['minimum_clearance_m']:.4f}",BALL=f"{1000*m['minimum_ball_clearance_m']:.3f}",
        ENV=f"{1000*m['minimum_environment_clearance_m']:.3f}",HOLDERR=f"{1000*hold['position_error_m']['max']:.4f}",
        RAWERR=f"{1000*raw['position_error_m']['max']:.2f}",HOLDACC=f"{hold['max_joint_acceleration_rad_s2']:.2f}",
        BACK=f"{1000*v['backswing_rise_m']:.1f}",SPAN=f"{1000*v['top_to_finish_span_m']:.1f}",
        OLDBACK=f"{1000*comp['previous']['backswing_rise_m']:.1f}",
        OLDSPAN=f"{1000*comp['previous']['top_to_followthrough_span_m']:.1f}",
        SAMPLES=str(task['requested_count']),TASKPOS=f"{1000*task['position_error_m']['max']:.4f}",
        TASKROT=f"{np.rad2deg(task['orientation_error_rad']['max']):.6f}",
        QRATIO=f"{quality['wrist_to_arm_travel_ratio']:.3f}",VERROR=f"{m['velocity_tracking_max_rad_s']:.6f}")
    table=[]
    for r in rows:
        name=r["parameters"]["name"].replace("_",r"\_")
        if "planning" not in r:table.append(name+r" & -- & -- & -- & infeasible branch \\");continue
        pm=r["planning"];vm=r["visual"]
        status="eligible" if "score" in r else "wrist posture" if "wrapped_wrist_posture" in vm["design_failures"] else "speed contrast"
        table.append(f"{name} & {1000*vm['backswing_rise_m']:.0f} & {1000*vm['top_to_finish_span_m']:.0f} & {pm['max_joint_speed_rad_s']:.3f} & {status} "+r"\\")
    values["CANDIDATES"]="\n".join(table)
    values["JOINTS"]="\n".join(f"{i+1} & {comp['previous']['joint_excursion_deg'][i]:.1f} & {quality['joint_excursion_deg'][i]:.1f} "+r"\\" for i in range(6))
    source=TEMPLATE
    for name,value in values.items():source=source.replace("@@"+name+"@@",value)
    if re.search(r"@@[A-Z]+@@",source):raise ValueError("Unexpanded report field")
    path=LAB/"report"/"main.tex";path.write_text(source,encoding="utf-8")
    figures=re.findall(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}",source)
    missing=[f for f in figures if not (path.parent/f).is_file()]
    stack=[];balanced=True
    for action,name in re.findall(r"\\(begin|end)\{([^}]+)\}",source):
        if action=="begin":stack.append(name)
        elif not stack or stack.pop()!=name:balanced=False
    check={"source":"report/main.tex","figure_count":len(figures),"missing_figures":missing,
           "environments_balanced":balanced and not stack,"unexpanded_fields":False,
           "latex_engine":shutil.which("pdflatex") or shutil.which("tectonic"),"compiled":False,
           "limitation":"No local TeX engine; static checks do not replace typesetting compilation."}
    save_json(RESULTS/"report_checks.json",check)
    if missing or not check["environments_balanced"]:raise ValueError(check)
    print("Generated report/main.tex; all figure paths exist; no local typesetting compilation.",flush=True)

TEMPLATE=r"""\documentclass[10pt,a4paper]{article}
\usepackage[margin=22mm]{geometry}
\usepackage[T1]{fontenc}
\usepackage{lmodern,amsmath,amssymb,booktabs,graphicx,float,caption,tikz}
\usepackage[hidelinks]{hyperref}
\usepackage{microtype}
\title{Robotics Laboratory 2\\Lite 6 Kinematics and a Coordinated Bare-Arm Swing}
\author{Simulation and implementation report}
\date{1 November 2026}
\begin{document}
\maketitle
\begin{abstract}
An independent forward-kinematics implementation is verified against a pinned
MuJoCo Lite 6 model. A new gripper position-and-orientation trajectory uses an
inclined plane, asymmetric timing and complete joint-branch selection. Fourteen
deterministic concepts are compared. The selected arm-only swing has a substantial
backswing, an accelerating descent, noncontact ball passage and an elevated finish.
All motion measurements are simulated. Task 3 provides a guarded SDK adapter and
dry-run output. Task 4 provides full-trajectory requests and a tested analysis
pipeline; genuine controller inverse-kinematics data remain pending.
No physical robot was connected or moved.
\end{abstract}

\section{Scope, model and conventions}
Only the six-revolute-joint arm and its stock narrow gripper are present: no club,
shaft, clubhead or extra attachment. Lab 1 was read without execution or changes.
Its phases \texttt{ESTABILIZAR, SUBIR, DESCER, ACOMPANHAR, FINALIZAR, CONCLUIDO}
motivate the preparation, rising backswing, accelerated descent, continued exit
arc and stable finish. Its human posture controller and impact speed are not reused.

We use column vectors, right-handed frames and SI units. $T_{AB}$ maps coordinates
in frame $B$ to frame $A$:
\[
 T_{W,\mathrm{TCP}}=T_{WB}T_{BF}(q)T_{F,\mathrm{TCP}}.
\]
World and robot base coincide in simulation. The stock gripper TCP has
$T_{F,\mathrm{TCP}}=\operatorname{Trans}(0,0,0.0811)$ m; this is a point on the
existing gripper, not an additional implement. The BSD-licensed Menagerie model
\cite{model} is pinned to revision
\texttt{b0655057a9df2abe39ea7fc989914ba6f248301c}.
Original files and the 31-entry integrity manifest remain unchanged.

\section{Task 1: direct and differential kinematics}
\subsection{Frame assignment and standard DH derivation}
Use the manufacturer's \emph{standard} DH table \cite{dh}. Joint $i$ rotates
positively about $z_{i-1}$. $x_i$ is the table's common-normal direction;
$y_i=z_i\times x_i$. Frame 6 is the flange. Zero offsets precede the transforms:
\[
 A_i=R_z(q_i+\delta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i),
 \qquad T_{BF}=A_1A_2A_3A_4A_5A_6.
\]
\begin{center}
\begin{tabular}{rrrrr}\toprule
$i$&$\delta_i$ (deg)&$d_i$ (mm)&$a_i$ (mm)&$\alpha_i$ (deg)\\\midrule
1&0&243.3&0&-90\\
2&-90&0&200&180\\
3&-90&0&87&90\\
4&0&227.6&0&90\\
5&0&0&0&-90\\
6&0&61.5&0&0\\\bottomrule
\end{tabular}
\end{center}
For $c_i=\cos q_i$, $s_i=\sin q_i$, the six explicit matrices are
\[
A_1=\begin{bmatrix}c_1&0&-s_1&0\\s_1&0&c_1&0\\0&-1&0&d_1\\0&0&0&1\end{bmatrix},
\quad
A_2=\begin{bmatrix}s_2&-c_2&0&a_2s_2\\-c_2&-s_2&0&-a_2c_2\\0&0&-1&0\\0&0&0&1\end{bmatrix},
\]
\[
A_3=\begin{bmatrix}s_3&0&-c_3&a_3s_3\\-c_3&0&-s_3&-a_3c_3\\0&1&0&0\\0&0&0&1\end{bmatrix},
\quad
A_4=\begin{bmatrix}c_4&0&s_4&0\\s_4&0&-c_4&0\\0&1&0&d_4\\0&0&0&1\end{bmatrix},
\]
\[
A_5=\begin{bmatrix}c_5&0&-s_5&0\\s_5&0&c_5&0\\0&-1&0&0\\0&0&0&1\end{bmatrix},
\quad
A_6=\begin{bmatrix}c_6&-s_6&0&0\\s_6&c_6&0&0\\0&0&1&d_6\\0&0&0&1\end{bmatrix}.
\]
Code converts lengths to metres. Expressing axes in the base frame gives
\[
 R_{BF}=\prod_{i=1}^6R_{i-1,i},\qquad
 p_{BF}=d_1z_0+a_2x_2+a_3x_3+d_4z_3+d_6z_5.
\]
At $q=0$, $p_{BF}=[87,0,154.2]^T$ mm and
$R_{BF}=\operatorname{diag}(1,-1,-1)$. Joint 6 changes orientation but not flange
position. The chosen axial gripper TCP also has this property.
\begin{figure}[H]\centering
\resizebox{\linewidth}{!}{@@FRAMES@@}
\caption{Original diagram computed from the nominal DH chain. Left: physical
origins at zero configuration. Right: orientation triads translated into separate
insets for readability; inset displacements are not physical offsets.}
\end{figure}

\subsection{Nominal model versus pinned simulator geometry}
The DH implementation is independent of MuJoCo. A second independent NumPy chain
reads fixed MJCF body transforms and evaluates
$T=T_\mathrm{base}\prod_i(F_iR_z(q_i))$, without simulator pose calls. Scalar-first
XML quaternions are normalized explicitly. This chain uses the pinned model's
slightly different lengths (243.5, 200.2, 227.61 and 62.5 mm) and rounded rotations.
DH link frames and MJCF body frames differ; their internal labels are not compared
as if they described identical frames. No fitted alignment hides model mismatch.

The geometric Jacobian, ordered as $[\dot p;\omega]$, has columns
\[
 J_i=\begin{bmatrix}z_{i-1}\times(p_\mathrm{TCP}-o_{i-1})\\z_{i-1}\end{bmatrix}.
\]
Orientation error is $\log(R_dR_a^T)^\vee$ in the base frame. Central differences
use the same convention with steps $10^{-5},10^{-6},10^{-7}$ rad.
Conditioning uses the dimensionless scaled Jacobian
$\bar J=\operatorname{diag}(4,4,4,1,1,1)J$, with characteristic length 0.25 m.

The deterministic audit (seed 20261101) covers 516 configurations and 1,032
flange/TCP pose comparisons. Maximum matched-chain position and orientation
residuals are \texttt{@@FKPOS@@} m and \texttt{@@FKROT@@} rad. The maximum
analytic/MuJoCo Jacobian discrepancy is \texttt{@@JAC@@}; the central-difference
maximum is \texttt{@@FD@@}. Nominal DH versus MJCF position mismatch reaches
@@NOMINAL@@ mm. Agreement between equivalent numerical models is not physical
calibration accuracy.
\begin{figure}[H]\centering
\includegraphics[width=.94\linewidth]{figures/09_kinematics.png}
\caption{Nominal-model discrepancy is separated from implementation error.}
\end{figure}

\section{Task 2: redesigned position and orientation}
\subsection{Inclined plane and coherent gripper orientation}
For the selected \texttt{diagonal\_balanced} concept, let azimuth $\alpha=0.20$
rad, inclination $\beta=0.65$ rad, and define
\[
 e_r=[\cos\alpha,\sin\alpha,0]^T,\quad
 u=[-\sin\alpha,\cos\alpha,0]^T,\quad
 v=-\sin\beta\,e_r+\cos\beta\,e_z,\quad n=u\times v.
\]
The address point is $p_0=0.30e_r+0.15e_z$ m, with radius $r=0.21$ m.
The fixed ball centre is $p_b=p_0-0.055e_z$ m, approximately
$[0.29402,0.05960,0.09500]^T$ m; its radius is 21.35 mm. It is a declared
fixed virtual reference above the table. No impact is intended.
\[
 \boxed{p(t)=p_0+r\sin\theta(t)\,u+r[1-\cos\theta(t)]\,v}
\]
With $R_0=[e_r,-u,-e_z]$, $g=0.30$, $\phi_0=0.15$, $\kappa=0.06$,
\[
 \boxed{R(t)=\exp(g\theta(t)[n]_\times)R_0
                R_z(\phi_0+\kappa\theta(t))\in SO(3).}
\]
The gripper tilts with arc progress and has a modest finger-axis roll. Attenuating
the gripper's arc rotation avoids assigning the whole gesture to the wrist.
These products are well-defined at zero speed. For $w=\dot\theta$, $a=\ddot\theta$,
\[
 \dot p=rw(\cos\theta\,u+\sin\theta\,v),
\]
\[
 \ddot p=r\{a(\cos\theta\,u+\sin\theta\,v)+
             w^2(-\sin\theta\,u+\cos\theta\,v)\},\quad
 \omega=gw\,n+\kappa w\,\exp(g\theta[n]_\times)R_0e_z .
\]
\begin{figure}[H]\centering
\includegraphics[width=\linewidth]{figures/01_trajectory.png}
\caption{3D trajectory and swing-plane projection. Arrows indicate gripper $+Z$,
not an attached implement.}
\end{figure}

\subsection{Asymmetric $C^2$ timing}
For each phase, put $u_t=(t-t_a)/T$, $T=t_b-t_a$, $D=\theta_b-\theta_a$,
$v_a=T\dot\theta_a$, $v_b=T\dot\theta_b$. Use the explicit quintic
\[
 \theta(t)=\theta_a+v_au_t+(10D-6v_a-4v_b)u_t^3+
 (-15D+8v_a+7v_b)u_t^4+(6D-3v_a-3v_b)u_t^5 .
\]
All endpoint angular accelerations are zero. Matching positions and velocities
below makes $\theta,p,R$ and their first two derivatives continuous:
\begin{center}\small
\begin{tabular}{lrrrrr}\toprule
Phase&Time (s)&$\theta_a$&$\theta_b$&$\dot\theta_a$&$\dot\theta_b$\\\midrule
Address&0--0.60&0&0&0&0\\
Backswing&0.60--4.80&0&-1.65&0&0\\
Top transition&4.80--4.96&-1.65&-1.65&0&0\\
Downswing&4.96--7.56&-1.65&0&0&1.10\\
Follow-through&7.56--10.56&0&1.80&1.10&0\\
Stable finish&10.56--11.36&1.80&1.80&0&0\\\bottomrule
\end{tabular}
\end{center}
Angles are in rad and rates in rad/s. The short stationary top transition is
followed by continuous acceleration toward the ball. Passage has nonzero speed;
there is no stop at an impact waypoint. Peak downswing speed is 1.493 times peak
backswing speed. Follow-through decelerates to an elevated pose held for 0.8 s.
The robot does not return to address.
\begin{figure}[H]\centering
\includegraphics[width=.94\linewidth]{figures/02_tcp_profiles.png}
\caption{Position, relative orientation and analytic velocities with phase boundaries.}
\end{figure}

\subsection{Complete-arm IK and candidate comparison}
Bounded least-squares IK \cite{scipy} starts from six deterministic seeds with
5-degree joint margins. Duplicate roots and equivalent initial revolutions are
removed. The primary residual is
$[4(p_d-p(q));\log(R_dR(q)^T)^\vee]$.
A Jacobian predictor and bounded damped corrector track each branch, with
correction steps limited to 0.2 rad and backtracking. Vanishing posture
regularization assists correction; exact-pose projection restores the primary
task. Individual joints from distinct branches are never blended.

Six joints constrained by a full six-dimensional pose generally have no redundant
null space. Secondary objectives therefore rank complete exact-pose branches
and candidate geometries; they do not imply free posture motion at fixed pose.
Using temporal means, the secondary cost is
\[
 C=0.15C_c+0.12C_p+0.15\langle\|\dot q\|^2\rangle+
 0.08\langle\|\ddot q\|^2\rangle+0.08L_w+0.4L_e.
\]
$C_c$ is mean squared displacement from range centres, normalized by half ranges.
$C_p$ is mean weighted squared displacement from $[0,5,85,0,55,0]$ deg, with
weights $[0.2,0.4,0.8,1,0.6,1]$. This engineering preference discourages wrist
wrapping and extreme elbow folding; it does not impose a human pose.
$L_w$ is wrist travel; $L_e$ is excess travel beyond the two net legs
(address--top and top--finish), penalizing unnecessary reversals.

Fourteen deterministic concepts vary plane, position, orientation, amplitude and
timing; four refine the feasible inclined family. This is a finite bounded search,
not a global-optimality claim. Final design gates require at least 120 mm backswing
rise, 140 mm finish rise, 320 mm extreme-to-extreme span, 1.4 peak-speed contrast,
50 degrees excursion in a proximal joint, wrist/proximal travel ratio below 2,
no wrist wrapping beyond 150 degrees and single-joint excursion below 170 degrees.
These are explicit visual proxies, not manufacturer specifications. Both fixed
camera phase sequences are also inspected.

Only candidates passing every planning, dynamics and design gate receive
\[
 C+0.3(0.2/\sigma_{\min})^2+
 0.15(e_{p,\max}/0.003)^2+0.25(0.006/d_{\min})^2.
\]
Weights document the compromise between posture, smoothness, conditioning,
tracking and clearance. Rejected branches cannot win by a low secondary score.
\begin{center}\small
\begin{tabular}{lrrrl}\toprule
Concept&Rise (mm)&Span (mm)&Max $\dot q$ (rad/s)&Final status\\\midrule
@@CANDIDATES@@
\bottomrule\end{tabular}
\end{center}
Detailed failure reasons remain in the candidate JSON. The winning branch's
wrist/proximal travel ratio is @@QRATIO@@. Its samples define a clamped $C^2$
cubic joint spline. Maximum interpolated position residual is
\texttt{@@RESID@@} m on the fine verification grid.

\subsection{Limits, collision policy and time-parametrized validation}
Manufacturer nominal speeds are $\pi$ rad/s per joint and 0.5 m/s at the TCP
\cite{spec}. Project caps are 1 rad/s and 0.25 m/s. Joint ranges in degrees are
$[-360,360]$, $[-150,150]$, $[-3.5,300]$, $[-360,360]$, $[-124,124]$,
$[-360,360]$, with a 5-degree margin. Full-pose IK, rather than a reach-radius
check alone, establishes reachability. The scaled singular-value floor is 0.08.

The assumed scene has a 1.3 m square table with top at $z=0$, floor at $z=-0.7$ m
and the fixed ball. All stock collision meshes and finger geometry are retained.
Sixty-five forbidden pairs are audited, including pairs normally filtered by
the simulator. Explicit exemptions cover fixed-environment pairs, the base/table
mount, same rigid clusters and direct mechanical interfaces. Link 5/gripper and
link 6/finger pairs are not silently exempted. Distances and contact events are
both checked: deep containment can return zero distance without a contact manifold.

The reference is checked at intervals no greater than 5 ms, including phase and
passage times. Final simulation distances, contact events, joint/TCP speeds and
finite states are checked every 2 ms. These are dense finite-time checks, not a
continuous swept-volume certificate. The smallest gap exceeds the 5 mm project
margin by about 0.20 mm; uncertainty in real geometry prevents treating this
as physical clearance certification.
\begin{center}
\begin{tabular}{lrr}\toprule
Quantity&Final simulation&Criterion\\\midrule
Maximum joint speed&@@QV@@ rad/s&$\leq1$\\
Maximum TCP speed&@@PV@@ m/s&$\leq0.25$\\
Minimum joint-limit margin&@@MARGIN@@ deg&$\geq5$\\
Minimum forbidden-pair gap&@@CLEAR@@ mm&$\geq5$\\
Minimum ball/robot gap&@@BALL@@ mm&$\geq5$\\
Minimum environment/robot gap&@@ENV@@ mm&$\geq5$\\
Forbidden contacts / MuJoCo warnings&0 / 0&0 / 0\\
Minimum scaled singular value (reference)&@@SIGMA@@&$\geq0.08$\\
Maximum scaled condition number (reference)&@@COND@@&recorded\\\bottomrule
\end{tabular}
\end{center}
\begin{figure}[H]\centering
\includegraphics[width=.83\linewidth]{figures/06_safety_conditioning.png}
\caption{Full-geometry clearance, conditioning and forbidden-contact events.}
\end{figure}
\begin{figure}[H]\centering
\includegraphics[width=.85\linewidth]{figures/12_ball_environment_clearance.png}
\caption{Ball and environment surface gaps shown separately from internal clearance.}
\end{figure}

\subsection{Dynamic tracking and control-cadence study}
The unchanged stock actuators produce $\tau=2000(u-q)-200\dot q$.
Simulation-only compensation uses
\[
 u=q_r+0.1\dot q_r+b(q,\dot q)/2000,
\]
where $b$ is the MuJoCo bias force. Inputs remain position targets. This
compensation is never sent as a hardware command.
The uncompensated stock trial has maximum position error @@RAWERR@@ mm and
fails tracking gates. The compensated 100 Hz sample-and-hold trial passes with
maximum error @@HOLDERR@@ mm, but has a small velocity ripple and instantaneous
reported acceleration reaching @@HOLDACC@@ rad/s$^2$. That trial is preserved.

The final simulation updates compensation at every 2 ms physics step (500 Hz),
using the same model, gains and \texttt{implicitfast} integrator. Maximum joint
velocity tracking error is @@VERROR@@ rad/s. Position maximum/RMS are
@@PE@@/@@PRMS@@ mm and orientation maximum/RMS are @@OE@@/@@ORMS@@ deg.
Reference acceleration peaks at @@REFACC@@ rad/s$^2$; finite-difference simulated
acceleration peaks at @@SIMACC@@ rad/s$^2$. MuJoCo's instantaneous post-command
acceleration peaks at @@INSTANTACC@@ rad/s$^2$, a different discrete-solver
quantity. Hardware acceleration/jerk limits are unverified. The joint reference
is $C^2$; sampled actuator commands are not claimed to be continuous.
Two fresh final model instances produce bit-identical stored arrays.
This 500 Hz simulation loop is not an external SDK rate claim: the future
hardware draft remains separate at 100 Hz.
\begin{figure}[H]\centering
\includegraphics[width=.92\linewidth]{figures/03_joint_angles.png}
\caption{Six joint angles, bounds, margins and motion-detail insets.}
\end{figure}
\begin{figure}[H]\centering
\includegraphics[width=.94\linewidth]{figures/04_joint_rates.png}
\caption{Reference and actual simulated joint velocities and accelerations.}
\end{figure}
\begin{figure}[H]\centering
\includegraphics[width=.92\linewidth]{figures/05_tracking.png}
\caption{Tracking and simulation-only compensation.}
\end{figure}

\subsection{Quantitative and visual comparison}
The previous \texttt{lower\_long} swing, results, source snapshot and figures remain
in \texttt{results/baseline\_previous/}, protected by a hash manifest.
Backswing rise increases from @@OLDBACK@@ to @@BACK@@ mm and span from @@OLDSPAN@@
to @@SPAN@@ mm. The new motion finishes high rather than returning to address.
\begin{center}
\begin{tabular}{rrr}\toprule
Joint&Previous excursion (deg)&Redesigned excursion (deg)\\\midrule
@@JOINTS@@
\bottomrule\end{tabular}
\end{center}
Both full-duration 20 fps GIFs use actual simulated joint/finger states, fixed
cameras and 1:1 timing, with at most one final display-frame interval. There are
no cuts, camera motion or manually animated joint configurations. Seven phase
frames expose the full robot. The cyan desired-path line is a visual overlay,
not attached collision geometry. A separate 100 Hz redesign trial supports
comparison with the previous controller cadence.
\begin{figure}[H]\centering
\includegraphics[width=\linewidth]{figures/07_configurations.png}
\caption{Address, backswing, transition, descent, passage, follow-through and finish,
all rendered from actual simulated states.}
\end{figure}
\begin{figure}[H]\centering
\includegraphics[width=\linewidth]{figures/10_baseline_comparison.png}
\caption{Paths, speed, joint participation and tracking. Final controller cadences
differ; same-cadence tracking evidence is retained separately.}
\end{figure}
\begin{figure}[H]\centering
\includegraphics[width=\linewidth]{figures/11_visual_comparison.png}
\caption{Same fixed camera: previous motion above, redesigned motion below.
The finishing poses differ deliberately.}
\end{figure}

\section{Task 3: built-in-function adapter}
The future SDK adapter uses \texttt{set\_servo\_angle\_j} in mode 1, explicit
radians and 100 Hz scheduled targets. The guide describes latest-target streaming
with reserved speed/acceleration parameters \cite{servo,sdk}. Blocking waypoint
calls alone do not establish the required timing. There is no SDK import or
connection at module scope. \texttt{dry-run} and \texttt{execute} without explicit
flags only generate commands.

Live use requires access/motion flags, measured identity, firmware, payload and
base/TCP calibration, genuine reviewed controller-IK records, dense reconstruction
and collision validation, qualified timing and an already prepared start pose.
The first execution is limited to 25 percent reference speed with reduced caps.
The adapter never automatically approaches the start, enables motors, clears
errors, changes calibration or moves the gripper. Return codes, controller state,
feedback error and missed deadlines abort streaming. Software stop and disconnect
are attempted; partial error logs are retained. A network/software stop is not an
independent emergency stop. No real execution or timing qualification occurred.

\section{Task 4: requests and independent reconstruction}
The updated dataset has @@SAMPLES@@ poses distributed over the full trajectory,
including boundaries, passage and sampled worst conditioning/clearance.
The future acquisition calls controller \texttt{get\_inverse\_kinematics}, records
raw status and six/seven-slot responses with explicit units, and never enables or
moves the robot. Flange-versus-active-TCP semantics must be measured and verified.
No newer firmware-specific branch-reference option is assumed.

Analysis applies the independent nominal DH chain and declared base/TCP
transforms, and reports position/SO(3) error vectors plus mean, RMS, maximum and
95th percentile. Failed/missing records, duplicate indices, inconsistent times
and branch changes are detected; record reordering does not change the analysis.
The current dataset is explicitly \texttt{SIMULATION\_ONLY}, using model-matched
offline IK rather than the SDK. Its maximum nominal-DH mismatch is @@TASKPOS@@ mm
and @@TASKROT@@ deg. This tests the analysis pipeline and illustrates model
differences; it cannot establish built-in IK accuracy. Genuine controller
acquisition remains pending.
\begin{figure}[H]\centering
\includegraphics[width=.85\linewidth]{figures/08_task4_simulation_only.png}
\caption{Simulation-only reconstruction, not an SDK or physical accuracy result.}
\end{figure}

\section{Reproduction and remaining limits}
The full suite passes @@TESTS@@ tests, including retained kinematics/baseline tests,
analytic derivatives, phase and spline continuity, exact-pose branches, limits,
full geometry, negative collision cases, new Task 3/4 references, no-connection
dry-runs and preservation hashes. Lab 1's staged/unstaged Git diffs and original
Lab 2 inputs/vendor files are separately checked. No commit, push, physical
connection or environment-wide installation was performed.

Use the existing environment from the repository root:
\begin{verbatim}
lab2\.venv\Scripts\python.exe lab2\run_lab.py all --animation
lab2\.venv\Scripts\python.exe -m unittest discover -s lab2/tests -v
lab2\.venv\Scripts\python.exe lab2\run_lab.py dry-run
lab2\.venv\Scripts\python.exe lab2\run_lab.py acquire-ik
lab2\.venv\Scripts\python.exe lab2\run_lab.py preservation
\end{verbatim}
\texttt{all} runs search, simulation, Task 4 demonstration, figures and report
generation. \texttt{search}, \texttt{simulate}, \texttt{figures --animation} and
\texttt{report} also run individually. Results contain model/code hashes, versions
and units. Upload this \texttt{main.tex} and its \texttt{figures/} directory to
Overleaf. The bibliography and original frame diagram are embedded.
No local TeX engine was available: source structure and figure references were
checked, but local typesetting compilation is not claimed.

The scene is assumed, clearances are sampled, geometry is nominal and dynamics
are not a calibrated Lite 6 controller. Actual workspace, calibration, firmware,
timing and manufacturer acceleration/jerk limits remain unverified, despite
passing the declared simulation and design gates.

\begin{thebibliography}{9}
\bibitem{assignment} Robotics Laboratory Assignment 2, S1 2026.
Supplied \texttt{lab\_2\_2026.pdf}.
\bibitem{dh} UFACTORY, Lite6 kinematic and dynamic parameters.
\url{https://docs.supportarticle.ufactory.cc/support_articles/developer/kinematic-and-dynamic-parameters/lite6.html}.
\bibitem{spec} UFACTORY, Lite6 technical specifications.
\url{https://docs.lite6.ufactory.cc/9.technical_specifications.html}.
\bibitem{servo} UFACTORY, Servo Mode Usage Guide.
\url{https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html}.
\bibitem{sdk} UFACTORY, xArm Python SDK; installed release 1.18.4,
wrapper and connection implementation inspected on 4 November 2026.
\url{https://github.com/xArm-Developer/xArm-Python-SDK}.
\bibitem{model} Google DeepMind, MuJoCo Menagerie: UFACTORY Lite 6.
\url{https://github.com/google-deepmind/mujoco_menagerie/tree/b0655057a9df2abe39ea7fc989914ba6f248301c/ufactory_lite6}.
\bibitem{mujoco} MuJoCo API: kinematics, Jacobians and geometry distance.
\url{https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html}.
\bibitem{scipy} SciPy, bounded least-squares optimization.
\url{https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html}.
\end{thebibliography}
\end{document}
"""
