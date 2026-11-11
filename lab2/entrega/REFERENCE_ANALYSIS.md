# Reference analysis and retargeting decisions

Inspected 1–2 November 2026. This file distinguishes observed source material,
design decisions and measured robot results. The research pack is a reference
brief; the user's request defines the task. No external project's instructions
were executed and no dataset, pretrained network or external simulator was installed.

## Supplied media actually inspected

The local **3D Model swing like a Pro, perfect golf swing.mp4** was decoded using
Windows MediaComposition. It is 17.6471655 s long; SHA-256:
C2CBBE09482F037CD86DCEA81D620F90A3B5CF671B2B4B8E65D108799A42643B.
The complete clip contact sheet shows the same animated subject from successive
camera directions. A second sheet samples the first uninterrupted view every
0.1 s. The selected sequence stops before the camera changes around 3.2–3.3 s.

- Annotated chronological storyboard: local-only `review/reference_storyboard.jpg`
- Whole-clip inspection sheet: local-only `review/reference_frames/contact_sheet.jpg`
- First-swing inspection sheet: local-only `review/reference_frames/first_swing_sheet.jpg`
- Machine-readable events: local-only `review/reference_events.json`
- Decoder/source metadata: local-only `review/reference_frames/metadata.json`
- [Source video attribution](https://www.youtube.com/watch?v=NZZQJzB-hog)

The three-row phase image displayed in the conversation was visually inspected:
back, side and front views all show low address, progressive arm elevation,
hands above shoulder at the top, a low passage and an elevated turned finish.
It provides qualitative multi-view confirmation, not calibrated 3D coordinates
or timing. The pack identifies the [HackMotion phase guide](https://hackmotion.com/golf-swing-positions/)
as its attribution; the conversation image itself is the image examined here.
It was not silently treated as a downloaded motion-capture dataset.

| Clip time, approximately | Observation | Robot design implication |
| --- | --- | --- |
| 0.1 s | Stable address with hands low | Short initial rest, low fixed ball reference |
| 0.5 s | Takeaway with torso turning | Proximal rotation begins with arm rise |
| 0.9 s | Mid-backswing, arms rising | Elbow joint must contribute substantially |
| 1.2–1.5 s | Clearly elevated top, changing direction | Raise forearm/wrist above elbow; continuous reversal |
| 1.6 s | Early descent | No inserted stationary transition segment |
| 1.8 s | Rapid descent toward low region | Shorter downswing than backswing |
| 1.9 s | Club near ball | Safe TCP near-pass, no simulated impact |
| 2.2 s | Rising extended follow-through | Continue through the passage without stopping |
| 3.0 s | High turned finish | Distinct elevated final configuration |

Times are manual annotations with about ±0.1 s uncertainty. Windows requests
the nearest decoded frame; exact source presentation timestamps were not
recovered. The clip is an edited animation, so its playback timing is not a
measurement of a golfer's physical speed. The club guides phase recognition
only. Neither its length nor its mass is added to the robot.

## Research actually read

| Source and access | Useful evidence | Concrete influence / limit |
| --- | --- | --- |
| [Bourgain et al., 2022, full review](https://pmc.ncbi.nlm.nih.gov/articles/PMC9227529/) | Phases, swing-plane limitations, non-planar transition and inconsistent biomechanical conventions | Use named phase events and a spatial path instead of forcing the entire swing into one circle. Report base-frame link landmarks explicitly. Do not claim one universal human timing law. |
| [GolfDB, 2019, full paper](https://arxiv.org/pdf/1903.06528), [repository README](https://github.com/wmcnally/golfdb) | Eight annotated events; 1,400 videos; event identification differs from continuous 3D reconstruction | Manually annotate one complete consistent-camera swing. Separate events from interpolated robot reference. No SwingNet training or dataset download. README states CC BY-NC 4.0 for code. |
| [GolfPose, ICPR 2024 paper](https://minghanlee.github.io/papers/ICPR_2024_GolfPose.pdf), [repository](https://github.com/MingHanLee/GolfPose) | Golf-specific pose estimation addresses unusual poses and self-occlusion | Multiple robot views and explicit link origins are required; ordinary 2D images are insufficient to infer exact human/robot joint angles. The README calls for author authorization to download the dataset and forbids redistribution under its custom EULA. Dataset not accessed; no email sent. |
| [Camarano et al., 2015, abstract](https://stars.library.ucf.edu/scopus2015/1935/) | Six-DOF manipulator: DH, grip-point pose IK and dynamic simulation | Supports the existing independent-kinematics/IK/simulation workflow. Full article is not available at the repository; no detailed algorithm or numerical result from its full text is claimed. Different mechanism and a club-grip task. |
| [Pham and Pham, TOPP-RA full preprint](https://arxiv.org/pdf/1707.07239), [repository](https://github.com/hungpham2511/toppra) | Geometric path and timing are separate; derivative constraints must be propagated along the path | Keep each authored spatial curve invariant while dilating time against measured velocity, acceleration and jerk. This implementation is conservative dilation, not TOPP-RA and not time-optimal. Library not installed. |
| [CHOMP, 2013, institutional abstract](https://publications.ri.cmu.edu/chomp-covariant-hamiltonian-optimization-for-motion-planning) | Smoothness and obstacle avoidance are full-trajectory concerns | Evaluate all forbidden full-geometry pairs throughout each candidate. Do not use waypoint-only clearance or a smoothness score to rescue collisions. Both attempted full-PDF endpoints timed out; no CHOMP implementation or full-paper reproduction is claimed. |
| [Berscheid and Kroeger, RSS 2021 full paper](https://www.roboticsproceedings.org/rss17/p015.pdf) | Position, velocity, acceleration and jerk all constrain synchronized motion | Share derivatives through jerk at reference-phase boundaries; check reference jerk and reference/actual acceleration explicitly. No claim to implement Ruckig or its time-optimality guarantee. |
| [UpstreamDrift README](https://github.com/D-sorganization/UpstreamDrift) | Multi-engine biomechanics architecture, retargeting and comparative validation | Preserve the independently verified Lite 6 simulator; reuse the principle of independent evidence, not its humanoid models or redundant-chain methods. README states MIT. No repository code copied. |
| [Simple Golf Simulator README](https://github.com/markccchiang/Simple-Golf-Simulator) | Two-DOF club dynamics, separate time/rate plots | Use phase/rate plots as a comparison aid. Its arm/club torque model does not represent this 6R robot and is not reused. Current README states ISC, not an assumed license. |

The CVF GolfDB HTML endpoint returned HTTP 403; the authors' arXiv paper was
read instead. Optional CaddieSet, SPARK and additional YouTube clips were not
used or claimed as inspected. The previously remembered external repository
remains unidentified. Research-pack links are not evidence that a particular
repository was used in Lab 1.

## Robot-specific retargeting

The old positive-wrist orientation held the forearm folded, with only about
6.5 degrees of elbow-joint excursion. Merely increasing the old circular radius
cannot independently prescribe a different posture under a fixed full 6D pose.
The new design instead uses orientation freedom during task authoring: a
position-constrained address solve preserves the same ball location while
selecting a negative-wrist posture. Three distinct proximal-turn/forearm
elevation families then define continuous joint-space phase curves. The complete
Cartesian task is explicitly T(t)=FK(q_design(t)); orientation is fully defined,
not omitted or treated as an extra null-space freedom. Continuous full-pose IK
recovers the command plan, followed by independent MuJoCo tracking verification.

Seventh-degree Hermite pieces share position, velocity, acceleration and jerk.
The top has nonzero motion in several joints; it has no hold interval. Initial
and final rests are intentional. The impact region has a nonzero lateral
velocity. Uniform time dilation preserves geometry while meeting conservative
project derivative limits. Candidate selection uses hard physical/design gates
and named height/passage-speed priorities, without a weighted aesthetic score.

The shoulder-to-elbow origin is only 0.2002 m long. Its maximum base-frame height
is approximately 0.4437 m. The old top already puts that link nearly vertical:
one cannot substantially raise that particular origin without altering the
robot. The meaningful available improvement is to open and elevate the distal
arm above it. The comparison therefore includes link4/link5/link6 origins,
their mean height, TCP height and elbow-joint excursion; it does not present a
small elbow-origin change as the principal visual improvement.

## Access and attribution

Direct pip networking failed with Windows socket permission error 10013.
No escalation was requested. The built-in Windows decoder succeeded without
installing packages. This local storyboard contains attributed excerpts of the
user-supplied media for analysis. The original MP4 is not copied into the project
or embedded in the academic report. Recheck third-party image rights before
publishing the local reference storyboard. All robot plots/renders are generated
from this project's own saved simulation states.
