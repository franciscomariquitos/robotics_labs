# Virtual ball on a tee: geometric contact prediction

The original V3 joint trajectory and recorded physical telemetry are unchanged. This is a separate scene with a newly positioned virtual ball and a tee on a 40 mm support.

- Ball centre in the robot base frame: **(291.380, 109.136, 129.254) mm**.
- Ball radius: **21.35 mm**.
- Tee height above the support: **67.904 mm**.
- Total height to the bottom of the ball: **107.904 mm**.
- First contact on the analytical reference: **5.4713 s**, with the right gripper finger.
- Minimum sampled robot-to-tee/support distance: **37.789 mm**.
- The nominal replay of both saved actual-joint sequences also predicts a gripper/ball intersection.

The ball is fixed in this geometric experiment. Signed overlap after first touch indicates that an undeformed fixed ball intersects the prescribed path; it is not a prediction of physical penetration. Ball displacement, impulse and flight are not simulated. The video uses slow playback, ends at first touch and then freezes.

## Files

- `first-contact.png`: contact close-up.
- `approach-first-touch.mp4` and `.gif`: model approach replay.
- `contact-distances.pdf` and `.png`: signed geometric distances.
- `reference-distances.csv`: full sampled distances, including the fixed-ball overlap after touch.
- `summary.json`: dimensions, outcome and input hashes.
- `tee-scene.xml`: separate scene, including nominal tee/support geometry.

## Suggested report wording

“A supplementary scene was constructed with a ball supported by a tee. Using the unchanged joint trajectory, the geometric model predicts contact between the right gripper finger and the ball at a reference time of 5.471 s. Replaying the actual joint measurements from both physical trials in this modified scene also predicts a gripper/ball intersection. These results suggest that a ball placed at the specified location would be contacted, subject to the nominal geometry and placement assumptions. No physical ball strike was recorded, and post-impact ball dynamics were not simulated.”

The original Task 2 figures describe the earlier virtual-ball position. Identify this tee arrangement as a supplementary scene, or regenerate the scene-dependent figures before presenting it as the main ball configuration. Do not mix the old ball-clearance values with this contact scene.
