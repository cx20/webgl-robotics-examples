# Revo2 Index Finger: URDF Mimic Joint

[Run the Babylon.js sample](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/kinematics/revo2_mimic/).

Move the proximal joint slider. The teal segment moves directly and the amber
distal segment follows. At 30° proximal, the distal joint is 34.65° **relative
to the proximal segment**, not relative to the palm. The palm remains fixed.

The coloured arcs show the local angles. Adjust **Mimic multiplier** to
change the coupling and observe the distal joint reaching its limit. **Reset**
restores the current model's multiplier and the nearest allowed input to 30°.
**Built-in model** discards imported parameters. **Show all five fingers** adds
four illustrative fingers of different lengths driven by the index rule.
Only the index finger uses the referenced joint specifications.

The default limits (0–1.41 rad proximal, 0–1.63 rad distal), multiplier
(1.155) and offset (0 rad) are from the
[BrainCo Revo2 right-hand index joints](https://github.com/BrainCoTech/brainco-description/blob/20261025/revo2_system/urdf/revo2_right.urdf#L184-L220).
The demo uses original schematic geometry. No manufacturer meshes or URDF are
bundled. You can optionally open a local copy of the right-hand URDF to read its
two joint limits and mimic relation, without uploading it or fetching any mesh.

This is a kinematics-only example. It does not change the shared Robot Lab
loader and does not model Havok constraints, contact, motor response or tactile
sensing. The displayed distal angle is bounded by its joint limits.

## Verification

Serve the repository over HTTP. Open the sample and paste
[tests/revo2_mimic.js](../../tests/revo2_mimic.js) into the browser console.
The checks compare local angles and the rendered hierarchy’s world-space
fingertip position at 0°, 30°, 60° and the joint limit, then verify multiplier changes, clamping, hand visibility and reset.
