# Pick and Place (6 DOF)

[<img src="../../assets/screenshot/pick_and_place.jpg" width="480" alt="Pick and Place (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/pick_and_place/) | [`examples/babylonjs/havok/pick_and_place/`](../../examples/babylonjs/havok/pick_and_place/) | [`tests/pick_and_place.js`](../../tests/pick_and_place.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/pick_and_place/) | [`examples/threejs/physx/pick_and_place/`](../../examples/threejs/physx/pick_and_place/) | [`tests/threejs-physx/pick_and_place.js`](../../tests/threejs-physx/pick_and_place.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/pick_and_place/) | [`examples/playcanvas/ammojs/pick_and_place/`](../../examples/playcanvas/ammojs/pick_and_place/) | [`tests/playcanvas-ammojs/pick_and_place.js`](../../tests/playcanvas-ammojs/pick_and_place.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/pick_and_place/) | [`examples/rhodonite/rapier/pick_and_place/`](../../examples/rhodonite/rapier/pick_and_place/) | [`tests/rhodonite-rapier/pick_and_place.js`](../../tests/rhodonite-rapier/pick_and_place.js) |

Open **Move the block on the pick tray**. Drag the block in the top view
or focus the tray and use the arrow keys in 10 mm increments. The offset is
limited to 150 mm per axis. Releasing the pointer restarts the selected
scenario with the tray fixed. The arm begins 280 mm above the new grasp,
descends with the fingers open and then closes by contact. **Centre and pick**
returns to the original initial pose. Moving a block starts a fresh simulation
and resets the manual force and mass controls.

Pick and Place combines the 6 DOF IK arm, physical parallel gripper and contact
classification into an explicit task state machine. The task starts with the red
object in contact with the gripper above the pick tray, then closes, lifts,
transfers, descends, releases and retreats.

- States: `HOME`, `CLOSE_GRIPPER`, `LIFT`, `TRANSFER`, `APPROACH_PLACE`,
  `DESCEND_AND_PLACE`, `RELEASE`, `RETREAT`, `SUCCESS` and `FAIL`.
- The gripper points straight down in every task pose. Lift, place approach,
  descent and retreat are straight vertical tool lines tracked by the IK; the
  transfer is a joint move that swings the base, so the object stays level.
- Every move follows a quintic time law that starts and stops at rest. Joint
  moves keep all joints in step, and pausing slows the arm to a stop on its path.
- Each joint is driven by the command rate (feed-forward) plus a low position
  gain. This sample steps physics at **240 Hz**.
- A motion state ends when its move has finished and the tool has settled
  within 15 mm and 2 deg of the target. Both finger contacts and physical tray
  contact must also satisfy the transition condition before the next state starts.
- The two finger motors are force limited, so their limits are biased to keep a
  squeezed object centred, like the synchronising mechanism of a real parallel
  gripper. Without it the object drifts about 23 mm sideways during the transfer.
- The object reaches 3 cm past the fingertips, so the fingers never touch the
  0.80 m high trays.
- The gripper fully releases the object and retreats only after the object is
  resting on the blue Place tray. The grasp readout then changes to `PLACED`.
- The green Pick tray and blue Place tray are static Havok bodies. Collision filters
  allow them to support the object without pushing the robot links.
- Normal mode uses a 1 kg object and 35 N per finger.
- Low-force and heavy-object modes intentionally fail and show the reason.
- The grasp readout is measured: both fingers touch the object, and the object
  moves between them at less than 20 mm/s (smoothed over 0.05 s), or it is
  `SLIPPING`. The grip force that is set does not enter it. The readout used
  to be worked out from the force, and showed `SLIPPING` below 6 N per kg of
  object whether the object moved or not. With 2 N per finger on the 1 kg
  object, or 8 N on the 4 kg object, the object slides out of the closed
  fingers when the arm lifts, and stays on the Pick tray.
- Start/Pause/Step, cycle time, success/failure counts and last failure are visible.

```text
examples/
  babylonjs/
    havok/
      pick_and_place/
        index.html
        index.js
        kinematics.js
        inverse_kinematics.js
        task_state_machine.js
```

## Validation

Validation on Windows / headless Chrome (WebGL 2, SwiftShader):

| Check | Result |
|:--|:--|
| Task poses | All five poses hold the gripper vertical above the trays, at least 5 deg inside the joint limits |
| Normal task | Completed in about 12.5 s with the object resting on the Place tray, within 3 mm of the target |
| Motion quality | Tool stayed within 8 mm of its command; the object slipped less than 1 mm in the grasp and tilted less than 0.5 deg |
| Tray clearance | Palm and fingers stayed at least 29 mm above the Place tray |
| Low-force mode | 2 N per finger: the object slid out of the closed fingers at the lift and stayed on the Pick tray; FAILED with "Grip force was too low" after 3.1 s |
| Heavy-object mode | 4 kg and 8 N per finger: the object slid out of the fingers at the lift and stayed on the Pick tray; FAILED with "Object slipped during lift" |
| Low finger friction | Friction 0.1 let the object slide out; FAILED with "Object slipped during lift" |
| Pause / Step / Resume | Paused clock remained fixed and the arm stopped mid-transfer; the task resumed and completed |
| Manual pose preset | Ready pose reached with a smooth joint move |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 15 physics bodies / 33 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/pick_and_place/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/pick_and_place/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/pick_and_place/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/pick_and_place/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/pick_and_place.js')).runPickAndPlaceTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/pick_and_place.js')).runPickAndPlaceTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/pick_and_place.js')).runPickAndPlaceTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/pick_and_place.js')).runPickAndPlaceTests();
```

[Back to the list of samples](../../README.md#samples)
