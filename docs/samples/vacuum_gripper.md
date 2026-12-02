# Vacuum Gripper (6 DOF)

[<img src="../../assets/screenshot/vacuum_gripper.jpg" width="480" alt="Vacuum Gripper (6 DOF)">](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/)

| Stack | Live sample | Source | Test |
|:--|:--|:--|:--|
| Babylon.js + Havok | [Open](https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/vacuum_gripper/) | [`examples/babylonjs/havok/vacuum_gripper/`](../../examples/babylonjs/havok/vacuum_gripper/) | [`tests/vacuum_gripper.js`](../../tests/vacuum_gripper.js) |
| three.js + PhysX ([notes](../engines/threejs-physx.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/threejs/physx/vacuum_gripper/) | [`examples/threejs/physx/vacuum_gripper/`](../../examples/threejs/physx/vacuum_gripper/) | [`tests/threejs-physx/vacuum_gripper.js`](../../tests/threejs-physx/vacuum_gripper.js) |
| PlayCanvas + Ammo.js ([notes](../engines/playcanvas-ammojs.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/playcanvas/ammojs/vacuum_gripper/) | [`examples/playcanvas/ammojs/vacuum_gripper/`](../../examples/playcanvas/ammojs/vacuum_gripper/) | [`tests/playcanvas-ammojs/vacuum_gripper.js`](../../tests/playcanvas-ammojs/vacuum_gripper.js) |
| Rhodonite + Rapier ([notes](../engines/rhodonite-rapier.md)) | [Open](https://cx20.github.io/webgl-robotics-examples/examples/rhodonite/rapier/vacuum_gripper/) | [`examples/rhodonite/rapier/vacuum_gripper/`](../../examples/rhodonite/rapier/vacuum_gripper/) | [`tests/rhodonite-rapier/vacuum_gripper.js`](../../tests/rhodonite-rapier/vacuum_gripper.js) |

Vacuum Gripper reuses the 6 DOF IK arm and Pick and Place task flow, replacing
the mechanical fingers with a primitive suction cup and bellows.

- The suction force is `pressure * cup area * seal efficiency` in N. A vacuum
  does not know what it carries: the whole of that force pulls the payload
  against the cup, whatever the payload weighs, and the opposite force pulls
  the cup. The arm carries the payload weight, and the friction of the cup
  keeps the payload from sliding. No joint or lock constraint holds the
  payload, in any of the four stacks: with the vacuum switched off on the way
  it falls. The force used to be scaled to the weight of the payload.
- Whether the vacuum takes hold is a rule and not a simulation of air flow:
  the seal conditions below, and a suction force of more than 1.05 times the
  payload weight.
- The cup points straight down in every task pose. Lift, descent and retreat
  are straight vertical tool lines tracked by the IK; the transfer is a joint
  move that swings the base, so the payload stays level under the cup.
- Every move follows a quintic time law that starts and stops at rest, and each
  joint is driven by the command rate (feed-forward) plus a low position gain.
  This sample steps physics at **240 Hz**.
- A motion state ends when its move has finished and the tool has settled
  within 15 mm and 2 deg of the target.
- Pausing slows the arm to a stop over 0.8 s, gently enough that the payload
  does not swing on the small cup.
- A valid seal requires cup/object contact, a small gap and near-parallel faces.
- Once attached, a limited retention window lets the cup reacquire contact while
  the arm moves, without allowing unlimited distance.
- Vacuum OFF, low pressure, excess mass, growing leakage and off-angle contact
  release or prevent attachment physically. In the off-angle scenario the arm
  starts with the cup tilted 12 deg and its lower rim resting on the payload.
- The seal ring, force arrow and `SEARCHING / SEALED / LEAKING / PLACED` readout
  explain the current vacuum state.

```text
examples/
  babylonjs/
    havok/
      vacuum_gripper/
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
| Task poses | Pick, carry and place poses hold the cup vertical, at least 5 deg inside the joint limits; the off-angle pose tilts it 12 deg |
| Normal task | Completed in about 11.5 s with the object resting on the Place tray, within 3 mm of the target |
| Motion quality | Tool stayed within 7 mm of its command; the payload slipped 0.03 mm under the cup and tilted 0.06 deg (0.4 deg while the force was scaled to its weight) |
| Suction model | 5.0 kPa, 80 mm cup and 95% seal give 23.9 N, and all of it pulls the 1 kg payload (9.8 N of weight) against the cup |
| Low pressure | FAILED with insufficient suction force |
| Heavy object | 4 kg case FAILED at the holding-capacity check |
| Developing leak | Sealed first, then released the payload during lift |
| Off-angle approach | FAILED seal validation without entering the lift state; the tilted cup rested on the payload without moving it |
| Pause / Step / Resume | Paused clock remained fixed and the arm stopped mid-transfer with the payload still attached; the task resumed and completed |
| Manual pose preset | Ready pose reached with a smooth joint move |
| Ten simulated minutes | Finite bodies and bounded positions after task completion |
| Reset | 20 repeats restored 13 physics bodies / 34 meshes and HOME state |
| WebGL 2 | Full regression passed without console errors; WebGPU not re-validated after the motion rework |

## Run it

Serve the repository with a static HTTP server (see [Structure, local use and tests](../development.md))
and open:

- Babylon.js + Havok: `http://localhost:8000/examples/babylonjs/havok/vacuum_gripper/`
- three.js + PhysX: `http://localhost:8000/examples/threejs/physx/vacuum_gripper/`
- PlayCanvas + Ammo.js: `http://localhost:8000/examples/playcanvas/ammojs/vacuum_gripper/`
- Rhodonite + Rapier: `http://localhost:8000/examples/rhodonite/rapier/vacuum_gripper/`

To run the tests, open the sample, wait for the controls, then run this in the browser console:

Babylon.js + Havok:

```javascript
(await import('../../../../tests/vacuum_gripper.js')).runVacuumGripperTests();
```

three.js + PhysX:

```javascript
(await import('../../../../tests/threejs-physx/vacuum_gripper.js')).runVacuumGripperTests();
```

PlayCanvas + Ammo.js:

```javascript
(await import('../../../../tests/playcanvas-ammojs/vacuum_gripper.js')).runVacuumGripperTests();
```

Rhodonite + Rapier:

```javascript
(await import('../../../../tests/rhodonite-rapier/vacuum_gripper.js')).runVacuumGripperTests();
```

[Back to the list of samples](../../README.md#samples)
