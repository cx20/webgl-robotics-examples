// The stages of the glTF Physics Robot Arm sample as lists of steps, without
// Babylon.js or Havok.
//
// A step is one of:
//   { op: 'move', q, seconds, label }        the drive targets of J1 to J4
//                                           go smoothly to angles q (rad)
//   { op: 'move', tcp, seconds, line, label } the grasp point goes to tcp,
//                                           the hand pointing down; with
//                                           `line` along a straight line
//   { op: 'step', joint, angle, label }      the target of one joint jumps
//   { op: 'grip', closed, squeeze, seconds, label }
//                                           the finger targets: open (0),
//                                           closed (the end of their travel)
//                                           or, with `squeeze`, that far
//                                           inside the block
//   { op: 'comp', on, label }                gravity compensation of the
//                                           targets on or off
//   { op: 'carry', on }                      the block is held: it counts in
//                                           the gravity compensation
//   { op: 'wait', seconds, label }           time passes
//   { op: 'check', what, label }             the page checks a result and
//                                           fails the program if it is wrong
//   { op: 'mark', name }                     what is measured is kept under
//                                           a name
const ArmPrograms = (function () {
    const HOME = [0, 0, 0, 0];
    const DOWN = -Math.PI / 2;
    // Straight out along +X, the hand hanging down.
    const OUT = [0, -Math.PI / 2, Math.PI / 2, 0];
    const SMALL_STEP = 0.2;
    const BIG_STEP = 1.2;
    // Beyond the hard limit of the elbow (2.0 rad) and the soft limit of
    // the wrist (1.7 rad).
    const ELBOW_PAST = 2.4;
    const WRIST_PAST = 2.3;
    // The finger targets of a grasp lie this far inside the block. Each
    // finger presses with less than its maxForce, so the two drive springs
    // keep the block in the middle; at maxForce both would push equally
    // hard wherever the block is, and it would slide along with the fingers.
    const SQUEEZE = 0.0035;

    const load = [
        { op: 'mark', name: 'start' },
        { op: 'wait', seconds: 1, label: 'The drives hold the pose of the file' },
        { op: 'check', what: 'file', label: 'Bodies, shapes and mass properties against the file' },
        { op: 'move', q: [0.6, -0.5, 0.9, -0.4], seconds: 2, label: 'Every joint follows its drive' },
        { op: 'wait', seconds: 0.5, label: 'Holding' },
        { op: 'move', q: HOME, seconds: 2, label: 'Back to the pose of the file' },
        { op: 'wait', seconds: 0.5, label: 'Holding' },
        { op: 'mark', name: 'end' }
    ];

    const drive = [
        { op: 'wait', seconds: 0.5, label: 'Holding' },
        { op: 'mark', name: 'small-start' },
        { op: 'step', joint: 0, angle: SMALL_STEP, label: 'J1 target jumps by 0.2 rad' },
        { op: 'wait', seconds: 1.5, label: 'The spring and damper of the drive settle it' },
        { op: 'mark', name: 'small' },
        { op: 'step', joint: 0, angle: 0, label: 'J1 target back to 0' },
        { op: 'wait', seconds: 1.0, label: 'Settling' },
        { op: 'mark', name: 'big-start' },
        { op: 'step', joint: 0, angle: BIG_STEP, label: 'J1 target jumps by 1.2 rad: the drive is at maxForce' },
        { op: 'wait', seconds: 2, label: 'Full torque first, then the spring and damper' },
        { op: 'mark', name: 'big' },
        { op: 'move', q: HOME, seconds: 2, label: 'Back to the pose of the file' },
        { op: 'check', what: 'drive', label: 'Step responses against a model of one degree of freedom' }
    ];

    const gravity = [
        { op: 'comp', on: false, label: 'Targets without gravity compensation' },
        { op: 'move', q: OUT, seconds: 3, label: 'The arm reaches straight out' },
        { op: 'wait', seconds: 1.5, label: 'Gravity bends every drive spring' },
        { op: 'mark', name: 'droop' },
        { op: 'comp', on: true, label: 'Gravity compensation on' },
        { op: 'wait', seconds: 1.5, label: 'The targets move by gravity torque / stiffness' },
        { op: 'mark', name: 'held' },
        { op: 'move', q: HOME, seconds: 3, label: 'Back to the pose of the file' },
        { op: 'check', what: 'gravity', label: 'Droop against gravity torque / stiffness' }
    ];

    const limits = [
        { op: 'comp', on: true, label: 'Gravity compensation on' },
        { op: 'move', q: [0, 0, ELBOW_PAST, 0], seconds: 2.5, label: 'Elbow target past its hard limit of 2.0 rad' },
        { op: 'wait', seconds: 1, label: 'The limit stops the elbow; the drive pushes at maxForce' },
        { op: 'mark', name: 'elbow' },
        { op: 'move', q: HOME, seconds: 2, label: 'Back' },
        { op: 'move', q: [0, 0, 0, WRIST_PAST], seconds: 2.5, label: 'Wrist target past its soft limit of 1.7 rad' },
        { op: 'wait', seconds: 1.5, label: 'Drive spring against limit spring' },
        { op: 'mark', name: 'wrist' },
        { op: 'move', q: HOME, seconds: 2, label: 'Back to the pose of the file' },
        { op: 'check', what: 'limits', label: 'Where the joints stopped against the limits' }
    ];

    // Picks the block up from `block` and puts it in the tray at `tray`
    // (positions on the floor); `height` is the height of the block.
    function pick(block, tray, height) {
        const grasp = height / 2 + 0.007;
        const above = 0.15;
        const at = function (p, y) { return [p[0], y, p[2]]; };
        return [
            { op: 'comp', on: true, label: 'Gravity compensation on' },
            { op: 'grip', closed: false, seconds: 0.5, label: 'Fingers open' },
            { op: 'move', tcp: at(block, above), seconds: 2.5, label: 'Over the block' },
            { op: 'move', tcp: at(block, grasp), line: true, seconds: 1.5, label: 'Down to the block' },
            { op: 'grip', closed: true, squeeze: SQUEEZE, seconds: 1, label: 'Fingers close to 3.5 mm inside the block: their drive springs press it' },
            { op: 'check', what: 'grasp', label: 'Both fingers on the block' },
            { op: 'carry', on: true },
            { op: 'mark', name: 'grasped' },
            { op: 'move', tcp: at(block, above), line: true, seconds: 1.5, label: 'Lift, held by friction' },
            { op: 'move', tcp: at(tray, above), seconds: 3, label: 'Over the tray' },
            { op: 'move', tcp: at(tray, grasp + 0.009), line: true, seconds: 1.5, label: 'Down into the tray' },
            { op: 'mark', name: 'carried' },
            { op: 'grip', closed: false, seconds: 0.8, label: 'Fingers open' },
            { op: 'carry', on: false },
            { op: 'move', tcp: at(tray, above), line: true, seconds: 1.5, label: 'Up' },
            { op: 'move', q: HOME, seconds: 2.5, label: 'Back to the pose of the file' },
            { op: 'wait', seconds: 0.5, label: 'Holding' },
            { op: 'check', what: 'placed', label: 'The trigger in the tray saw the block' }
        ];
    }

    const bounce = [
        { op: 'wait', seconds: 3, label: 'The balls fall 0.40 m and bounce' },
        { op: 'check', what: 'bounce', label: 'Bounce heights against restitution squared' },
        { op: 'mark', name: 'end' }
    ];

    return {
        HOME: HOME, OUT: OUT, DOWN: DOWN, SQUEEZE: SQUEEZE, SMALL_STEP: SMALL_STEP, BIG_STEP: BIG_STEP, ELBOW_PAST: ELBOW_PAST, WRIST_PAST: WRIST_PAST,
        load: load, drive: drive, gravity: gravity, limits: limits, pick: pick, bounce: bounce
    };
})();
