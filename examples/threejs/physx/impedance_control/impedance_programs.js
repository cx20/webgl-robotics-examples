// The stages of the Impedance Control sample as numbers and lists of steps,
// without Babylon.js or Havok.
//
// A step is one of:
//   { op: 'gain', stiffness, ratio or damping [x, y, z], label }   the spring of the tool
//   { op: 'mode', mode: 'impedance' or 'position', label }
//   { op: 'move', to: [x, y, z], seconds, label }         the target goes there on a line
//   { op: 'push', force: [x, y, z], seconds, label }      a force on the tool from outside
//   { op: 'wait', seconds, label }
//   { op: 'mark', name }                                   what is measured is kept under a name
// A step with `watch` is one whose plate force is followed from start to end.
const ImpedancePrograms = (function () {
    // Where the tool rests, with the gripper straight down.
    const home = [-1.2, 1.3, 0];
    // A plate under the tool that weighs what presses on it: it slides up
    // and down on a joint, and a spring of a known stiffness carries it.
    const plate = { center: [-1.2, 0.80, 0], size: [0.7, 0.04, 0.9], mass: 2, stiffness: 40000, damping: 400, travel: 0.05 };
    // The fingertips are this far below the tool point.
    const fingertip = 0.34;
    // The height of the tool point when the fingertips are on the plate.
    const contact = plate.center[1] + plate.size[1] / 2 + fingertip;
    const above = [home[0], contact + 0.05, 0];
    // The spring of the tool against a turn (N m/rad, N m s/rad). About the
    // axis of the tool only the hand turns, 0.019 kg m^2; across it the tool
    // has 0.68 and 1.48 kg m^2 to turn. Both dampings are near the least that
    // does not swing.
    const turn = { axial: { stiffness: 20, damping: 1.2 }, cross: { stiffness: 400, damping: 35 } };
    // The masses that the damping is worked out for (kg): what a force on
    // the tool point has to move along X, Y and Z at home while the tool
    // keeps its rotation, 5.3, 3.2 and 3.2 kg.
    const toolMass = ArmDynamics.toolInertia(ArmModel.down(home[0], home[1], home[2])).slice(0, 3).map(function (row, k) {
        return row[k];
    });

    function at(height, z) {
        return [home[0], height, z || 0];
    }

    function float() {
        return [
            { op: 'gain', stiffness: 0, damping: [40, 40, 40], label: 'No spring: gravity is held, and a damper of 40 N s/m slows the tool' },
            { op: 'wait', seconds: 2, label: 'The arm floats' },
            { op: 'mark', name: 'still' },
            { op: 'push', force: [4, 0, 0], seconds: 2.5, label: 'A push of 4 N along X' },
            { op: 'mark', name: 'pushed' },
            { op: 'wait', seconds: 2, label: 'The tool stays where it was left' },
            { op: 'mark', name: 'left' }
        ];
    }

    function spring() {
        const steps = [{ op: 'gain', stiffness: 200, ratio: 1, label: 'A soft spring of 200 N/m' },
            { op: 'wait', seconds: 1, label: 'The tool rests on its target' }, { op: 'mark', name: 'rest' }];
        for (const push of [['x', [20, 0, 0], 'along X'], ['z', [0, 0, 20], 'along Z'], ['y', [0, -20, 0], 'down']]) {
            steps.push({ op: 'push', force: push[1], seconds: 2, label: 'A push of 20 N ' + push[2] },
                { op: 'mark', name: push[0] },
                { op: 'wait', seconds: 2, label: 'The tool comes back' },
                { op: 'mark', name: push[0] + '-back' });
        }
        steps.push({ op: 'gain', stiffness: 2000, ratio: 1, label: 'A stiff spring of 2000 N/m' },
            { op: 'wait', seconds: 0.5, label: 'The tool rests on its target' },
            { op: 'push', force: [20, 0, 0], seconds: 2, label: 'A push of 20 N along X' },
            { op: 'mark', name: 'stiff' },
            { op: 'wait', seconds: 1.5, label: 'The tool comes back' });
        return steps;
    }

    // The target goes `depth` below where the fingertips meet the plate.
    function press(stiffness, depth, name) {
        return [
            { op: 'gain', stiffness: stiffness, ratio: 1, label: 'A spring of ' + stiffness + ' N/m' },
            { op: 'move', to: above, seconds: 2, label: 'The tool comes down to the plate' },
            { op: 'move', to: at(contact - depth), seconds: 2, watch: true,
                label: 'The target goes ' + Math.round(depth * 1000) + ' mm into the plate' },
            { op: 'wait', seconds: 1.5, label: 'The tool presses on the plate' },
            { op: 'mark', name: name },
            { op: 'move', to: above, seconds: 1.5, label: 'The tool lifts off' }
        ];
    }

    function touch() {
        return press(500, 0.03, 'soft').concat(press(3000, 0.03, 'stiff'),
            [{ op: 'move', to: home, seconds: 2, label: 'The tool goes home' }]);
    }

    function wipe() {
        return [
            { op: 'gain', stiffness: 1500, ratio: 1, label: 'A spring of 1500 N/m' },
            { op: 'move', to: at(contact + 0.05, -0.15), seconds: 2, label: 'The tool comes down to the plate' },
            { op: 'move', to: at(contact - 0.02, -0.15), seconds: 1.5, label: 'The target goes 20 mm into the plate' },
            { op: 'wait', seconds: 1, label: 'The tool presses on the plate' },
            { op: 'mark', name: 'pressed' },
            { op: 'move', to: at(contact - 0.02, 0.15), seconds: 3, watch: true, label: 'The tool wipes 0.3 m across the plate' },
            { op: 'mark', name: 'wiped' },
            { op: 'move', to: at(contact + 0.05, 0.15), seconds: 1.5, label: 'The tool lifts off' },
            { op: 'move', to: home, seconds: 2, label: 'The tool goes home' }
        ];
    }

    // The same press as in the touch stage, with the joints driven in position.
    function position() {
        return [
            { op: 'mode', mode: 'position', label: 'Position control: every joint follows its angle' },
            { op: 'move', to: above, seconds: 2, label: 'The tool comes down to the plate' },
            { op: 'move', to: at(contact - 0.03), seconds: 2, watch: true, label: 'The target goes 30 mm into the plate' },
            { op: 'wait', seconds: 1.5, label: 'The tool presses on the plate' },
            { op: 'mark', name: 'position' },
            { op: 'move', to: above, seconds: 1.5, label: 'The tool lifts off' },
            { op: 'move', to: home, seconds: 2, label: 'The tool goes home' }
        ];
    }

    // A spring that asks for more damping than the arm in Havok can take.
    function tooStiff(stiffness) {
        return [
            { op: 'gain', stiffness: stiffness, ratio: 1, label: 'A spring of ' + stiffness + ' N/m' },
            { op: 'wait', seconds: 1, label: 'The tool rests on its target' },
            { op: 'push', force: [20, 0, 0], seconds: 1, label: 'A push of 20 N along X' },
            { op: 'wait', seconds: 2, label: 'The tool comes back' },
            { op: 'mark', name: 'end' }
        ];
    }

    return {
        home: home, plate: plate, fingertip: fingertip, contact: contact, above: above, turn: turn,
        toolMass: toolMass,
        float: float, spring: spring, touch: touch, wipe: wipe, position: position, tooStiff: tooStiff, press: press, at: at
    };
})();
