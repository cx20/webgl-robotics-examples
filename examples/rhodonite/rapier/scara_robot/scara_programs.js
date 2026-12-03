// The work cell of the SCARA arm and its robot programs, as lists of steps
// for ScaraTask. Positions are in the plan view of ScaraKinematics (m), yaws
// in degrees and heights above the floor. It does not depend on Babylon.js or
// Havok.
const ScaraPrograms = (function () {
    const K = ScaraKinematics;

    // The table stands in front of the arm. A feeder plate lies on its left
    // and a pallet plate on its right.
    const TABLE = { x: 0.50, z: 0, depth: 0.48, width: 0.88, height: 0.45 };
    const PLATE_THICKNESS = 0.01;
    const FEEDER = { x: 0.47, z: -0.32, depth: 0.35, width: 0.18 };
    const PALLET = { x: 0.48, z: 0.305, depth: 0.26, width: 0.24 };
    const PLATE_TOP = TABLE.height + PLATE_THICKNESS;
    // A part is a flat block; its yaw is the direction of its long side. The
    // heavy part has the same shape.
    const PART = { length: 0.09, width: 0.06, thickness: 0.02, mass: 0.15 };
    const HEAVY_MASS = 1.0;

    // Six places on the feeder, where the parts lie along X, and six on the
    // pallet, where they lie along Z. A place is { x, z, yaw, surface }.
    function grid(xs, zs, yaw, name) {
        const places = [];
        for (const z of zs) {
            for (const x of xs) {
                places.push({ x: x, z: z, yaw: yaw, surface: PLATE_TOP, name: name + ' ' + (places.length + 1) });
            }
        }
        return places;
    }
    const feeder = grid([0.36, 0.47, 0.58], [-0.36, -0.28], 0, 'feeder place');
    const pallet = grid([0.40, 0.48, 0.56], [0.25, 0.36], 90, 'pallet place');
    // The heavy part lies on the table, beyond the middle.
    const heavy = { x: 0.62, z: 0, yaw: 90, surface: TABLE.height, name: 'the heavy part' };
    // Two points 300 mm apart, for the standard cycle and the arm forms.
    const pointA = { x: 0.50, z: -0.15, name: 'point A' };
    const pointB = { x: 0.50, z: 0.15, name: 'point B' };

    // Height of the tool point while it travels.
    const TRAVEL_HEIGHT = 0.55;
    // The cup stops this far above a part, and the vacuum draws the part up
    // against it; a part is let go this far above the place where it goes.
    // The arm sags by 1.4 to 3.6 mm of these distances.
    const PICK_GAP = 0.005;
    const RELEASE_GAP = 0.005;
    // Standard cycle: the part is carried 25 mm up, 300 mm across and 25 mm
    // down, and back. Its lower height is this far above the table.
    const CYCLE = { lift: 0.025, clearance: 0.02, count: 5 };
    // Height of the tool point for the two arm forms.
    const FORM_HEIGHT = 0.50;
    const HOME = { x: 0.50, z: 0, height: TRAVEL_HEIGHT, yaw: 0 };

    function pickHeight(place) {
        return place.surface + PART.thickness + PICK_GAP;
    }

    function placeHeight(place) {
        return place.surface + PART.thickness + RELEASE_GAP;
    }

    function move(mode, pose, label, options) {
        return Object.assign({ op: 'move', mode: mode, pose: pose, label: label }, options || {});
    }

    // Straight up or down: only the stroke moves, so PTP is a straight line.
    function vertical(height, label, options) {
        return move('PTP', { height: height }, label, options);
    }

    function over(place) {
        return { x: place.x, z: place.z, height: TRAVEL_HEIGHT, yaw: place.yaw };
    }

    // Takes the part at `from` and puts it down at `to`. The move across is
    // of the kind `mode`; `data` goes to the 'placed' mark.
    function transfer(from, to, mode, data) {
        return [
            move(mode, over(from), mode + ' to above ' + from.name),
            vertical(pickHeight(from), 'Down to the part'),
            { op: 'vacuum', on: true, label: 'Vacuum on' },
            vertical(TRAVEL_HEIGHT, 'Up with the part', { carry: true }),
            move(mode, over(to), mode + ' to above ' + to.name, { carry: true }),
            vertical(placeHeight(to), 'Down to ' + to.name, { carry: true }),
            { op: 'vacuum', on: false, label: 'Vacuum off' },
            { op: 'mark', name: 'placed', data: data },
            vertical(TRAVEL_HEIGHT, 'Up')
        ];
    }

    // Feeder to pallet, part after part.
    function palletise(mode) {
        let steps = [vertical(TRAVEL_HEIGHT, 'Up'), { op: 'mark', name: 'begin' }];
        feeder.forEach(function (place, index) {
            steps = steps.concat(transfer(place, pallet[index], mode, { part: index, place: pallet[index] }));
        });
        return steps;
    }

    // Pallet to feeder, part after part.
    function depalletise(mode) {
        let steps = [vertical(TRAVEL_HEIGHT, 'Up'), { op: 'mark', name: 'begin' }];
        pallet.forEach(function (place, index) {
            steps = steps.concat(transfer(place, feeder[index], mode, { part: index, place: feeder[index] }));
        });
        return steps;
    }

    // The tool goes to point A and to point B in both arm forms. To change
    // the form, the arm swings through its stretched position.
    function armForms() {
        function at(point, form, mode) {
            return [
                move(mode, { x: point.x, z: point.z, height: FORM_HEIGHT, yaw: 0 },
                    mode + ' to ' + point.name + ', ' + K.formName(form).toLowerCase(), { form: form }),
                { op: 'wait', seconds: 0.4, label: 'At ' + point.name + ', ' + K.formName(form).toLowerCase() },
                { op: 'mark', name: 'form', data: { point: point.name, form: form } }
            ];
        }
        return [vertical(TRAVEL_HEIGHT, 'Up'), { op: 'mark', name: 'begin' }].concat(
            at(pointA, K.RIGHTY, 'PTP'), at(pointA, K.LEFTY, 'PTP'),
            at(pointB, K.LEFTY, 'LIN'), at(pointB, K.RIGHTY, 'PTP'),
            [move('PTP', HOME, 'PTP to the home position', { form: K.RIGHTY })]);
    }

    // The standard cycle with the first part of the feeder on the cup.
    function standardCycle() {
        const low = TABLE.height + CYCLE.clearance + PART.thickness;
        const high = low + CYCLE.lift;
        const place = feeder[0];
        function across(point, height) {
            return { x: point.x, z: point.z, height: height, yaw: 0 };
        }
        let steps = [
            vertical(TRAVEL_HEIGHT, 'Up'),
            { op: 'mark', name: 'begin' },
            move('PTP', over(place), 'PTP to above ' + place.name),
            vertical(pickHeight(place), 'Down to the part'),
            { op: 'vacuum', on: true, label: 'Vacuum on' },
            vertical(TRAVEL_HEIGHT, 'Up with the part', { carry: true }),
            move('PTP', across(pointA, high), 'PTP to above point A', { carry: true }),
            vertical(low, 'Down 25 mm', { carry: true }),
            { op: 'mark', name: 'cycle-start' }
        ];
        for (let i = 0; i < CYCLE.count; i++) {
            steps = steps.concat([
                vertical(high, 'Cycle ' + (i + 1) + ': up 25 mm', { carry: true }),
                move('PTP', across(pointB, high), 'Cycle ' + (i + 1) + ': 300 mm across', { carry: true }),
                vertical(low, 'Cycle ' + (i + 1) + ': down 25 mm', { carry: true }),
                vertical(high, 'Cycle ' + (i + 1) + ': up 25 mm', { carry: true }),
                move('PTP', across(pointA, high), 'Cycle ' + (i + 1) + ': 300 mm back', { carry: true }),
                vertical(low, 'Cycle ' + (i + 1) + ': down 25 mm', { carry: true }),
                { op: 'mark', name: 'cycle' }
            ]);
        }
        return steps.concat([
            vertical(TRAVEL_HEIGHT, 'Up with the part', { carry: true }),
            move('PTP', over(place), 'PTP to above ' + place.name, { carry: true }),
            vertical(placeHeight(place), 'Down to ' + place.name, { carry: true }),
            { op: 'vacuum', on: false, label: 'Vacuum off' },
            { op: 'mark', name: 'placed', data: { part: 0, place: place } },
            vertical(TRAVEL_HEIGHT, 'Up')
        ]);
    }

    // The arm tries to lift the heavy part and to put it down again.
    function liftHeavy() {
        return [
            vertical(TRAVEL_HEIGHT, 'Up'),
            { op: 'mark', name: 'begin' },
            move('PTP', over(heavy), 'PTP to above ' + heavy.name),
            vertical(pickHeight(heavy), 'Down to the part'),
            { op: 'vacuum', on: true, label: 'Vacuum on' },
            vertical(TRAVEL_HEIGHT, 'Up with the part', { carry: true }),
            { op: 'wait', seconds: 0.5, label: 'Holding the part' },
            vertical(placeHeight(heavy), 'Down to the table', { carry: true }),
            { op: 'vacuum', on: false, label: 'Vacuum off' },
            { op: 'mark', name: 'placed', data: { part: 'heavy', place: heavy } },
            vertical(TRAVEL_HEIGHT, 'Up')
        ];
    }

    function home() {
        return [vertical(TRAVEL_HEIGHT, 'Up'),
            move('PTP', HOME, 'PTP to the home position', { form: K.RIGHTY })];
    }

    // The stages of the Auto Demo, in their order. `fails` marks the stage
    // that is expected to end in a failure.
    const stages = [
        { key: 'ptp', name: 'Palletise with PTP moves', program: function () { return palletise('PTP'); } },
        { key: 'lin', name: 'Back to the feeder on straight lines', program: function () { return depalletise('LIN'); } },
        { key: 'forms', name: 'One point, two arm forms', program: armForms },
        { key: 'cycle', name: 'Standard cycle 25-300-25 mm', program: standardCycle },
        { key: 'heavy', name: 'A part that is too heavy', program: liftHeavy, fails: true }
    ];

    return Object.freeze({
        TABLE: Object.freeze(TABLE),
        PLATE_THICKNESS: PLATE_THICKNESS,
        FEEDER: Object.freeze(FEEDER),
        PALLET: Object.freeze(PALLET),
        PART: Object.freeze(PART),
        HEAVY_MASS: HEAVY_MASS,
        feeder: feeder,
        pallet: pallet,
        heavy: heavy,
        pointA: pointA,
        pointB: pointB,
        TRAVEL_HEIGHT: TRAVEL_HEIGHT,
        PICK_GAP: PICK_GAP,
        RELEASE_GAP: RELEASE_GAP,
        CYCLE: Object.freeze(CYCLE),
        FORM_HEIGHT: FORM_HEIGHT,
        HOME: Object.freeze(HOME),
        pickHeight: pickHeight,
        placeHeight: placeHeight,
        move: move,
        transfer: transfer,
        palletise: palletise,
        depalletise: depalletise,
        armForms: armForms,
        standardCycle: standardCycle,
        liftHeavy: liftHeavy,
        home: home,
        stages: stages
    });
})();
