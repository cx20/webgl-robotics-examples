// The machine of the Cartesian Robot sample and the G-code programs of its
// Auto Demo. It does not depend on Babylon.js or Havok.
const CartesianPrograms = (function () {
    // Travel (m), speed (m/s), acceleration (m/s^2) and motor force (N) of
    // the axes. The Y axis moves the bridge with everything on it.
    const machine = {
        axes: [
            { name: 'X', travel: 0.60, speed: 0.5, acceleration: 4, effort: 30 },
            { name: 'Y', travel: 0.40, speed: 0.5, acceleration: 3, effort: 60 },
            { name: 'Z', travel: 0.12, speed: 0.2, acceleration: 3, effort: 30 }
        ],
        // Axis servo: speed command = planned speed (the feed-forward) +
        // gain * position error.
        gain: 20,
        // The program stops with an alarm when an axis is this far (m) from
        // its command.
        followingLimit: 0.03,
        // The tool draws while its valve is open and its tip is this near
        // (m) to the plate.
        inkHeight: 0.003,
        // Where the tool point rests after a reset (m).
        home: [0.30, 0.20, 0.05]
    };

    function text(lines) {
        return lines.join('\n') + '\n';
    }

    function word(letter, value) {
        return letter + String(Math.round(value * 1000) / 1000);
    }

    // A circle made of straight lines, as a CAM program gives it.
    function polygon(title, mode, centerX, centerY, radius, sides, feed) {
        const lines = ['(' + title + ')', 'G0 Z10', 'G0 ' + word('X', centerX + radius) + ' ' + word('Y', centerY),
            mode, 'G0 Z1', 'M3'];
        for (let index = 1; index <= sides; index++) {
            const angle = 2 * Math.PI * index / sides;
            lines.push('G1 ' + word('X', centerX + radius * Math.cos(angle)) + ' ' + word('Y', centerY + radius * Math.sin(angle)) +
                (index === 1 ? ' F' + feed : ''));
        }
        return text(lines.concat(['M5', 'G0 Z10', 'M2']));
    }

    const CIRCLE = { x: 300, y: 200, radius: 60, feed: 18000 };
    const circle = text([
        '(Circle test: one circle of ' + CIRCLE.radius + ' mm, clockwise)',
        'G0 Z10',
        'G0 X' + (CIRCLE.x + CIRCLE.radius) + ' Y' + CIRCLE.y,
        'G0 Z1',
        'M3',
        'G2 X' + (CIRCLE.x + CIRCLE.radius) + ' Y' + CIRCLE.y + ' I-' + CIRCLE.radius + ' J0 F' + CIRCLE.feed,
        'M5',
        'G0 Z10',
        'M2'
    ]);

    const gasket = text([
        '(A gasket: lines and arcs that meet in one direction)',
        'G64 P0.5',
        'G0 Z10',
        '(outline)',
        'G0 X160 Y80',
        'G0 Z1',
        'M3',
        'G1 X440 Y80 F15000',
        'G3 X480 Y120 I0 J40',
        'G1 X480 Y280',
        'G3 X440 Y320 I-40 J0',
        'G1 X160 Y320',
        'G3 X120 Y280 I0 J-40',
        'G1 X120 Y120',
        'G3 X160 Y80 I40 J0',
        'M5',
        'G0 Z10',
        '(bore)',
        'G0 X350 Y200',
        'G0 Z1',
        'M3',
        'G2 X350 Y200 I-50 J0',
        'M5',
        'G0 Z10',
        '(two bolt holes: the small arcs are slower)',
        'G0 X218 Y200',
        'G0 Z1',
        'M3',
        'G2 X218 Y200 I-18 J0',
        'M5',
        'G0 Z10',
        'G0 X418 Y200',
        'G0 Z1',
        'M3',
        'G2 X418 Y200 I-18 J0',
        'M5',
        'G0 Z10',
        'M2'
    ]);

    // The stages of the Auto Demo. A stage is one or more runs: { label,
    // text, measure, ink (colour), clear (start with a clean plate),
    // feedForward (true if omitted), effort ({ axis name: N } in place of the
    // force of the machine) }. `measure` says what is reported: 'line' (how
    // far the tool is from the straight line between the start and the end of
    // its drawing), 'contour' (how far it is from the programmed path) or
    // 'radius' (the radius that it draws). `fails` marks the stage that is
    // expected to end with an alarm.
    const stages = [
        { key: 'rapid', name: 'Rapid move and straight line', runs: [
            { label: 'G0, every axis at its own speed', measure: 'line', ink: '#c2410c', clear: true, text: text([
                '(Rapid: every axis runs at its own speed, so the path has a bend)',
                'G0 Z10',
                'G0 X50 Y60',
                'G0 Z1',
                'M3',
                'G0 X550 Y340',
                'M5',
                'G0 Z10',
                'M2'
            ]) },
            { label: 'G1, the axes move together', measure: 'line', ink: '#1d4ed8', text: text([
                '(Straight line: the axes move together)',
                'G0 Z10',
                'G0 X550 Y340',
                'G0 Z1',
                'M3',
                'G1 X50 Y60 F30000',
                'M5',
                'G0 Z10',
                'M2'
            ]) }
        ] },
        { key: 'corners', name: 'A circle of 24 lines', runs: [
            { label: 'G61, a stop at every corner', measure: 'contour', ink: '#c2410c', clear: true,
                text: polygon('Exact stop: the tool stops at every corner', 'G61', 160, 200, 80, 24, 18000) },
            { label: 'G64 P1, a continuous path', measure: 'contour', ink: '#1d4ed8',
                text: polygon('Continuous path: corners are rounded within 1 mm', 'G64 P1', 440, 200, 80, 24, 18000) }
        ] },
        { key: 'circle', name: 'Circle test', runs: [
            { label: 'Without feed-forward', measure: 'radius', ink: '#c2410c', clear: true, feedForward: false, text: circle },
            { label: 'With feed-forward', measure: 'radius', ink: '#1d4ed8', text: circle }
        ] },
        { key: 'gasket', name: 'A gasket of lines and arcs', runs: [
            { label: 'Gasket', measure: 'contour', ink: '#1d4ed8', clear: true, text: gasket }
        ] },
        { key: 'alarm', name: 'A motor that is too weak', fails: true, runs: [
            { label: 'Y motor at 10 N', measure: 'line', ink: '#c2410c', clear: true, effort: { Y: 10 }, text: text([
                '(The Y axis moves 9 kg. 3 m/s^2 need 27 N, and its motor has 10 N.)',
                'G0 Z10',
                'G0 X300 Y40',
                'G0 Y360',
                'M2'
            ]) }
        ] }
    ];

    return Object.freeze({ machine: machine, stages: stages, CIRCLE: Object.freeze(CIRCLE) });
})();
