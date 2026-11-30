// Writing with the pen of a SCARA arm: letters as pen strokes, the motion of
// the pen tip along them, and the joint positions for it. Lengths are in m and
// angles in rad, in the URDF frame of the robot. It uses UrdfKinematics and
// does not depend on a rendering or physics engine.
const ScaraWriting = (function () {
    const K = UrdfKinematics;

    // Points of an arc of an ellipse, from one angle to another in degrees.
    function arc(centerU, centerV, radiusU, radiusV, from, to) {
        const steps = Math.ceil(Math.abs(to - from) / 4);
        const points = [];
        for (let i = 0; i <= steps; i++) {
            const angle = (from + (to - from) * i / steps) * Math.PI / 180;
            points.push([centerU + radiusU * Math.cos(angle), centerV + radiusV * Math.sin(angle)]);
        }
        return points;
    }

    // Letters as strokes of a pen, drawn without lifting it. The unit is the
    // height of an "h"; u runs along the baseline and v up.
    const GLYPHS = {
        // Down the stem, back up a part of it, over the arch and down.
        h: { width: 0.46, strokes: [[[0, 1], [0, 0]].concat(arc(0.23, 0.36, 0.23, 0.22, 180, 0), [[0.46, 0]])] },
        // The bar from left to right, then around the bowl.
        e: { width: 0.50, strokes: [[[0.02, 0.29]].concat(arc(0.26, 0.29, 0.24, 0.29, 0, 320))] },
        l: { width: 0, strokes: [[[0, 1], [0, 0]]] },
        o: { width: 0.50, strokes: [arc(0.25, 0.29, 0.25, 0.29, 90, 450)] }
    };
    const LETTER_GAP = 0.22;

    // Strokes of a text with letters of the given height. The text is centred
    // on (0, 0); x runs along the baseline and y up.
    function strokes(text, height) {
        const letters = Array.from(text);
        let width = -LETTER_GAP;
        for (const letter of letters) {
            if (!GLYPHS[letter]) {
                throw new Error('No pen strokes are defined for the letter "' + letter + '".');
            }
            width += GLYPHS[letter].width + LETTER_GAP;
        }
        const result = [];
        let left = -width / 2;
        for (const letter of letters) {
            for (const stroke of GLYPHS[letter].strokes) {
                result.push(stroke.map(function (point) {
                    return [(left + point[0]) * height, (point[1] - 0.5) * height];
                }));
            }
            left += GLYPHS[letter].width + LETTER_GAP;
        }
        return { strokes: result, width: width * height, height: height };
    }

    function smootherstep(value) {
        const x = Math.min(Math.max(value, 0), 1);
        return x * x * x * (x * (6 * x - 15) + 10);
    }

    function distance(a, b) {
        return Math.hypot(b[0] - a[0], b[1] - a[1]);
    }

    // Splits a stroke where its direction turns by more than `corner`. The
    // pen stops at such a point; it runs through gentler bends.
    function runs(stroke, corner) {
        const result = [];
        let current = [stroke[0]];
        for (let i = 1; i < stroke.length; i++) {
            current.push(stroke[i]);
            if (i < stroke.length - 1) {
                const before = Math.atan2(stroke[i][1] - stroke[i - 1][1], stroke[i][0] - stroke[i - 1][0]);
                const after = Math.atan2(stroke[i + 1][1] - stroke[i][1], stroke[i + 1][0] - stroke[i][0]);
                const turn = Math.abs(Math.atan2(Math.sin(after - before), Math.cos(after - before)));
                if (turn > corner) {
                    result.push(current);
                    current = [stroke[i]];
                }
            }
        }
        result.push(current);
        return result;
    }

    // Motion of the pen tip over the paper for a list of strokes (points
    // [x, y] on the paper). The pen travels above the paper to the start of
    // a stroke, comes down, draws and lifts again. Along a line it speeds up
    // and slows down at `acceleration` and moves at `speed` at most.
    // settings: speed, acceleration, travelSpeed (peak), lift (height of the
    //   tip above the paper while it travels), press (depth of the commanded
    //   tip below the surface while it draws), penSeconds (time to lower or
    //   lift the pen), corner (rad), park ([x, y] where the pen rests at the
    //   end) and parkLift (its height there).
    // tip(time) gives { x, y, height, drawing }.
    function plan(pathStrokes, settings) {
        const segments = [];
        let clock = 0;

        function add(seconds, at) {
            segments.push({ start: clock, seconds: seconds, at: at });
            clock += seconds;
        }

        function travel(from, to, fromHeight, toHeight) {
            const seconds = Math.max(1.875 * distance(from, to) / settings.travelSpeed, settings.penSeconds);
            add(seconds, function (elapsed) {
                const blend = smootherstep(elapsed / seconds);
                return { x: from[0] + (to[0] - from[0]) * blend, y: from[1] + (to[1] - from[1]) * blend,
                    height: fromHeight + (toHeight - fromHeight) * blend, drawing: false };
            });
        }

        function pen(point, fromHeight, toHeight) {
            add(settings.penSeconds, function (elapsed) {
                return { x: point[0], y: point[1], drawing: false,
                    height: fromHeight + (toHeight - fromHeight) * smootherstep(elapsed / settings.penSeconds) };
            });
        }

        function draw(points) {
            const along = [0];
            for (let i = 1; i < points.length; i++) {
                along.push(along[i - 1] + distance(points[i - 1], points[i]));
            }
            const length = along[along.length - 1];
            // Trapezoid of speed over the length of the line.
            const peak = Math.min(settings.speed, Math.sqrt(settings.acceleration * length));
            const ramp = peak / settings.acceleration;
            const seconds = length / peak + ramp;
            add(seconds, function (elapsed) {
                let travelled;
                if (elapsed < ramp) {
                    travelled = settings.acceleration * elapsed * elapsed / 2;
                } else if (elapsed > seconds - ramp) {
                    const left = Math.max(seconds - elapsed, 0);
                    travelled = length - settings.acceleration * left * left / 2;
                } else {
                    travelled = peak * (elapsed - ramp / 2);
                }
                travelled = Math.min(Math.max(travelled, 0), length);
                let index = 1;
                while (index < along.length - 1 && along[index] < travelled) {
                    index++;
                }
                const span = along[index] - along[index - 1];
                const part = span > 0 ? (travelled - along[index - 1]) / span : 0;
                return { x: points[index - 1][0] + (points[index][0] - points[index - 1][0]) * part,
                    y: points[index - 1][1] + (points[index][1] - points[index - 1][1]) * part,
                    height: -settings.press, drawing: true };
            });
        }

        let position = pathStrokes[0][0];
        for (const stroke of pathStrokes) {
            if (stroke !== pathStrokes[0]) {
                travel(position, stroke[0], settings.lift, settings.lift);
            }
            pen(stroke[0], settings.lift, -settings.press);
            for (const run of runs(stroke, settings.corner)) {
                draw(run);
            }
            position = stroke[stroke.length - 1];
            pen(position, -settings.press, settings.lift);
        }
        travel(position, settings.park, settings.lift, settings.parkLift);

        let cursor = 0;
        function tip(time) {
            const clamped = Math.min(Math.max(time, 0), clock);
            if (segments[cursor].start > clamped) {
                cursor = 0;
            }
            while (cursor < segments.length - 1 && clamped >= segments[cursor].start + segments[cursor].seconds) {
                cursor++;
            }
            return segments[cursor].at(Math.min(clamped - segments[cursor].start, segments[cursor].seconds));
        }

        return { duration: clock, tip: tip, start: pathStrokes[0][0] };
    }

    // What writing needs to know of a SCARA description: the arm lengths, the
    // height of the pen tip and the paper. The links are found through the
    // joints "shoulder", "elbow" and "stroke" and the links "pen_tip" and
    // "paper". The joints turn about the vertical axis, and at 0 the arm is
    // stretched out.
    function geometry(robot) {
        const poses = K.forward(robot, {});
        const at = function (joint) { return poses[robot.jointByName[joint].child].position; };
        const shoulder = at('shoulder');
        const elbow = at('elbow');
        const wrist = at('stroke');
        const sheet = robot.linkByName.paper.visuals[0];
        const paper = K.compose(poses.paper, K.fromOrigin(sheet.origin));
        const plate = K.rotate(poses[robot.jointByName.tool_rotation.child].rotation, [1, 0, 0]);
        return {
            base: [shoulder[0], shoulder[1]],
            upper: distance(shoulder, elbow),
            fore: distance(elbow, wrist),
            // Direction of the stretched arm at 0.
            zero: Math.atan2(wrist[1] - shoulder[1], wrist[0] - shoulder[0]),
            // Direction of the X axis of the tool plate at 0.
            plateZero: Math.atan2(plate[1], plate[0]),
            tipHeight: poses.pen_tip.position[2],
            // The stroke moves the tip by its axis, which points down.
            strokeAxis: robot.jointByName.stroke.axis[2],
            paperCenter: [paper.position[0], paper.position[1]],
            paperHeight: paper.position[2] + sheet.geometry.size[2] / 2,
            paperSize: [sheet.geometry.size[0], sheet.geometry.size[1]]
        };
    }

    // Shoulder and elbow angle that put the pen over (x, y). `elbow` is +1
    // or -1 and chooses the side to which the elbow bends.
    function inverse(arm, x, y, elbow) {
        const dx = x - arm.base[0];
        const dy = y - arm.base[1];
        const cosine = (dx * dx + dy * dy - arm.upper * arm.upper - arm.fore * arm.fore) / (2 * arm.upper * arm.fore);
        if (Math.abs(cosine) > 1) {
            throw new Error('The pen cannot reach (' + x.toFixed(3) + ', ' + y.toFixed(3) + ').');
        }
        const bend = elbow * Math.acos(cosine);
        return {
            shoulder: Math.atan2(dy, dx) - Math.atan2(arm.fore * Math.sin(bend), arm.upper + arm.fore * Math.cos(bend)) - arm.zero,
            elbow: bend
        };
    }

    // Position of the pen for joint angles, as a check of `inverse`.
    function forward(arm, shoulder, elbow) {
        const first = shoulder + arm.zero;
        return [arm.base[0] + arm.upper * Math.cos(first) + arm.fore * Math.cos(first + elbow),
            arm.base[1] + arm.upper * Math.sin(first) + arm.fore * Math.sin(first + elbow)];
    }

    // The joint positions over time that write `text` on the paper of the
    // robot. The text is centred on the paper. It runs along +Y and its top
    // points to -X: seen from in front of the robot it stands upright.
    // settings: those of plan(), without park, and
    //   height (of an "h"), approach (seconds from the rest pose to the first
    //   stroke), elbow (+1 or -1), yaw (direction that the tool plate keeps),
    //   parkOffset ([x, y] from the centre of the paper).
    // joints(time) gives { shoulder, elbow, stroke, tool_rotation }.
    function program(robot, text, settings) {
        const arm = geometry(robot);
        const letters = strokes(text, settings.height);
        const path = letters.strokes.map(function (stroke) {
            return stroke.map(function (point) {
                return [arm.paperCenter[0] - point[1], arm.paperCenter[1] + point[0]];
            });
        });
        const motion = plan(path, Object.assign({}, settings, {
            park: [arm.paperCenter[0] + settings.parkOffset[0], arm.paperCenter[1] + settings.parkOffset[1]]
        }));

        function pose(tip) {
            const angles = inverse(arm, tip.x, tip.y, settings.elbow);
            return {
                shoulder: angles.shoulder,
                elbow: angles.elbow,
                stroke: (arm.paperHeight + tip.height - arm.tipHeight) / arm.strokeAxis,
                // The tool plate keeps its direction while the arm turns.
                tool_rotation: settings.yaw - arm.plateZero - angles.shoulder - angles.elbow
            };
        }

        const first = pose(motion.tip(0));
        function joints(time) {
            if (time < settings.approach) {
                // From the rest pose, every joint moves to its first position.
                const blend = smootherstep(time / settings.approach);
                const result = {};
                for (const name of Object.keys(first)) {
                    result[name] = first[name] * blend;
                }
                return result;
            }
            return pose(motion.tip(time - settings.approach));
        }

        return {
            duration: settings.approach + motion.duration,
            joints: joints,
            // The pen tip over the paper, from the end of the approach.
            tip: function (time) { return motion.tip(time - settings.approach); },
            strokes: path,
            arm: arm
        };
    }

    return Object.freeze({
        strokes: strokes,
        runs: runs,
        plan: plan,
        geometry: geometry,
        inverse: inverse,
        forward: forward,
        program: program
    });
})();
