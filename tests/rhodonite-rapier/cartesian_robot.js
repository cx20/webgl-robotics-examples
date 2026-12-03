// Run from the Rhodonite + Rapier Cartesian Robot page's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page.
export function runCartesianRobotTests() {
    const s = window.sample;
    const results = [];
    const P = CartesianPrograms;
    const HOME = s.MACHINE.home;
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    // Fixed physics ticks; stops early when `inspect` returns true, and
    // returns the time that passed.
    function advance(seconds, inspect) {
        return s.advanceFixed(seconds, inspect);
    }
    function input(id, value) {
        const element = document.getElementById(id);
        element.value = value;
        element.dispatchEvent(new Event(element.tagName === 'SELECT' ? 'change' : 'input', { bubbles: true }));
    }
    // A fresh scene without the Auto Demo.
    function resetForTest() {
        s.resetSimulation();
        s.setDemo(false);
        s.setPhysicsShapes(false);
    }
    // Runs until the program has ended.
    function finish(seconds, inspect) {
        return advance(seconds, function () {
            if (inspect) {
                inspect();
            }
            return s.run.state !== 'RUNNING';
        });
    }
    function stageIndex(key) {
        return P.stages.findIndex(function (stage) { return stage.key === key; });
    }
    // Runs one run of a stage to its end and returns what it did.
    function runOf(key, index, inspect) {
        check(s.runStageRun(stageIndex(key), index), 'A program of the demo has mistakes.', s.programErrors);
        finish(120, inspect);
        advance(0.5);
        return s.run.result;
    }
    function parse(text, start) {
        return GCode.parse(text, s.MACHINE, start || HOME);
    }
    function planOf(text, start) {
        const parsed = parse(text, start);
        check(parsed.errors.length === 0, 'A program for a test has mistakes.', parsed.errors);
        return MotionPlanner.plan(parsed.blocks, s.MACHINE, start || HOME);
    }
    // Largest share of the speed and of the acceleration of an axis that a
    // plan uses, sampled at the physics step, and how often the tool stands
    // still between two moves.
    function shares(plan) {
        let previous = plan.at(0).position;
        let previousRate = [0, 0, 0];
        let speed = 0;
        let acceleration = 0;
        for (let step = 1; step * s.TIME_STEP <= plan.duration + 2 * s.TIME_STEP; step++) {
            const position = plan.at(step * s.TIME_STEP).position;
            const rate = position.map(function (value, index) { return (value - previous[index]) / s.TIME_STEP; });
            s.MACHINE.axes.forEach(function (axis, index) {
                speed = Math.max(speed, Math.abs(rate[index]) / axis.speed);
                acceleration = Math.max(acceleration, Math.abs(rate[index] - previousRate[index]) / s.TIME_STEP / axis.acceleration);
            });
            previous = position;
            previousRate = rate;
        }
        return { speed: speed, acceleration: acceleration };
    }
    // Rapier counts its bodies, colliders and joints; the page counts its
    // render entities and the wireframes of the physics shapes.
    function counts() {
        return s.counts();
    }
    // Opacity of the sheet at a point of the machine (m), 0 to 255.
    function sheetAlpha(point) {
        const pixel = s.sheetPixel(point);
        return s.sheet.context.getImageData(Math.round(pixel[0]), Math.round(pixel[1]), 1, 1).data[3];
    }

    // The texel of the GPU texture of the sheet at a point of the machine,
    // read back through a framebuffer (WebGL 2 only), or null.
    function textureTexel(point) {
        if (s.renderer === 'WebGPU') {
            return null;
        }
        const pixel = s.sheetPixel(point).map(Math.round);
        const gl = document.getElementById('c').getContext('webgl2');
        const previous = gl.getParameter(gl.FRAMEBUFFER_BINDING);
        const framebuffer = gl.createFramebuffer();
        gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
        gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D,
            s.app.engine.webglResourceRepository.getWebGLResource(s.sheet.texture._textureResourceUid), 0);
        const texel = new Uint8Array(4);
        gl.readPixels(pixel[0], pixel[1], 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, texel);
        gl.bindFramebuffer(gl.FRAMEBUFFER, previous);
        gl.deleteFramebuffer(framebuffer);
        return Array.from(texel);
    }

    s.stopLoop();
    try {
        // The page loads the pinned Rhodonite and Rapier.
        {
            const imports = JSON.parse(document.querySelector('script[type="importmap"]').textContent).imports;
            check(imports.rhodonite.includes('rhodonite@' + s.RHODONITE_VERSION + '/') &&
                imports.rapier3d.includes('rapier3d-compat@' + s.RAPIER_VERSION + '/') &&
                document.getElementById('status').textContent.startsWith(s.renderer + ' | Rhodonite ' + s.RHODONITE_VERSION),
            'Rhodonite and Rapier are not pinned to the requested versions.', imports);
            results.push({ test: 'Pinned renderer and physics', renderer: s.renderer, rhodonite: s.RHODONITE_VERSION,
                rapier: s.RAPIER_VERSION });
        }

        // G-code: what is read, and the mistakes that are reported.
        {
            const parsed = parse([
                '(a comment) n10 g0 x100 y50 z5 ; another one',
                'M3',
                'G1 X200 F6000',
                'Y150',
                'G3 X150 Y200 I-50 J0',
                'G2 X150 Y200 I0 J-20 F3000',
                'G4 P0.5',
                'G64 P0.2',
                'G61',
                'M5 G0 Z10',
                'M30',
                'G1 X9999'
            ].join('\n'));
            const ops = parsed.blocks.map(function (block) { return block.op; }).join();
            const arc = parsed.blocks[4];
            const circle = parsed.blocks[5];
            check(parsed.errors.length === 0 && ops === 'rapid,valve,line,line,arc,arc,dwell,mode,mode,valve,rapid',
                'The program was not read.', [parsed.errors, ops]);
            check(parsed.blocks[0].line === 1 && parsed.blocks[0].to.join() === '0.1,0.05,0.005' &&
                parsed.blocks[0].from.join() === HOME.join() && parsed.blocks[1].on === true &&
                Math.abs(parsed.blocks[2].feed - 0.1) < 1e-12 && parsed.blocks[3].feed === parsed.blocks[2].feed &&
                parsed.blocks[3].to.join() === '0.2,0.15,0.005' && parsed.blocks[3].line === 4,
            'Positions, feed or line numbers are wrong.', parsed.blocks.slice(0, 4));
            check(!arc.clockwise && Math.abs(arc.radius - 0.05) < 1e-12 && Math.abs(arc.sweep - Math.PI / 2) < 1e-9 &&
                Math.abs(arc.center[0] - 0.15) < 1e-12 && Math.abs(arc.center[1] - 0.15) < 1e-12 &&
                circle.clockwise && Math.abs(circle.sweep - 2 * Math.PI) < 1e-12 && Math.abs(circle.radius - 0.02) < 1e-12 &&
                Math.abs(circle.feed - 0.05) < 1e-12, 'The arcs are wrong.', [arc, circle]);
            check(parsed.blocks[6].seconds === 0.5 && !parsed.blocks[7].exact && Math.abs(parsed.blocks[7].tolerance - 0.0002) < 1e-12 &&
                parsed.blocks[8].exact && parsed.blocks[9].on === false && parsed.blocks[10].to[2] === 0.01 &&
                parsed.end.join() === '0.15,0.2,0.01', 'Dwell, modes or the end of the program are wrong.');
            const mistakes = [
                ['G91', 'G91 is not read'],
                ['G0 X10 @', '"@" is not a word of a letter and a number'],
                ['G2 X10 Y10 R5 F100', 'An arc with R is not read; give its centre with I and J'],
                ['G0 X650', 'X650 is beyond the travel of 0 to 600 mm'],
                ['G0 Z-1', 'Z-1 is beyond the travel of 0 to 120 mm'],
                ['G1 X10', 'No feed F is set for this move'],
                ['G1 X10 F0', 'The feed F has to be more than 0'],
                ['G2 X310 Y200 F600', 'An arc needs its centre: I and J from the start of the arc'],
                ['G2 X320 Y200 I5 J0 F600', 'The end of the arc is not on its circle: 5 mm from the centre at the start and 15 mm at the end'],
                ['G2 X300 Y200 I0 J250 F600', 'The arc leaves the travel: it reaches Y700'],
                ['G2 X310 Y210 Z5 I10 J0 F600', 'An arc cannot change Z'],
                ['G0 G1 X10 F100', 'Two motion codes in one line'],
                ['G4', 'G4 needs the time P in seconds'],
                ['G4 G64 P1', 'P belongs to G4 and to G64; they need a line each'],
                ['M8', 'M8 is not read'],
                ['G0 X1 X2', 'X is given twice'],
                ['G0 A5', 'The word A is not read']
            ];
            for (const mistake of mistakes) {
                const bad = parse('G0 Z10\n' + mistake[0]);
                check(bad.errors.length === 1 && bad.errors[0].line === 2 && bad.errors[0].message === mistake[1],
                    'A mistake is not reported as it should be.', [mistake[0], bad.errors]);
            }
            const first = parse('X10');
            check(first.errors.length === 1 && first.errors[0].message === 'No G0, G1, G2 or G3 says how to move there',
                'Coordinates without a motion code are not reported.', first.errors);
            const several = parse('G5\nG0 X10\nG0 X-5\nM7');
            check(several.errors.map(function (error) { return error.line; }).join() === '1,3,4' && several.blocks.length === 1,
                'Not every mistake of a program is reported.', several.errors);
            // The programs of the demo have no mistakes.
            let lines = 0;
            for (const stage of P.stages) {
                for (const entry of stage.runs) {
                    const read = parse(entry.text);
                    check(read.errors.length === 0 && read.blocks.length > 2, 'A program of the demo has mistakes.',
                        [entry.label, read.errors]);
                    lines += entry.text.trim().split('\n').length;
                }
            }
            results.push({ test: 'G-code', mistakes: mistakes.length, demoLines: lines });
        }

        // Plans: trapezoids, rapid moves, lines, arcs and corners.
        {
            const long = MotionPlanner.trapezoid(0.5, 0, 0, 0.5, 4);
            const short = MotionPlanner.trapezoid(0.02, 0, 0, 0.5, 4);
            check(Math.abs(long.duration - (0.5 / 0.5 + 0.5 / 4)) < 1e-12 && long.top === 0.5 &&
                Math.abs(short.duration - 2 * Math.sqrt(0.02 / 4)) < 1e-12 && Math.abs(short.top - Math.sqrt(0.02 * 4)) < 1e-12 &&
                long.at(0).way === 0 && Math.abs(long.at(long.duration).way - 0.5) < 1e-12 && long.at(0.5).speed === 0.5 &&
                Math.abs(long.at(0.05).speed - 0.2) < 1e-12 && Math.abs(long.at(long.duration - 0.05).speed - 0.2) < 1e-12,
            'The trapezoid of speed is wrong.', [long.duration, short.duration, short.top]);
            const passing = MotionPlanner.trapezoid(0.1, 0.2, 0.1, 0.3, 2);
            check(Math.abs(passing.at(0).speed - 0.2) < 1e-12 && Math.abs(passing.at(passing.duration).speed - 0.1) < 1e-12 &&
                Math.abs(passing.at(passing.duration).way - 0.1) < 1e-12 && passing.top === 0.3,
            'A trapezoid between two speeds is wrong.');
            // Rapid: X and Y run their own trapezoids, so Y arrives first.
            const rapid = planOf('G0 X550 Y340', [0.05, 0.06, 0.001]);
            const timeX = 0.5 / 0.5 + 0.5 / 4;
            const timeY = 0.28 / 0.5 + 0.5 / 3;
            const middle = rapid.at(timeY + 0.01);
            check(Math.abs(rapid.duration - timeX) < 1e-12 && Math.abs(middle.position[1] - 0.34) < 1e-12 &&
                middle.position[0] < 0.5 && middle.kind === 'rapid' && rapid.at(timeX).done &&
                rapid.end.join() === '0.55,0.34,0.001' && rapid.paths.length === 1 && rapid.paths[0].rapid,
            'A rapid move does not run every axis at its own speed.', [rapid.duration, middle]);
            // Line: the axes move together, inside the slowest of them.
            const line = planOf('G1 X50 Y60 F30000', [0.55, 0.34, 0.001]);
            const length = Math.hypot(0.5, 0.28);
            const along = Math.min(4 / (0.5 / length), 3 / (0.28 / length));
            const half = line.at(line.duration / 2);
            check(Math.abs(line.duration - (length / 0.5 + 0.5 / along)) < 1e-9 && Math.abs(half.position[0] - 0.3) < 1e-9 &&
                Math.abs(half.position[1] - 0.2) < 1e-9 && half.cruise && half.speed === 0.5 &&
                MotionPlanner.distanceToPaths(line.paths, line.at(0.4).position) < 1e-12,
            'A line is not planned as it should be.', [line.duration, half]);
            // A feed above what the axes can do is cut down.
            const fast = planOf('G1 X550 F90000', [0.05, 0.2, 0.001]);
            check(fast.at(fast.duration / 2).speed === 0.5, 'A line is faster than its axis.');
            // Arc: slow enough for the acceleration toward its centre.
            const hole = planOf('G2 X218 Y200 I-18 J0 F15000', [0.218, 0.2, 0.001]);
            const limit = Math.sqrt(MotionPlanner.ARC_SHARE * 3 * 0.018);
            const quarter = hole.at(hole.duration / 4);
            check(Math.abs(hole.at(hole.duration / 2).speed - limit) < 1e-9 && limit < 0.25 &&
                Math.abs(Math.hypot(quarter.position[0] - 0.2, quarter.position[1] - 0.2) - 0.018) < 1e-12 &&
                quarter.position[1] < 0.2 && Math.abs(quarter.center[0] - 0.2) < 1e-12 && Math.abs(quarter.radius - 0.018) < 1e-12 &&
                hole.end.join() === '0.218,0.2,0.001', 'An arc is not planned as it should be.', [limit, quarter]);
            // Corners: a stop at each (G61), or rounded within the tolerance (G64).
            const square = function (mode) {
                return planOf(mode + '\nG1 X200 Y100 F18000\nX200 Y200\nX100 Y200\nX100 Y100', [0.1, 0.1, 0.001]);
            };
            const stopped = square('G61');
            const rounded = square('G64 P2');
            const cornerTime = MotionPlanner.trapezoid(0.1, 0, 0, 0.3, 4).duration;
            let farthest = 0;
            let slowest = Infinity;
            for (let time = 0.2; time < rounded.duration - 0.2; time += s.TIME_STEP) {
                const state = rounded.at(time);
                farthest = Math.max(farthest, MotionPlanner.distanceToPaths(rounded.paths, state.position));
                slowest = Math.min(slowest, state.speed);
            }
            check(stopped.at(cornerTime).speed < 1e-9 && Math.abs(stopped.at(cornerTime).position[0] - 0.2) < 1e-9 &&
                MotionPlanner.distanceToPaths(stopped.paths, stopped.at(cornerTime + 0.1).position) < 1e-12 &&
                Math.abs(rounded.duration - stopped.duration) < 0.1 && Math.abs(farthest - 0.002) < 2e-5 && slowest > 0.05 &&
                rounded.end.join() === stopped.end.join(),
            'Corners are not planned as they should be.', [stopped.duration, rounded.duration, farthest, slowest]);
            // Valve, lines of the text and dwell.
            const timed = planOf('G0 X310\nM3\nG1 X320 F600\nG4 P0.5\nG1 X330\nM5\nG0 X340');
            const feedTime = 0.01 / 0.01 + 0.01 / 4;
            const rapidTime = 2 * Math.sqrt(0.01 / 4);
            check(Math.abs(timed.duration - (2 * rapidTime + 2 * feedTime + 0.5)) < 1e-9 &&
                !timed.at(rapidTime / 2).valve && timed.at(rapidTime / 2).line === 1 &&
                timed.at(rapidTime + 0.5).valve && timed.at(rapidTime + 0.5).line === 3 &&
                timed.at(rapidTime + feedTime + 0.25).kind === 'dwell' && timed.at(rapidTime + feedTime + 0.25).valve &&
                timed.at(rapidTime + feedTime + 0.25).line === 4 && !timed.at(timed.duration - 0.01).valve &&
                timed.at(timed.duration - 0.01).line === 7 && timed.at(timed.duration + 1).done &&
                timed.paths.map(function (path) { return path.valve; }).join() === 'false,true,true,false',
            'Valve, line numbers or dwell are wrong.', timed.duration);
            // Every program of the demo stays inside the speed and the acceleration of every axis.
            let worstSpeed = 0;
            let worstAcceleration = 0;
            for (const stage of P.stages) {
                let position = HOME;
                for (const entry of stage.runs) {
                    const plan = planOf(entry.text, position);
                    const share = shares(plan);
                    check(share.speed <= 1 + 1e-6 && share.acceleration <= 1.02, 'A plan asks more of an axis than it has.',
                        [entry.label, share]);
                    worstSpeed = Math.max(worstSpeed, share.speed);
                    worstAcceleration = Math.max(worstAcceleration, share.acceleration);
                    position = plan.end;
                }
            }
            results.push({ test: 'Plans', rapidSeconds: rapid.duration, lineSeconds: line.duration, holeSpeed: limit,
                squareStopped: stopped.duration, squareRounded: rounded.duration, worstSpeed: worstSpeed,
                worstAcceleration: worstAcceleration });
        }

        // The machine at rest, and every axis in its direction.
        {
            resetForTest();
            advance(2);
            const measured = s.measuredPosition();
            const tip = s.physicalTip();
            check(measured.every(function (value, index) { return Math.abs(value - HOME[index]) < 0.00002; }) &&
                tip.every(function (value, index) { return Math.abs(value - HOME[index]) < 0.0003; }),
            'The machine does not rest at its home position.', [measured, tip]);
            const masses = s.robot.bodies.map(function (body) { return body.body.mass(); });
            check(Math.abs(masses[1] - 6) < 1e-5 && Math.abs(masses[2] - 2) < 1e-5 && Math.abs(masses[3] - 1) < 1e-5,
                'The masses of the machine are wrong.', masses);
            let worstTip = 0;
            for (const target of [[50, 350, 100], [550, 30, 2], [0, 0, 0], [600, 400, 120]]) {
                check(s.startProgram('G0 X' + target[0] + ' Y' + target[1] + ' Z' + target[2], { label: 'Test' }),
                    'A rapid move was refused.', s.programErrors);
                finish(10);
                advance(0.5);
                const reached = s.physicalTip();
                // The scene of Rhodonite and Rapier is the mirror image of
                // that of Babylon.js in Z; mirrored back, X is x, Y is z and Z
                // is the height above the plate, as in the Babylon.js sample.
                const position = s.robot.slide.body.translation();
                const nozzle = { x: position.x, y: position.y - s.SLIDE.height / 2 - s.SLIDE.nozzle, z: -position.z };
                check(s.run.state === 'DONE' && Math.abs(nozzle.x - (target[0] * s.MM - 0.3)) < 0.0005 &&
                    Math.abs(nozzle.z - (target[1] * s.MM - 0.2)) < 0.0005 && Math.abs(nozzle.y - (s.PLATE_TOP + target[2] * s.MM)) < 0.0005,
                'An axis does not move in its direction.', [target, nozzle]);
                reached.forEach(function (value, index) {
                    worstTip = Math.max(worstTip, Math.abs(value - target[index] * s.MM));
                });
            }
            check(worstTip < 0.0004, 'The tool point is not where the axes put it.', worstTip);
            results.push({ test: 'Machine at rest and axes', restError: Math.max.apply(null, measured.map(function (value, index) {
                return Math.abs(value - HOME[index]);
            })), worstTip: worstTip, masses: masses.slice(1) });
        }

        // Show Physics Shapes draws every Rapier collider as the wireframe of a
        // box of its size, at its place, and every body has colliders of its
        // size: the bed with its rails and plate, the bridge with its
        // uprights, the carriage and the slide.
        {
            resetForTest();
            s.startProgram('G0 X120 Y300 Z60', { label: 'Test' });
            finish(10);
            s.setPhysicsShapes(true);
            s.syncVisuals();
            const Rn = s.app.Rn;
            const sizes = [[s.BED.width, s.BED.height + s.RAIL.height, s.BED.depth],
                [s.BRIDGE.beam.length, s.BRIDGE.upright.height, s.BRIDGE.upright.depth],
                [s.CARRIAGE.width, s.CARRIAGE.height, s.CARRIAGE.depth], [s.SLIDE.width, s.SLIDE.height, s.SLIDE.depth]];
            const union = function (list) {
                return list.reduce(function (sum, box) {
                    return [Math.min(sum[0], box[0]), Math.min(sum[1], box[1]), Math.min(sum[2], box[2]),
                        Math.max(sum[3], box[3]), Math.max(sum[4], box[4]), Math.max(sum[5], box[5])];
                }, [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity]);
            };
            // The bounds of a collider: the bodies are not turned.
            const colliderBounds = function (collider) {
                const position = collider.translation();
                const half = collider.halfExtents();
                return [position.x - half.x, position.y - half.y, position.z - half.z,
                    position.x + half.x, position.y + half.y, position.z + half.z];
            };
            const wireframes = function () {
                const list = [];
                for (const entity of s.app.renderPass.entities) {
                    const component = entity.getMesh && entity.getMesh();
                    const primitive = component && component.mesh && component.mesh.primitives[0];
                    const node = entity.getSceneGraph();
                    if (!primitive || primitive.primitiveMode !== Rn.PrimitiveMode.Lines || !node.isVisible) {
                        continue;
                    }
                    const box = node.worldMergedAABB;
                    list.push([box.minPoint.x, box.minPoint.y, box.minPoint.z, box.maxPoint.x, box.maxPoint.y, box.maxPoint.z]);
                }
                return list;
            };
            const drawn = wireframes();
            let smallestRatio = 1;
            let largestRatio = 1;
            let largestDifference = 0;
            let colliders = 0;
            s.robot.bodies.forEach(function (body, at) {
                const bounds = body.colliders.map(colliderBounds);
                colliders += bounds.length;
                // Each collider has the wireframe that is nearest to it within 2 mm.
                const nearest = bounds.map(function (shape) {
                    let best = null;
                    let distance = Infinity;
                    for (const lines of drawn) {
                        const difference = Math.max.apply(null, lines.map(function (value, index) {
                            return Math.abs(value - shape[index]);
                        }));
                        if (difference < distance) {
                            distance = difference;
                            best = lines;
                        }
                    }
                    largestDifference = Math.max(largestDifference, distance);
                    return best;
                });
                const shape = union(bounds);
                const lines = union(nearest);
                sizes[at].forEach(function (expected, offset) {
                    const ratio = (shape[offset + 3] - shape[offset]) / expected;
                    const drawnRatio = (lines[offset + 3] - lines[offset]) / expected;
                    check(ratio > 0.999 && ratio < 1.001 && drawnRatio > 0.999 && drawnRatio < 1.11,
                        'A body does not have colliders and wireframes of its size.', [at, offset, ratio, drawnRatio]);
                    smallestRatio = Math.min(smallestRatio, ratio, drawnRatio);
                    largestRatio = Math.max(largestRatio, ratio, drawnRatio);
                });
            });
            // A wireframe is drawn 1 mm outside its box.
            check(colliders === 9 && drawn.length === 9 && largestDifference < 0.0015 && s.counts().colliders === 9,
                'Not every collider has a wireframe at its place.', [colliders, drawn.length, largestDifference]);
            const toggle = document.getElementById('shapes');
            toggle.checked = false;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(wireframes().length === 0 && !s.shapesVisible, 'The physics shapes were not hidden.');
            toggle.checked = true;
            toggle.dispatchEvent(new Event('change', { bubbles: true }));
            check(wireframes().length === 9, 'The physics shapes were not shown again.');
            s.setPhysicsShapes(false);
            results.push({ test: 'Physics shapes', bodies: 4, colliders: colliders, smallestRatio: smallestRatio,
                largestRatio: largestRatio, largestDifferenceMillimeters: largestDifference * 1000 });
        }

        // Stage 1: a rapid move has a bend, a line is straight.
        {
            resetForTest();
            advance(1);
            let lowest = Infinity;
            let highest = -Infinity;
            const rapid = runOf('rapid', 0, function () {
                if (s.sheet.down) {
                    lowest = Math.min(lowest, s.physicalTip()[2]);
                    highest = Math.max(highest, s.physicalTip()[2]);
                }
            });
            const bend = s.sheet.strokes[0].points.slice();
            const line = runOf('rapid', 1);
            check(rapid.state === 'DONE' && line.state === 'DONE' && rapid.offLine > 0.08 && line.offLine < 0.0002 &&
                Math.abs(rapid.drawSeconds - 1.125) < 0.02 && Math.abs(line.drawSeconds - 1.2552) < 0.02 &&
                rapid.following < 0.0003 && line.following < 0.0003 && line.contour < 0.0003,
            'The rapid move and the line are not what they should be.', [rapid, line]);
            // The tool draws 1 mm above the plate, from X50 Y60 to X550 Y340 and back.
            check(Math.abs(lowest - 0.001) < 0.0003 && Math.abs(highest - 0.001) < 0.0003 && s.sheet.strokes.length === 2 &&
                Math.hypot(bend[0][0] - 0.05, bend[0][1] - 0.06) < 0.0005 &&
                Math.hypot(bend[bend.length - 1][0] - 0.55, bend[bend.length - 1][1] - 0.34) < 0.0005 &&
                s.sheet.strokes[0].color !== s.sheet.strokes[1].color, 'The drawn lines are not where they should be.',
            [lowest, highest, bend[0], bend[bend.length - 1]]);
            // The sheet shows the lines: ink on them, the programmed path, and nothing beside them.
            s.updateReadouts();
            check(sheetAlpha([0.3, 0.2]) > 200 && sheetAlpha(bend[Math.floor(bend.length / 2)]) > 200 &&
                sheetAlpha([0.3, 0.26]) === 0 && sheetAlpha([0.05, 0.3]) === 0, 'The sheet does not show the drawn lines.');
            // The texture of Rhodonite has every pixel of the canvas that changed.
            const onLine = textureTexel([0.3, 0.2]);
            const onBend = textureTexel(bend[Math.floor(bend.length / 2)]);
            const beside = textureTexel([0.3, 0.26]);
            check(s.sheet.dirty === null && s.sheet.uploads > 0 &&
                (onLine === null || onLine[3] > 200 && onBend[3] > 200 && beside[3] === 0),
            'The texture on the plate does not show the drawn lines.', [s.sheet.uploads, onLine, onBend, beside]);
            check(document.getElementById('results').textContent ===
                'G0, every axis at its own speed: drawn in ' + rapid.drawSeconds.toFixed(2) + ' s, up to ' +
                (rapid.offLine * 1000).toFixed(1) + ' mm beside the straight line\nG1, the axes move together: drawn in ' +
                line.drawSeconds.toFixed(2) + ' s, up to ' + (line.offLine * 1000).toFixed(2) + ' mm beside the straight line',
            'The readout does not show the runs.', document.getElementById('results').textContent);
            results.push({ test: 'Rapid move and line', rapidSeconds: rapid.drawSeconds, lineSeconds: line.drawSeconds,
                rapidOffLine: rapid.offLine, lineOffLine: line.offLine, following: Math.max(rapid.following, line.following),
                textureAlpha: onLine && [onLine[3], onBend[3], beside[3]] });
        }

        // Stage 2: a circle of 24 lines, with a stop at every corner and as a continuous path.
        {
            resetForTest();
            advance(1);
            let stops = 0;
            let moving = false;
            const stopped = runOf('corners', 0, function () {
                if (s.sheet.down && s.toolSpeed < 0.015 && moving) {
                    stops++;
                    moving = false;
                } else if (s.toolSpeed > 0.05) {
                    moving = true;
                }
            });
            let slowest = Infinity;
            let drawn = 0;
            const continuous = runOf('corners', 1, function () {
                if (s.sheet.down) {
                    drawn += s.TIME_STEP;
                    if (drawn > 0.3 && s.run.target.kind === 'feed' && s.run.target.speed > 0.29) {
                        slowest = Math.min(slowest, s.toolSpeed);
                    }
                }
            });
            check(stopped.state === 'DONE' && continuous.state === 'DONE' && stops >= 22 && stops <= 25 &&
                continuous.drawSeconds < 0.6 * stopped.drawSeconds && stopped.contour < 0.0003 &&
                continuous.contour > 0.0003 && continuous.contour < 0.001 && slowest > 0.27 && s.sheet.strokes.length === 2,
            'The corners are not passed as they should be.', [stopped, continuous, stops, slowest]);
            results.push({ test: 'Corners', stoppedSeconds: stopped.drawSeconds, continuousSeconds: continuous.drawSeconds,
                stops: stops, stoppedContour: stopped.contour, continuousContour: continuous.contour, slowest: slowest });
        }

        // Stage 3: the circle test. Without feed-forward an axis lags, and the circle is smaller.
        {
            resetForTest();
            advance(1);
            const lagging = runOf('circle', 0);
            const lag = s.run.following.slice();
            const following = runOf('circle', 1);
            // A servo that only follows the position error turns a circle of the angular speed w into one of the radius
            // R * g / |exp(i w dt) - 1 + g|, with g = gain * dt.
            const speed = Math.min(P.CIRCLE.feed * s.MM / 60, Math.sqrt(MotionPlanner.ARC_SHARE * 3 * P.CIRCLE.radius * s.MM));
            const turn = speed / (P.CIRCLE.radius * s.MM) * s.TIME_STEP;
            const share = s.MACHINE.gain * s.TIME_STEP;
            const expected = P.CIRCLE.radius * s.MM * share / Math.hypot(Math.cos(turn) - 1 + share, Math.sin(turn));
            check(lagging.state === 'DONE' && following.state === 'DONE' && Math.abs(lagging.axisRadiusMin - expected) < 0.00002 &&
                Math.abs(lagging.axisRadius - expected) < 0.00015 && Math.abs(lagging.radius - lagging.axisRadius) < 0.0001 &&
                Math.abs(following.axisRadius - 0.06) < 0.00002 && Math.abs(following.radius - 0.06) < 0.0001 &&
                lag[0] > 0.014 && lag[0] < s.MACHINE.followingLimit && following.following < 0.0002 &&
                document.getElementById('feed-forward').checked && s.feedForward,
            'The circle test does not show the lag of the axes.', [lagging, following, expected, lag]);
            results.push({ test: 'Circle test', expectedRadius: expected, radiusWithout: lagging.axisRadiusMin,
                toolRadiusWithout: lagging.radius, radiusWith: following.axisRadius, toolRadiusWith: following.radius,
                lagWithout: lag[0], lagWith: following.following });
        }

        // Stage 4: the gasket.
        {
            resetForTest();
            advance(1);
            const speeds = {};
            const gasket = runOf('gasket', 0, function () {
                if (s.sheet.down && s.run.target.cruise) {
                    speeds[s.run.line] = s.run.target.speed;
                }
            });
            const hole = Math.sqrt(MotionPlanner.ARC_SHARE * 3 * 0.018);
            check(gasket.state === 'DONE' && gasket.contour < 0.0003 && gasket.following < 0.0003 && s.sheet.strokes.length === 4 &&
                speeds[8] === 0.25 && speeds[9] === 0.25 && speeds[22] === 0.25 && Math.abs(speeds[29] - hole) < 1e-9 &&
                Math.abs(speeds[35] - hole) < 1e-9,
            'The gasket is not drawn as it should be.', [gasket, speeds]);
            // Every drawn line ends where it began.
            s.sheet.strokes.forEach(function (stroke) {
                const first = stroke.points[0];
                const last = stroke.points[stroke.points.length - 1];
                check(Math.hypot(first[0] - last[0], first[1] - last[1]) < 0.001, 'A line of the gasket is not closed.', [first, last]);
            });
            results.push({ test: 'Gasket', seconds: gasket.seconds, drawSeconds: gasket.drawSeconds, contour: gasket.contour,
                following: gasket.following, holeSpeed: hole });
        }

        // Stage 5: a motor that is too weak, and the alarm.
        {
            resetForTest();
            advance(1);
            const weak = runOf('alarm', 0);
            const held = s.commandPosition();
            advance(2);
            check(weak.state === 'ALARM' && s.run.line === 3 && weak.following > s.MACHINE.followingLimit && weak.seconds < 1 &&
                s.message.startsWith('Alarm, as it should be: the Y axis is ') && s.message.includes('behind its command in line 3') &&
                s.stats.alarms === 0 && s.robot.axes[1].effort === 10 && s.toolSpeed < 0.002 &&
                s.commandPosition().join() === held.join() &&
                Math.abs(s.measuredPosition()[1] - held[1]) < 0.001 && document.getElementById('effort-y').value === '10',
            'The weak motor did not end in an alarm.', [weak, s.message]);
            // By hand the machine has its own motor again, and the same program runs.
            s.setDemo(false);
            const text = P.stages[stageIndex('alarm')].runs[0].text;
            check(s.robot.axes[1].effort === 60 && s.startProgram(text, { label: 'Test' }), 'The program was refused.');
            finish(20);
            check(s.run.state === 'DONE' && Math.abs(s.measuredPosition()[1] - 0.36) < 0.0003, 'The strong motor did not run the program.');
            // A weak motor by hand counts as an alarm.
            input('effort-y', 10);
            check(s.robot.axes[1].effort === 10 && document.getElementById('effort-y-value').textContent === '10 N',
                'The force of the Y motor was not set.');
            s.startProgram('G0 Y40', { label: 'Test' });
            finish(20);
            check(s.run.state === 'ALARM' && s.stats.alarms === 1 && s.message.startsWith('Alarm: the Y axis is '),
                'An alarm by hand was not counted.', s.message);
            // 27 N are needed: 30 N are enough.
            input('effort-y', 30);
            s.startProgram('G0 Y360', { label: 'Test' });
            finish(20);
            check(s.run.state === 'DONE', 'A motor of 30 N did not move the bridge.', s.message);
            results.push({ test: 'Alarm', seconds: weak.seconds, behind: weak.following });
        }

        // The editor, the manual moves and Stop Program.
        {
            resetForTest();
            advance(1);
            s.updateReadouts();
            const disabled = function (id) { return document.getElementById(id).disabled; };
            check(!disabled('run') && !disabled('go') && !disabled('program-text') && !disabled('feed-forward') &&
                document.getElementById('program-text').value === P.stages[0].runs[0].text &&
                document.getElementById('demo-stage').textContent === 'Manual', 'The manual controls are not ready.');
            // A text with mistakes is not run, and its mistakes are listed.
            const before = s.commandPosition().join();
            input('program-text', 'G0 Z10\nG0 X650\nG1 Y10\n');
            document.getElementById('run').click();
            advance(0.5);
            s.updateReadouts();
            check(s.run === null && s.programErrors.length === 2 && s.commandPosition().join() === before &&
                !document.getElementById('program-errors').hidden && document.getElementById('program-errors').textContent ===
                'Line 2: X650 is beyond the travel of 0 to 600 mm.\nLine 3: No feed F is set for this move.' &&
                s.message === 'The program has 2 mistakes and was not run.', 'A text with mistakes was run.',
            document.getElementById('program-errors').textContent);
            // A text of one's own runs, and the mistakes are gone.
            input('program-text', 'G0 Z1\nM3\nG1 X350 Y250 F6000\nM5\nG0 Z10\n');
            document.getElementById('run').click();
            finish(20);
            s.updateReadouts();
            check(s.run.state === 'DONE' && document.getElementById('program-errors').hidden && s.sheet.strokes.length === 1 &&
                Math.hypot(s.physicalTip()[0] - 0.35, s.physicalTip()[1] - 0.25) < 0.0005 && s.run.result.contour < 0.0003 &&
                document.getElementById('program-run').textContent === 'Program', 'The text of the editor did not run.',
            [s.run.state, s.physicalTip()]);
            document.getElementById('clear-sheet').click();
            s.updateReadouts();
            check(s.sheet.strokes.length === 0 && sheetAlpha([0.325, 0.225]) === 0, 'Clear Plate did not clear the plate.');
            // Rapid move by hand, and a target beyond the travel.
            input('target-x', 120);
            input('target-y', 80);
            input('target-z', 30);
            document.getElementById('go').click();
            finish(20);
            advance(0.5);
            check(s.run.state === 'DONE' && Math.hypot(s.physicalTip()[0] - 0.12, s.physicalTip()[1] - 0.08, s.physicalTip()[2] - 0.03) < 0.0005,
                'Rapid Move did not move the tool.', s.physicalTip());
            input('target-z', 150);
            document.getElementById('go').click();
            check(s.programErrors.length === 1 && s.programErrors[0].message === 'Z150 is beyond the travel of 0 to 120 mm' &&
                s.run.state === 'DONE', 'A target beyond the travel was not refused.', s.programErrors);
            // A program of the demo, stopped on its way: the tool slows down on its path.
            input('program', '3-0');
            check(document.getElementById('program-text').value === P.stages[3].runs[0].text, 'The program was not shown.');
            document.getElementById('run').click();
            advance(3);
            s.updateReadouts();
            check(s.run.state === 'RUNNING' && s.sheet.down && s.toolSpeed > 0.2 && disabled('go') && disabled('program-text') &&
                document.getElementById('run').textContent === 'Stop Program' &&
                document.getElementById('program-run').textContent === 'Gasket' &&
                document.getElementById('program-line').textContent.startsWith('N' + s.run.line + '  G'),
            'The program of the demo did not run from the editor.');
            document.getElementById('run').click();
            const stopping = finish(5);
            advance(0.5);
            s.updateReadouts();
            check(s.run.state === 'STOPPED' && Math.abs(stopping - s.STOP_SECONDS) < 0.02 && s.toolSpeed < 0.002 &&
                s.run.result.contour < 0.0003 && s.message === 'Stopped in line ' + s.run.line + '.' && !disabled('go') &&
                document.getElementById('run').textContent === 'Run Program', 'Stop Program did not stop the tool on its path.',
            [s.run.state, stopping, s.run.result.contour]);
            // Without feed-forward by hand, the same line is drawn with a lag.
            s.startProgram('G0 Z10\nG0 X100 Y100', { label: 'Test' });
            finish(20);
            document.getElementById('feed-forward').click();
            check(!s.feedForward, 'The feed-forward was not switched off.');
            s.startProgram('G1 X400 F12000', { label: 'Test' });
            finish(20);
            check(s.run.state === 'DONE' && Math.abs(s.run.following[0] - 0.2 / s.MACHINE.gain) < 0.001,
                'An axis without feed-forward does not lag by speed / gain.', s.run.following);
            results.push({ test: 'Editor and manual moves', stopSeconds: stopping, lagWithoutFeedForward: s.run.following[0] });
        }

        // Pause and Step.
        {
            resetForTest();
            s.runStageRun(0, 0);
            advance(1);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const position = s.measuredPosition().join();
            for (let i = 0; i < 30; i++) {
                s.advanceFrame(100);
            }
            check(s.physicsTicks === ticks && s.measuredPosition().join() === position && s.paused &&
                document.getElementById('pause').textContent === 'Resume', 'Pause did not stop the simulation.');
            document.getElementById('step').click();
            check(s.physicsTicks === ticks + 1 && s.paused && s.measuredPosition().join() !== position, 'Step did not advance one tick.');
            document.getElementById('pause').click();
            check(!s.paused, 'Resume did not restore physics.');
            s.setDemo(true);
            s.updateReadouts();
            check(s.autoDemo && s.run.stopping && document.getElementById('run').disabled && document.getElementById('go').disabled,
                'The manual controls work during the Auto Demo.');
            results.push({ test: 'Pause and Step' });
        }

        // Auto Demo: a whole loop and the first run of the next.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const order = [];
            let last = null;
            let loopSeconds = 0;
            let ended = false;
            const seconds = advance(200, function () {
                check(s.robot.bodies.every(function (body) {
                    const position = body.body.translation();
                    return Number.isFinite(position.x + position.y + position.z);
                }),
                    'A body diverged during the Auto Demo.');
                if (s.run && s.run !== last) {
                    last = s.run;
                    order.push(s.run.options.name + s.run.options.index);
                }
                if (s.stats.loops === 1 && !loopSeconds) {
                    loopSeconds = s.physicsTicks * s.TIME_STEP;
                }
                ended = s.stats.loops === 1 && order.length === 9 && s.run.state === 'DONE';
                return ended;
            });
            check(ended && order.join() === 'rapid0,rapid1,corners0,corners1,circle0,circle1,gasket0,alarm0,rapid0' &&
                s.stats.alarms === 0 && s.stats.stages.alarm[0].state === 'ALARM' && s.stats.stages.gasket[0].state === 'DONE' &&
                s.stats.stages.circle.length === 2 && s.feedForward && s.robot.axes[1].effort === 60,
            'The Auto Demo did not run its stages in a loop.', [order, s.stats.alarms, seconds]);
            results.push({ test: 'Auto Demo loop', seconds: seconds, loopSeconds: loopSeconds });
        }

        // The result does not depend on the render frame rate.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                s.resetSimulation();
                s.setPhysicsShapes(false);
                for (let frame = 0; frame < fps * 20; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                const entry = [s.physicsTicks, s.stats.results.length, s.sheet.strokes.length].concat(s.measuredPosition(), s.physicalTip());
                Object.keys(s.stats.stages).forEach(function (key) {
                    s.stats.stages[key].forEach(function (result) { entry.push(result.seconds, result.contour, result.offLine); });
                });
                runs.push(entry);
            }
            const frameError = Math.max.apply(null, runs.map(function (entry) {
                return entry.length === runs[0].length ? Math.max.apply(null, entry.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                })) : Infinity;
            }));
            check(frameError < 1e-9 && runs[0].length >= 15, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', maxDifference: frameError });
        }

        // Ten simulated minutes of Auto Demo.
        {
            s.resetSimulation();
            s.setPhysicsShapes(false);
            const start = JSON.stringify(counts());
            let worstContour = 0;
            let worstFollowing = 0;
            advance(600, function (tick) {
                if (tick % 240 === 0) {
                    check(JSON.stringify(counts()) === start, 'Auto Demo leaked objects.', [start, counts()]);
                    const tip = s.physicalTip();
                    check(tip.every(function (value, index) {
                        return value > -0.001 && value < s.MACHINE.axes[index].travel + 0.001;
                    }), 'The tool left the travel of the machine.', tip);
                }
                if (s.run && s.run.state === 'RUNNING' && s.sheet.down && s.run.options.name !== 'circle' && s.run.target.kind === 'feed') {
                    worstContour = Math.max(worstContour, s.run.contour);
                }
                if (s.run && s.run.options.feedForward !== false && !s.run.options.stage.fails) {
                    worstFollowing = Math.max(worstFollowing, Math.max.apply(null, s.robot.following.map(Math.abs)));
                }
            });
            check(s.stats.loops >= 12 && s.stats.alarms === 0 && worstContour < 0.001 && s.sheet.strokes.length < 10,
                'Auto Demo did not run for ten minutes as intended.', [s.stats.loops, s.stats.alarms, worstContour, s.sheet.strokes.length]);
            results.push({ test: 'Ten simulated minutes', loops: s.stats.loops, alarms: s.stats.alarms, worstContour: worstContour,
                worstFollowingWithFeedForward: worstFollowing });
        }

        // Twenty resets.
        {
            let state = null;
            for (let i = 0; i < 20; i++) {
                s.resetSimulation();
                advance(2);
                // The counts include the wireframes of the physics shapes.
                const now = JSON.stringify(counts());
                state = state || now;
                check(state === now, 'Reset leaked objects.', [i, state, now]);
            }
            s.resetSimulation();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.demoStage === -1 && s.run === null &&
                s.feedForward && s.stats.loops === 0 && s.stats.alarms === 0 && s.stats.results.length === 0 &&
                s.sheet.strokes.length === 0 && s.sheet.paths.length === 0 && s.commandPosition().join() === HOME.join() &&
                s.robot.axes.every(function (axis) { return axis.effort === axis.spec.effort; }) &&
                document.getElementById('demo').checked && document.getElementById('shapes').checked &&
                document.getElementById('paths').checked && document.getElementById('feed-forward').checked &&
                document.getElementById('effort-y').value === '60' && document.getElementById('program').value === '0-0' &&
                document.getElementById('target-x').value === '300' &&
                Math.abs(s.world.gravity.y + s.GRAVITY) < 1e-6, 'Reset did not restore the initial state.');
            results.push({ test: 'Twenty resets', counts: JSON.parse(state) });
        }
        console.table(results);
        return results;
    } finally {
        s.resetSimulation();
        s.startLoop();
    }
}
