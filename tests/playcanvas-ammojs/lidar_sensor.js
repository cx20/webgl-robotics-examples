// Run from the PlayCanvas + Ammo.js LiDAR Sensor sample's browser console; no test framework or build is required.
// Ported from the Babylon.js test; `s` is the window.sample API of the page. Points and poses are left-handed,
// as in the Babylon.js sample.
export function runLidarSensorTests() {
    const s = window.sample;
    const results = [];
    const W = LidarWorld;
    const TIME_STEP = s.TIME_STEP;
    const DEG = s.DEG;
    const AXLE_OFFSET = s.AXLE_OFFSET;
    const FINAL_TOLERANCE = s.FINAL_TOLERANCE;
    const GRID = s.GRID;
    const SCENARIOS = s.SCENARIOS;
    // A ray of Bullet against a convex shape stops within 1 cm of it (btSubsimplexConvexCast ends at a squared
    // distance of 1e-4 m^2). Of the hall only the crate is convex; the other shapes are triangle meshes.
    // Bullet ends a ray cast against a convex shape once the ray is within 1 cm of it
    // (btSubsimplexConvexCast), short of the surface, and now and then sooner.
    const CONVEX_CAST_TOLERANCE = 0.01;
    // The normal of a face of the pillar prism is up to half a face off the normal of the cylinder.
    const PRISM_NORMAL_TOLERANCE = Math.sin(Math.PI / 720);
    function check(condition, message, details) {
        if (!condition) {
            throw new Error(message + (details === undefined ? '' : ' ' + JSON.stringify(details)));
        }
    }
    function near(a, b, tolerance) {
        return Math.abs(a - b) <= tolerance;
    }
    function advance(seconds, inspect) {
        let elapsed = seconds;
        for (let i = 0; i < Math.round(seconds / TIME_STEP); i++) {
            s.tick();
            if (inspect && inspect(i) === true) {
                elapsed = (i + 1) * TIME_STEP;
                break;
            }
        }
        s.updateReadouts();
        return elapsed;
    }
    // A fresh scene of a scenario, with the Auto Demo on and nothing drawn of the shapes.
    function resetFor(key) {
        s.scenario = key;
        s.resetSimulation();
        s.setPhysicsShapes(false);
    }
    // Runs the lap of the Auto Demo to its end.
    function lap(inspect) {
        advance(160, function () {
            if (inspect) {
                inspect();
            }
            return s.task.done;
        });
    }
    function odometryError() {
        const pose = s.getPhysicalPose();
        return Math.hypot(pose.x - s.odometry.x, pose.z - s.odometry.z);
    }
    // The centre of the robot disc: the place of the sensor.
    function centre() {
        const pose = s.getPhysicalPose();
        return { x: pose.x - Math.sin(pose.yaw) * AXLE_OFFSET, z: pose.z - Math.cos(pose.yaw) * AXLE_OFFSET };
    }
    function counts() {
        return s.counts();
    }
    function distance3(a, b) {
        return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    s.stopLoop();
    try {
        // The hall as numbers: rays and distances that can be worked out by hand.
        {
            const rack = W.raycast({ x: 0, z: 2 }, 0, 10);
            const pillar = W.raycast({ x: -3, z: -3.3 }, -Math.PI / 2, 10);
            const side = Math.SQRT1_2;
            const corner = W.raycast({ x: 4.5 - side, z: -4.0 + side }, -Math.PI / 4, 10);
            const wall = W.raycast({ x: 0, z: 2 }, 30 * DEG, 10);
            const outline = W.outline(0.025, 10, 75 * DEG);
            const offSurface = Math.max.apply(null, outline.map(function (point) {
                return W.distanceToSurface(point.x, point.z);
            }));
            // Nothing behind the wall across the corner can be seen from the route.
            const hidden = outline.filter(function (point) {
                return (point.x - 4.5) * side - (point.z + 4.0) * side > 0.11;
            }).length;
            check(rack.name === 'rack' && near(rack.distance, 1.6, 1e-9) && near(rack.cosine, 1, 1e-9) &&
                pillar.name === 'pillar' && near(pillar.distance, 2.65, 1e-9) && near(pillar.cosine, 1, 1e-9) &&
                corner.name === 'corner' && near(corner.distance, 0.9, 1e-9) && near(corner.cosine, 1, 1e-9) &&
                wall.name === 'wall-far' && near(wall.distance, 6.5 / Math.cos(30 * DEG), 1e-9) &&
                near(wall.cosine, Math.cos(30 * DEG), 1e-9) &&
                W.raycast({ x: 0, z: 2 }, Math.PI, 1) === null &&
                near(W.distanceToSurface(0, 2), 1.6, 1e-9) && near(W.distanceToSurface(4.9, -2), 0.1, 1e-9) &&
                near(W.distanceToSurface(0, 0), 0.4, 1e-9) && near(W.distanceToSurface(0, -2.5), 0.45, 1e-9) &&
                outline.length > 1500 && offSurface < 1e-9 && hidden === 0,
            'The geometry of the hall is wrong.', [rack, pillar, corner, wall, outline.length, offSurface, hidden]);
            results.push({ test: 'Geometry of the hall', outlinePoints: outline.length });
        }

        // The sensor model: when the beams fire, and what it reports.
        {
            const sensor = LidarModel.create({ noise: 0 });
            let total = 0;
            let ends = 0;
            let ordered = true;
            let fractions = true;
            let expected = 0;
            let perStep = [Infinity, -Infinity];
            for (let i = 0; i < 120; i++) {
                const beams = sensor.advance(TIME_STEP);
                perStep = [Math.min(perStep[0], beams.length), Math.max(perStep[1], beams.length)];
                for (const beam of beams) {
                    ordered = ordered && beam.index === expected % 360 && near(beam.angle, 2 * Math.PI * beam.index / 360, 1e-12);
                    fractions = fractions && beam.fraction > 0 && beam.fraction <= 1;
                    expected++;
                    total++;
                    ends += beam.last ? 1 : 0;
                }
            }
            // A step that does not divide the time between two beams.
            const odd = LidarModel.create({ noise: 0 });
            let oddTotal = 0;
            let oddFractions = true;
            for (let i = 0; i < 288; i++) {
                for (const beam of odd.advance(1 / 144)) {
                    oddTotal++;
                    oddFractions = oddFractions && beam.fraction > 0 && beam.fraction <= 1;
                }
            }
            check(total === 3600 && ends === 10 && ordered && fractions && perStep[0] === 30 && perStep[1] === 30 &&
                Math.abs(oddTotal - 7200) <= 1 && oddFractions,
            'The beams do not fire at their times.', [total, ends, ordered, fractions, perStep, oddTotal]);

            const reports = [sensor.measure(null, 1), sensor.measure(10.5, 1), sensor.measure(0.1, 1),
                sensor.measure(3, Math.cos(81 * DEG)), sensor.measure(3, Math.cos(79 * DEG))];
            check(reports[0].range === null && reports[0].reason === 'range' && reports[1].reason === 'range' &&
                reports[2].reason === 'near' && reports[3].reason === 'grazing' && reports[4].range === 3,
            'The sensor reports the wrong thing.', reports);

            const noisy = LidarModel.create({ noise: 0.01, seed: 7 });
            const again = LidarModel.create({ noise: 0.01, seed: 7 });
            const other = LidarModel.create({ noise: 0.01, seed: 8 });
            let sum = 0;
            let squares = 0;
            let same = true;
            let different = false;
            const samples = 40000;
            for (let i = 0; i < samples; i++) {
                const value = noisy.measure(5, 1).range;
                same = same && value === again.measure(5, 1).range;
                different = different || value !== other.measure(5, 1).range;
                sum += value - 5;
                squares += (value - 5) * (value - 5);
            }
            const mean = sum / samples;
            const deviation = Math.sqrt(squares / samples - mean * mean);
            const half = LidarModel.between({ x: 0, z: 0, yaw: 3.1 }, { x: 2, z: 4, yaw: -3.1 }, 0.5);
            const end = LidarModel.endpoint({ x: 1, z: 2, yaw: 0 }, Math.PI / 2, 3);
            check(Math.abs(mean) < 0.0002 && near(deviation, 0.01, 0.0002) && same && different &&
                near(half.x, 1, 1e-12) && near(half.z, 2, 1e-12) && near(Math.abs(DifferentialDrive.wrapAngle(half.yaw)), Math.PI, 1e-9) &&
                near(end.x, -2, 1e-12) && near(end.z, 2, 1e-12),
            'The noise or the pose of a beam is wrong.', [mean, deviation, same, different, half, end]);
            results.push({ test: 'Sensor model', beamsPerSecond: total, noiseMeanMeters: mean, noiseDeviationMeters: deviation });
        }

        // The occupancy grid.
        {
            const small = OccupancyGrid.create({ minX: 0, minZ: 0, columns: 40, rows: 20, cell: 0.05 });
            small.insertRay(0.125, 0.525, 1.515, 0.525, true);
            const afterOne = [small.stateAt(2, 10), small.stateAt(10, 10), small.stateAt(30, 10), small.stateAt(10, 12)];
            small.insertRay(0.125, 0.525, 1.515, 0.525, true);
            const afterTwo = [small.stateAt(2, 10), small.stateAt(10, 10), small.stateAt(28, 10), small.stateAt(29, 10),
                small.stateAt(30, 10), small.stateAt(31, 10)];
            for (let i = 0; i < 30; i++) {
                small.insertRay(0.125, 0.525, 1.515, 0.525, true);
            }
            const full = small.oddsAt(30, 10);
            // The wall has gone: the beams now pass through the cell.
            let passes = 0;
            const states = [];
            while (small.stateAt(30, 10) !== 'free' && passes < 40) {
                small.insertRay(0.125, 0.525, 1.925, 0.525, true);
                passes++;
                states.push(small.stateAt(30, 10));
            }
            small.insertRay(-5, -5, 50, 50, true);
            const diagonal = OccupancyGrid.create({ minX: 0, minZ: 0, columns: 40, rows: 40, cell: 0.05 });
            diagonal.insertRay(0.025, 0.025, 1.525, 1.025, false);
            const crossed = diagonal.counts();
            check(JSON.stringify(afterOne) === JSON.stringify(['unknown', 'unknown', 'occupied', 'unknown']) &&
                JSON.stringify(afterTwo) === JSON.stringify(['free', 'free', 'free', 'unknown', 'occupied', 'unknown']) &&
                near(full, 3.5, 1e-6) && passes === 11 && states.indexOf('unknown') === 7 &&
                small.stateOf(-1, -1) === 'unknown' && small.stateOf(1.525, 0.525) === 'free' &&
                // A beam that crosses 30 columns and 20 rows touches 51 cells.
                crossed.unknown === 1600,
            'The grid does not add up the beams as it should.', [afterOne, afterTwo, full, passes, states, crossed]);
            diagonal.insertRay(0.025, 0.025, 1.525, 1.025, false);
            check(diagonal.counts().free === 51, 'A beam does not cross the cells on its line.', diagonal.counts());
            results.push({ test: 'Occupancy grid', passesToForget: passes });
        }

        // The scan matcher, on scans worked out from the shapes: it finds a pose that the guess has
        // wrong, holds on to the odometry where the walls do not decide, and turns down a bad fit.
        {
            const M = ScanMatcher;
            const scanFrom = function (pose, reach) {
                const rays = [];
                for (let index = 0; index < 360; index++) {
                    const hit = W.raycast(pose, pose.yaw + index * DEG, reach);
                    if (hit) {
                        rays.push({ angle: index * DEG, range: hit.distance });
                    }
                }
                return rays;
            };
            const draw = function (map, pose, rays) {
                for (const ray of rays) {
                    const end = LidarModel.endpoint(pose, ray.angle, ray.range);
                    map.insertRay(pose.x, pose.z, end.x, end.z, true);
                }
            };
            // Matches a scan taken at `pose` for a robot that believes to be at `guess`.
            const locate = function (map, pose, guess, reach) {
                const points = scanFrom(pose, reach).map(function (ray) {
                    return LidarModel.endpoint(guess, ray.angle, ray.range);
                });
                const found = M.create().match(map, points, guess);
                return { found: found, distance: Math.hypot(guess.x + found.x - pose.x, guess.z + found.z - pose.z),
                    turn: Math.abs(M.wrap(guess.yaw + found.yaw - pose.yaw)) / DEG };
            };
            // A correction takes the odometry to the map and does not lose anything on the way.
            const wheels = { x: 1.3, z: -0.7, yaw: 2.9 };
            const place = { x: -2.1, z: 3.4, yaw: -2.8 };
            const back = M.apply(M.correctionBetween(wheels, place), wheels);
            const quarter = M.apply({ x: 0, z: 0, yaw: Math.PI / 2 }, { x: 0, z: -1, yaw: 0 });
            const heading = W.direction(Math.PI / 2);
            check(near(back.x, place.x, 1e-12) && near(back.z, place.z, 1e-12) && near(back.yaw, place.yaw, 1e-12) &&
                near(quarter.x, heading.x, 1e-12) && near(quarter.z, heading.z, 1e-12) && near(quarter.yaw, Math.PI / 2, 1e-12),
            'A correction does not turn as the headings do.', [back, quarter, heading]);

            const hall = OccupancyGrid.create(GRID);
            const views = [{ x: -3.3, z: 2, yaw: 0 }, { x: -3.3, z: -1, yaw: 0.3 }, { x: 1.5, z: -2, yaw: -1.5 },
                { x: 3.3, z: 1.5, yaw: 3 }, { x: 0, z: 2.6, yaw: 1.6 }];
            for (const view of views) {
                for (let i = 0; i < 4; i++) {
                    draw(hall, view, scanFrom(view, 10));
                }
            }
            let tries = 0;
            let worstShift = 0;
            let worstTurn = 0;
            let accepted = 0;
            for (const pose of [{ x: -3, z: 0.5, yaw: 0.1 }, { x: 0.5, z: -1.8, yaw: -1.2 }, { x: 3, z: 2, yaw: 2.6 }]) {
                for (let side = 0; side < 8; side++) {
                    const angle = side * Math.PI / 4;
                    const guess = { x: pose.x + 0.1 * Math.cos(angle), z: pose.z + 0.1 * Math.sin(angle),
                        yaw: pose.yaw + (side % 2 ? 5 : -5) * DEG };
                    const result = locate(hall, pose, guess, 10);
                    tries++;
                    accepted += result.found.accepted ? 1 : 0;
                    worstShift = Math.max(worstShift, result.distance);
                    worstTurn = Math.max(worstTurn, result.turn);
                }
            }
            // One long wall, seen from 1 m and not to its ends: nothing says where the robot is along it.
            const wall = OccupancyGrid.create(GRID);
            const beside = { x: -3.9, z: 0.6, yaw: 0 };
            for (let i = 0; i < 4; i++) {
                draw(wall, beside, scanFrom(beside, 2));
            }
            const moved = { x: beside.x, z: beside.z - 0.05, yaw: 0 };
            const along = locate(wall, moved, { x: moved.x + 0.03, z: moved.z, yaw: 0 }, 2);
            // A scan of another place, and a map without walls.
            const wrong = locate(hall, { x: -3, z: 0.5, yaw: 0 }, { x: 1.7, z: -1.2, yaw: 0.8 }, 10).found;
            const empty = locate(OccupancyGrid.create(GRID), beside, beside, 10).found;
            check(accepted === tries && worstShift < 0.015 && worstTurn < 0.3 &&
                along.found.accepted && Math.abs(along.found.x + 0.03) < 0.005 && Math.abs(along.found.z) < 0.003 &&
                !wrong.accepted && wrong.reason === 'poor fit' && !empty.accepted && empty.reason === 'no map yet' &&
                empty.x === 0 && empty.z === 0 && empty.yaw === 0,
            'The scan matcher does not find the pose.', [accepted, tries, worstShift, worstTurn, along, wrong, empty]);
            results.push({ test: 'Scan matcher on known walls', guesses: tries, worstShiftMillimeters: worstShift * 1000,
                worstTurnDegrees: worstTurn, alongTheWallMillimeters: along.found.z * 1000, shareInTheWrongPlace: wrong.share });
        }

        // The avoidance, on grids made by hand.
        {
            const make = function (fill) {
                const hand = OccupancyGrid.create({ minX: -5.025, minZ: -5.025, columns: 201, rows: 201, cell: 0.05 });
                fill(function (x, z) {
                    for (let i = 0; i < 3; i++) {
                        hand.insertRay(x, z, x, z, true);
                    }
                });
                return hand;
            };
            const config = ObstacleAvoidance.defaults;
            const reach = config.radius + config.margin;
            const empty = ObstacleAvoidance.plan(make(function () {}), { x: 0, z: 0 }, 0, 0.3, 5, null);
            // A wall 2 m ahead (toward -Z), from x = -2 to x = 0.5: the way is open on the +X side.
            const wall = make(function (mark) {
                for (let x = -2; x <= 0.5001; x += 0.05) {
                    mark(x, -2);
                }
            });
            const around = ObstacleAvoidance.plan(wall, { x: 0, z: 0 }, 0, 0, 5, null);
            const short = ObstacleAvoidance.plan(wall, { x: 0, z: 0 }, 0, 0, 0.5, null);
            const ring = ObstacleAvoidance.plan(make(function (mark) {
                for (let a = 0; a < 360; a += 1) {
                    mark(1.2 * Math.cos(a * DEG), 1.2 * Math.sin(a * DEG));
                }
            }), { x: 0, z: 0 }, 0, 0, 5, null);
            // A post straight ahead: left and right cost the same, and the last choice decides.
            const post = make(function (mark) { mark(0, -1.5); });
            const left = ObstacleAvoidance.plan(post, { x: 0, z: 0 }, 0, 0, 5, 0.8);
            const right = ObstacleAvoidance.plan(post, { x: 0, z: 0 }, 0, 0, 5, -0.8);
            // direction(yaw) is (-sin, -cos): a negative yaw looks toward +X.
            check(near(empty.direction, 0.3, 1e-12) && !empty.avoiding && empty.ahead === Infinity && empty.open === 72 &&
                around.avoiding && around.direction < -0.3 && around.direction > -1.2 &&
                near(around.ahead, 2 - reach, 0.03) && near(around.nearest, 2, 0.03) &&
                near(short.direction, 0, 1e-12) && !short.avoiding && near(short.ahead, 2 - reach, 0.03) &&
                ring.blocked && ring.direction === null && ring.open === 0 &&
                left.direction > 0.3 && right.direction < -0.3 && near(left.direction, -right.direction, 1e-9),
            'The avoidance does not choose its direction as it should.',
            [empty.direction, around.direction, around.ahead, short.direction, ring.blocked, left.direction, right.direction]);
            results.push({ test: 'Avoidance on hand-made maps', aroundDegrees: around.direction / DEG,
                leftDegrees: left.direction / DEG, rightDegrees: right.direction / DEG });
        }

        // The robot is the one of the Mobile Robot sample, and the sensor stands on it.
        {
            resetFor('normal');
            s.setDemo(false);
            advance(1);
            const origin = s.sensorOrigin();
            const pose = s.getPhysicalPose();
            const estimate = s.estimatedSensorPose();
            const odometry = s.odometry;
            check(near(pose.x, W.start.x, 0.002) && near(pose.z, W.start.z, 0.002) && Math.abs(pose.yaw) < 0.002 &&
                near(origin.y, 0.65, 0.003) && near(origin.x, pose.x, 0.002) &&
                near(origin.z, pose.z - AXLE_OFFSET, 0.002) &&
                near(estimate.x, odometry.x - Math.sin(odometry.yaw) * AXLE_OFFSET, 1e-12) &&
                near(estimate.z, odometry.z - Math.cos(odometry.yaw) * AXLE_OFFSET, 1e-12) &&
                odometryError() < 0.002 && s.hall.bodies.length === W.shapes.length &&
                counts().bodies === 4 + 1 + W.shapes.length && counts().joints === 3,
            'The robot or the sensor is not where it should be.', [pose, origin, estimate, odometry, counts()]);
            results.push({ test: 'Robot and sensor', sensorHeightMeters: origin.y });
        }

        // Every beam of a lap against the distance worked out from the shapes. Without noise the
        // distance of a beam is the ray cast of Ammo.js and nothing else. The walls, the rack and the
        // corner are triangle meshes of their boxes, and the pillar is a prism of 720 sides: within
        // 0.0033 mm of the radius, and further off along a ray that meets it at a grazing angle; a
        // beam that meets it within PRISM_NORMAL_TOLERANCE of the grazing limit may fall either side
        // of it. The crate is convex: nearly all of its beams end within CONVEX_CAST_TOLERANCE of its
        // surface, short of it, and a few further short (Bullet stops after its last iteration).
        let normalLapSeconds;
        {
            resetFor('normal');
            s.setRangeNoise(0);
            const by = {};
            const reported = {};
            let rays = 0;
            let mismatch = 0;
            let wrongGrazing = 0;
            let grazing = 0;
            let outOfRange = 0;
            let ordered = true;
            let lastTime = -1;
            let lastIndex = -1;
            let crateRays = 0;
            let crateOffSurface = 0;
            const crateOff = [];
            let crateGrazing = 0;
            let crateLong = 0;
            let pillarBoundary = 0;
            let crateEdge = 0;
            s.rayObserver = function (ray) {
                rays++;
                ordered = ordered && ray.time > lastTime && ray.index === (lastIndex + 1) % 360;
                lastTime = ray.time;
                lastIndex = ray.index;
                const shapes = s.currentShapes();
                const hit = W.raycast(ray.pose, ray.pose.yaw + ray.angle, s.lidar.config.maxRange, shapes);
                if (ray.object === 'crate' || (hit && hit.name === 'crate')) {
                    // A beam that Bullet ends on the crate ends close to its surface. One that passes a
                    // corner of the crate within the tolerance meets it, where the drawing has it go past.
                    crateRays++;
                    if (ray.object === 'crate') {
                        const end = LidarModel.endpoint(ray.pose, ray.angle, ray.truth);
                        const off = W.distanceToSurface(end.x, end.z, [shapes.find(function (shape) { return shape.name === 'crate'; })]);
                        crateOff.push(off);
                        crateOffSurface = Math.max(crateOffSurface, off);
                    }
                    if (!hit || hit.name !== 'crate' || ray.object !== 'crate') {
                        crateEdge++;
                        return;
                    }
                    const flat = hit.cosine < Math.cos(s.lidar.config.grazing);
                    by.crate = Math.max(by.crate || 0, Math.abs(ray.truth - hit.distance));
                    crateLong += ray.truth - hit.distance > 0.0002 ? 1 : 0;
                    if (!flat) {
                        reported.crate = Math.max(reported.crate || 0, Math.abs(ray.truth - hit.distance));
                    }
                    crateGrazing += flat !== (ray.reason === 'grazing') ? 1 : 0;
                    return;
                }
                if (!hit || ray.truth === null) {
                    mismatch += Boolean(hit) !== (ray.truth !== null) ? 1 : 0;
                    outOfRange += ray.reason === 'range' ? 1 : 0;
                    return;
                }
                const key = hit.name === 'pillar' ? 'pillar' : 'boxes';
                const flat = hit.cosine < Math.cos(s.lidar.config.grazing);
                if (key === 'pillar' && Math.abs(hit.cosine - Math.cos(s.lidar.config.grazing)) < PRISM_NORMAL_TOLERANCE &&
                    flat !== (ray.reason === 'grazing')) {
                    // On the grazing limit, where the face of the prism and the cylinder disagree.
                    pillarBoundary++;
                    by.pillar = Math.max(by.pillar || 0, Math.abs(ray.truth - hit.distance));
                    return;
                }
                by[key] = Math.max(by[key] || 0, Math.abs(ray.truth - hit.distance));
                if (!flat) {
                    reported[key] = Math.max(reported[key] || 0, Math.abs(ray.truth - hit.distance));
                }
                grazing += flat ? 1 : 0;
                wrongGrazing += flat !== (ray.reason === 'grazing') ? 1 : 0;
                // Without noise the sensor reports the distance of Ammo.js.
                mismatch += !flat && ray.range !== ray.truth ? 1 : 0;
            };
            lap();
            s.rayObserver = null;
            normalLapSeconds = s.task.elapsed;
            crateOff.sort(function (a, b) { return a - b; });
            const crateOffMedian = crateOff[Math.floor(crateOff.length / 2)];
            const crateOff99 = crateOff[Math.floor(crateOff.length * 0.99)];
            const crateOver = crateOff.filter(function (off) { return off > CONVEX_CAST_TOLERANCE; }).length;
            check(s.task.state === 'SUCCESS' && rays > 150000 && ordered && mismatch === 0 && wrongGrazing === 0 &&
                grazing > 50 && outOfRange > 10 && by.boxes < 0.00005 && reported.pillar < 0.00005 && by.pillar < 0.005 &&
                pillarBoundary < 5 && crateRays > 500 && crateOffMedian < 0.0001 && crateOff99 < CONVEX_CAST_TOLERANCE &&
                crateOver < 0.01 * crateOff.length && crateOffSurface < 0.1 && crateLong < 0.005 * crateRays &&
                crateEdge < 0.025 * crateRays && s.scanCount === Math.floor(rays / 360),
            'A beam is not the ray cast of Ammo.js.', [s.task.state, rays, ordered, mismatch, wrongGrazing, grazing, outOfRange,
                by, reported, pillarBoundary, crateRays, crateOffMedian, crateOff99, crateOver, crateOffSurface, crateLong,
                crateEdge, s.scanCount]);
            results.push({ test: 'Beams against the shapes', beams: rays, scans: s.scanCount,
                largestDifferenceMillimeters: { boxes: by.boxes * 1000, pillar: by.pillar * 1000, crate: by.crate * 1000 },
                largestReportedDifferenceMillimeters: { boxes: reported.boxes * 1000, pillar: reported.pillar * 1000,
                    crate: reported.crate * 1000 },
                pillarBeamsOnGrazingLimit: pillarBoundary, crateBeams: crateRays,
                crateEndOffSurfaceMillimeters: { median: crateOffMedian * 1000, p99: crateOff99 * 1000, max: crateOffSurface * 1000 },
                crateEndsOver1cm: crateOver, crateBeamsLong: crateLong, crateEdgeBeams: crateEdge,
                crateGrazingDisagreements: crateGrazing, tooFlat: grazing, outOfRange: outOfRange });
        }

        // The noise that is set is the noise that the beams have.
        {
            const measured = {};
            for (const sigma of [0.01, 0.03]) {
                resetFor('normal');
                s.setRangeNoise(sigma);
                let sum = 0;
                let squares = 0;
                let count = 0;
                s.rayObserver = function (ray) {
                    if (ray.range !== null) {
                        sum += ray.range - ray.truth;
                        squares += (ray.range - ray.truth) * (ray.range - ray.truth);
                        count++;
                    }
                };
                advance(15);
                s.rayObserver = null;
                const mean = sum / count;
                measured[sigma] = { mean: mean, deviation: Math.sqrt(squares / count - mean * mean), count: count };
                check(Math.abs(mean) < sigma * 0.02 && near(measured[sigma].deviation, sigma, sigma * 0.02),
                    'The beams do not have the noise that is set.', measured);
            }
            results.push({ test: 'Range noise', measured: measured });
        }

        // The normal lap: once around the hall and around the pillar, from the map alone.
        let normal;
        {
            resetFor('normal');
            let clearance = Infinity;
            let pillarSide = Infinity;
            let worst = 0;
            lap(function () {
                const at = centre();
                clearance = Math.min(clearance, W.distanceToSurface(at.x, at.z, s.currentShapes()));
                worst = Math.max(worst, odometryError());
                // How far the robot passes from the axis of the pillar.
                pillarSide = Math.min(pillarSide, Math.hypot(at.x, at.z + 3.3));
            });
            const pose = s.getPhysicalPose();
            normal = { seconds: s.task.elapsed, clearance: clearance, pillarDistance: pillarSide, worstOdometry: worst,
                finalOdometry: odometryError(), finalYawDegrees: DifferentialDrive.wrapAngle(pose.yaw - s.odometry.yaw) / DEG,
                goalError: Math.hypot(pose.x - W.start.x, pose.z - W.start.z), quality: s.mapQuality(), scans: s.scanCount };
            check(s.task.state === 'SUCCESS' && normal.seconds < 60 && s.bumper.count === 0 &&
                // The disc of the robot has a radius of 0.75 m around the sensor.
                clearance > ObstacleAvoidance.defaults.radius && pillarSide > 0.35 + ObstacleAvoidance.defaults.radius &&
                near(normal.seconds, normalLapSeconds, 3) && normal.finalOdometry < 0.4 &&
                normal.goalError < normal.finalOdometry + FINAL_TOLERANCE + 0.02 &&
                normal.quality.meanError < 0.09 && normal.quality.coverage > 0.6 && normal.quality.freeArea > 80,
            'The normal lap did not go as it should.', normal);
            results.push({ test: 'Normal lap', lapSeconds: normal.seconds, smallestClearanceMeters: clearance,
                pillarAxisMeters: pillarSide, worstOdometryErrorMeters: worst,
                odometryErrorMeters: normal.finalOdometry, odometryYawErrorDegrees: normal.finalYawDegrees,
                mapMeanErrorMeters: normal.quality.meanError, mapCoverage: normal.quality.coverage });

            // The same lap again is the same lap.
            resetFor('normal');
            lap();
            const again = s.getPhysicalPose();
            check(near(s.task.elapsed, normal.seconds, 1e-9) && near(again.x, pose.x, 1e-6) && near(again.z, pose.z, 1e-6),
                'The lap does not repeat.', [s.task.elapsed, normal.seconds, again, pose]);
            results.push({ test: 'Repeatable lap', lapSeconds: s.task.elapsed,
                differenceMillimeters: Math.hypot(again.x - pose.x, again.z - pose.z) * 1000 });
        }

        // The sensor alone: the map drawn from the true pose, with and without the motion correction.
        {
            const drawn = {};
            for (const correction of [true, false]) {
                resetFor('normal');
                s.mapWithTruth = true;
                s.motionCorrection = correction;
                lap();
                drawn[correction ? 'corrected' : 'uncorrected'] = s.mapQuality();
                check(s.task.state === 'SUCCESS', 'The lap with the true pose did not end.', s.task.lastFailure);
            }
            check(drawn.corrected.meanError < 0.03 && drawn.corrected.p95Error <= 0.0501 && drawn.corrected.coverage > 0.97 &&
                drawn.uncorrected.meanError > 1.3 * drawn.corrected.meanError &&
                drawn.uncorrected.cells > 1.15 * drawn.corrected.cells,
            'The map from the true pose is not as good as the sensor allows.', drawn);
            check(normal.quality.meanError > drawn.corrected.meanError,
                'The map from the odometry is better than the map from the true pose.', [normal.quality, drawn.corrected]);
            results.push({ test: 'Map from the true pose', corrected: drawn.corrected, uncorrected: drawn.uncorrected });
        }

        // The moved crate: a push slides the crate onto the route, the map follows and the robot
        // goes around it.
        {
            resetFor('moved-crate');
            const before = s.cratePose();
            let seenBefore = false;
            let offRoute = 0;
            let clearance = Infinity;
            lap(function () {
                if (!s.kicked) {
                    seenBefore = s.grid.occupiedNear(before.x - 0.3, before.z, 1);
                }
                const at = centre();
                clearance = Math.min(clearance, W.distanceToSurface(at.x, at.z, s.currentShapes()));
                if (s.goalIndex === 2 && Math.abs(at.z - 0.3) < 0.6) {
                    offRoute = Math.max(offRoute, 3.3 - at.x);
                }
            });
            const after = s.cratePose();
            const result = { before: before, after: after, seenBefore: seenBefore,
                oldPlace: s.grid.stateOf(before.x - 0.3, before.z),
                oldPlaceOccupied: s.grid.occupiedNear(before.x - 0.3, before.z, 2),
                newPlaceOccupied: s.grid.occupiedNear(after.x - 0.3, after.z, 4),
                offRoute: offRoute, clearance: clearance, seconds: s.task.elapsed, bumper: s.bumper.count };
            check(s.task.state === 'SUCCESS' && s.kicked && seenBefore && near(after.x, 3.8, 0.15) && near(after.z, before.z, 0.02) &&
                !result.oldPlaceOccupied && result.newPlaceOccupied && s.bumper.count === 0 &&
                // The crate stands on the route: the robot leaves the route by more than half its width.
                offRoute > 0.5 && clearance > ObstacleAvoidance.defaults.radius,
            'The map or the robot did not follow the crate.', result);
            results.push({ test: 'Moved crate', crateSlideMeters: before.x - after.x, crateSideMeters: after.z - before.z,
                offRouteMeters: offRoute, smallestClearanceMeters: clearance, lapSeconds: s.task.elapsed });
        }

        // Without the LiDAR there is no map, and the robot drives into the pillar.
        {
            resetFor('sensor-off');
            lap();
            check(s.task.state === 'FAIL' && s.task.lastFailure === 'Collision with the pillar' && s.scanCount === 0 &&
                s.grid.counts().occupied === 0 && s.bumper.count >= 1 && s.goalIndex === 1,
            'The robot did not drive into the pillar without its LiDAR.', [s.task.state, s.task.lastFailure, s.scanCount, s.bumper]);
            results.push({ test: 'LiDAR off', failure: s.task.lastFailure, seconds: s.task.elapsed });
        }

        // On a slippery floor the odometry drifts, and the map with it.
        {
            resetFor('low-friction');
            let worst = 0;
            lap(function () {
                worst = Math.max(worst, odometryError());
            });
            const quality = s.mapQuality();
            check(s.task.done && worst > 5 * normal.worstOdometry && quality.meanError > 3 * normal.quality.meanError &&
                quality.coverage < normal.quality.coverage,
            'The slippery floor did not spoil the odometry and the map.', [s.task.state, worst, quality, normal]);
            results.push({ test: 'Low friction', state: s.task.state, failure: s.task.lastFailure, seconds: s.task.elapsed,
                worstOdometryMeters: worst, mapMeanErrorMeters: quality.meanError, mapCoverage: quality.coverage });
        }

        // The same slippery floor with scan matching: the wheels slip as before, and the robot knows where it is.
        {
            resetFor('scan-matching');
            let worstOdometry = 0;
            let worst = 0;
            let worstYaw = 0;
            let clearance = Infinity;
            let last = null;
            let matches = 0;
            const refused = [];
            lap(function () {
                const pose = s.getPhysicalPose();
                const estimate = s.getEstimatedPose();
                worstOdometry = Math.max(worstOdometry, odometryError());
                worst = Math.max(worst, Math.hypot(pose.x - estimate.x, pose.z - estimate.z));
                worstYaw = Math.max(worstYaw, Math.abs(DifferentialDrive.wrapAngle(pose.yaw - estimate.yaw)) / DEG);
                const at = centre();
                clearance = Math.min(clearance, W.distanceToSurface(at.x, at.z, s.currentShapes()));
                if (s.scanMatch !== last) {
                    last = s.scanMatch;
                    matches++;
                    if (!last.accepted) {
                        refused.push(last.reason);
                    }
                }
            });
            const pose = s.getPhysicalPose();
            const quality = s.mapQuality();
            const goalError = Math.hypot(pose.x - W.start.x, pose.z - W.start.z);
            const result = { state: s.task.state, failure: s.task.lastFailure, seconds: s.task.elapsed, worstOdometry: worstOdometry,
                worst: worst, worstYaw: worstYaw, goalError: goalError, clearance: clearance, matches: matches,
                refused: refused, quality: quality };
            // Only the first scans have no map to be laid over.
            check(s.task.state === 'SUCCESS' && s.bumper.count === 0 && worstOdometry > 1.5 && worst < 0.06 && worstYaw < 6 &&
                goalError < FINAL_TOLERANCE + 0.02 && clearance > ObstacleAvoidance.defaults.radius &&
                matches === s.scanCount && refused.length < 5 && refused.every(function (reason) { return reason === 'no map yet'; }) &&
                quality.meanError < 0.03 && quality.coverage > 0.97,
            'The scan matching did not hold the pose on the slippery floor.', result);
            results.push({ test: 'Low friction with scan matching', lapSeconds: result.seconds, worstOdometryMeters: worstOdometry,
                worstPoseErrorMeters: worst, worstYawErrorDegrees: worstYaw, goalErrorMeters: goalError,
                mapMeanErrorMeters: quality.meanError, mapCoverage: quality.coverage });
        }

        // The switch, on the normal floor: with it the map is as good as the one from the true pose. Off, the
        // pose is the odometry and nothing else; switched off on the way, it does not jump.
        {
            resetFor('normal');
            const offAtFirst = !s.scanMatching;
            document.getElementById('matching').click();
            const on = s.scanMatching;
            let worst = 0;
            lap(function () {
                const pose = s.getPhysicalPose();
                const estimate = s.getEstimatedPose();
                worst = Math.max(worst, Math.hypot(pose.x - estimate.x, pose.z - estimate.z));
            });
            const quality = s.mapQuality();
            check(offAtFirst && on && s.task.state === 'SUCCESS' && worst < 0.02 &&
                quality.meanError < 0.02 && quality.coverage > 0.97,
            'The scan matching did not hold the pose on the normal lap.', [offAtFirst, on, s.task.state, worst, quality]);

            resetFor('normal');
            advance(12);
            const plain = s.getEstimatedPose();
            const isOdometry = plain.x === s.odometry.x && plain.z === s.odometry.z && plain.yaw === s.odometry.yaw && s.scanMatch === null;
            resetFor('scan-matching');
            advance(20);
            const before = s.getEstimatedPose();
            const correction = JSON.stringify(s.poseCorrection);
            document.getElementById('matching').click();
            const after = s.getEstimatedPose();
            advance(2);
            check(isOdometry && !s.scanMatching && before.x === after.x && before.z === after.z && before.yaw === after.yaw &&
                correction === JSON.stringify(s.poseCorrection) && correction !== JSON.stringify(ScanMatcher.identity()),
            'The switch of the scan matching does not do what it says.', [isOdometry, s.scanMatching, before, after, correction]);
            results.push({ test: 'Scan matching switch', worstPoseErrorMeters: worst, mapMeanErrorMeters: quality.meanError,
                mapCoverage: quality.coverage });
        }

        // Parked for a minute with the scan matching on, the pose stays where it is, also with the most noise.
        {
            const drift = {};
            for (const sigma of [0.01, 0.05]) {
                resetFor('normal');
                s.scanMatching = true;
                s.setDemo(false);
                s.setRangeNoise(sigma);
                const errors = [];
                for (let part = 0; part < 4; part++) {
                    advance(15);
                    const pose = s.getPhysicalPose();
                    const estimate = s.getEstimatedPose();
                    errors.push(Math.hypot(pose.x - estimate.x, pose.z - estimate.z));
                }
                drift[sigma] = errors;
            }
            check(Math.max.apply(null, drift[0.01]) < 0.008 && Math.max.apply(null, drift[0.05]) < 0.05,
                'The pose creeps while the robot stands.', drift);
            results.push({ test: 'Parked with scan matching', poseErrorMetersEvery15s: drift });
        }

        // Driven by hand, the robot pushes the crate, and the map shows the crate where it now is.
        {
            resetFor('normal');
            s.setDemo(false);
            // The crate first slides away from the wall, so that there is room to push it.
            s.kickCrate();
            advance(3);
            const before = s.cratePose();
            const seconds = advance(60, function () {
                const pose = s.getPhysicalPose();
                const crate = s.cratePose();
                const error = DifferentialDrive.wrapAngle(Math.atan2(-(crate.x - pose.x), -(crate.z - pose.z)) - pose.yaw);
                s.targetAngularSpeed = Math.max(-0.8, Math.min(0.8, 2 * error));
                s.targetLinearSpeed = Math.abs(error) < 0.2 ? 0.4 : 0;
                return distance3(crate, before) > 0.4;
            });
            s.targetLinearSpeed = 0;
            s.targetAngularSpeed = 0;
            advance(3);
            const crate = s.cratePose();
            const moved = distance3(crate, before);
            // The face of the crate that looks at the robot.
            const pose = s.getPhysicalPose();
            const toRobot = Math.hypot(pose.x - crate.x, pose.z - crate.z);
            const face = { x: crate.x + (pose.x - crate.x) / toRobot * 0.3, z: crate.z + (pose.z - crate.z) / toRobot * 0.3 };
            const shift = { x: s.odometry.x - pose.x, z: s.odometry.z - pose.z };
            const bumper = s.bumper;
            check(seconds < 60 && moved > 0.4 && bumper.count >= 1 && bumper.count < 20 && bumper.last === 'crate' &&
                s.task.state === 'HOME' && near(before.x, 3.8, 0.15) &&
                s.grid.occupiedNear(face.x + shift.x, face.z + shift.z, 3) && !s.grid.occupiedNear(before.x - 0.3, before.z, 1),
            'The robot did not push the crate, or the map did not follow.', [seconds, moved, bumper, face, shift]);
            results.push({ test: 'Crate pushed by hand', movedMeters: moved, driveSeconds: seconds, bumperContacts: bumper.count });
        }

        // Pause, single steps and the switches of the sensor.
        {
            resetFor('normal');
            advance(3);
            s.setPaused(true);
            const ticks = s.physicsTicks;
            const fired = s.lidar.fired;
            // A paused page takes no step from its frames.
            for (let i = 0; i < 10; i++) {
                s.advanceFrame(1000 / 60);
            }
            const frozen = s.physicsTicks === ticks;
            s.stepOnce();
            s.stepOnce();
            check(s.paused && frozen && s.physicsTicks === ticks + 2 && s.lidar.fired === fired + 60,
                'A step is not one tick of the physics.', [frozen, s.physicsTicks - ticks, s.lidar.fired - fired]);
            s.setPaused(false);
            s.setLidar(false);
            const scans = s.scanCount;
            advance(1);
            check(s.scanCount === scans && !s.paused, 'The LiDAR kept on scanning when it was off.');
            s.setLidar(true);
            s.setMaxRange(4);
            advance(1);
            const longest = Math.max.apply(null, s.lastScan.filter(function (ray) { return ray.range !== null; })
                .map(function (ray) { return ray.truth; }));
            check(s.scanCount > scans && longest <= 4 && s.lastScan.stats.range > 50,
                'The maximum range does not limit the beams.', [longest, s.lastScan.stats]);
            s.clearMap();
            check(s.grid.counts().unknown === GRID.columns * GRID.rows, 'Clear Map left cells behind.');
            results.push({ test: 'Pause, step and switches', longestReturnMeters: longest });
        }

        // The physics does not depend on the frame rate of the display.
        {
            const runs = [];
            for (const fps of [30, 60, 144]) {
                resetFor('normal');
                for (let frame = 0; frame < fps * 20; frame++) {
                    s.advanceFrame(1000 / fps);
                }
                const pose = s.getPhysicalPose();
                runs.push([s.physicsTicks, s.scanCount, s.goalIndex, pose.x, pose.z, pose.yaw, s.odometry.x, s.odometry.z,
                    s.grid.counts().occupied]);
            }
            const frameError = Math.max.apply(null, runs.map(function (run) {
                return Math.max.apply(null, run.map(function (value, index) {
                    return Math.abs(value - runs[0][index]);
                }));
            }));
            // 20 s are 2400 ticks, all of which the fixed-step loop takes (the Babylon.js scene
            // leaves out the one of the first frame), and 199 turns of the head.
            check(frameError < 1e-9 && runs[0][0] === 2400 && runs[0][1] === 199, 'Physics depends on the render frame rate.', runs);
            results.push({ test: '30 / 60 / 144 FPS', ticks: runs[0][0], maxDifference: frameError });
        }

        // One loop of the Auto Demo: its five stages, one after the other.
        {
            resetFor('normal');
            const fresh = JSON.stringify(counts());
            const outcomes = [];
            let seconds = 0;
            for (let stage = 0; stage < SCENARIOS.length; stage++) {
                check(s.scenario === SCENARIOS[stage].key && s.autoDemo && s.task.state === 'HOME',
                    'The Auto Demo is not at the stage that it should be at.', [stage, s.scenario, s.task.state]);
                seconds += advance(200, function () { return s.resetPending; });
                outcomes.push(s.task.state + (s.task.lastFailure ? ': ' + s.task.lastFailure : ''));
                // The page starts the next stage between two frames.
                s.nextStage();
                s.setPhysicsShapes(false);
            }
            check(JSON.stringify(outcomes) === JSON.stringify(['SUCCESS', 'SUCCESS', 'SUCCESS',
                'FAIL: Collision with the wall', 'SUCCESS', 'FAIL: Collision with the pillar']) &&
                s.scenario === 'normal' && s.laps.successes === 4 && s.laps.failures === 2 && s.physicsTicks === 0 &&
                JSON.stringify(counts()) === fresh && seconds < 320,
            'The loop of the Auto Demo did not run as it should.', [outcomes, s.scenario, s.laps, seconds]);
            results.push({ test: 'Auto Demo loop', outcomes: outcomes, loopSeconds: seconds });
        }

        // Show Physics Shapes draws every body, and Reset leaves nothing behind.
        {
            resetFor('normal');
            s.setPhysicsShapes(true);
            const bodies = counts().bodies;
            check(s.shownShapes() === bodies && bodies === 13, 'Not every body has a physics shape to draw.',
                [s.shownShapes(), bodies]);
            s.setPhysicsShapes(false);
            check(s.shownShapes() === 0, 'The physics shapes were not hidden.');
            const state = JSON.stringify(counts());
            for (let i = 0; i < 10; i++) {
                s.scenario = SCENARIOS[i % SCENARIOS.length].key;
                s.resetSimulation();
                s.setPhysicsShapes(i % 2 === 0);
                advance(2);
                s.setPhysicsShapes(false);
                check(JSON.stringify(counts()) === state, 'Reset leaked objects.', [i, state, counts()]);
            }
            s.scenario = 'normal';
            s.resetSimulation();
            check(s.autoDemo && !s.paused && s.physicsTicks === 0 && s.shapesVisible && s.lidarEnabled && s.motionCorrection &&
                !s.scanMatching && !document.getElementById('matching').checked && s.scanMatch === null &&
                !s.mapWithTruth && s.avoidanceEnabled && s.rangeNoise === LidarModel.defaults.noise &&
                s.maxRange === LidarModel.defaults.maxRange && s.task.state === 'HOME' && s.scanCount === 0 &&
                s.grid.counts().occupied === 0 && document.getElementById('demo').checked &&
                document.getElementById('shapes').checked && document.getElementById('lidar').checked &&
                document.getElementById('scenario').value === 'normal' && document.getElementById('noise').value === '10',
            'Reset did not restore the initial state.');
            results.push({ test: 'Physics shapes and reset', bodies: bodies, counts: JSON.parse(state) });
        }
        console.table(results);
        return results;
    } finally {
        s.rayObserver = null;
        s.scenario = 'normal';
        s.resetSimulation();
        s.startLoop();
    }
}
