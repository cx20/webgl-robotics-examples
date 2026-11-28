const QuadrupedGait = (function () {
    const offsets = {
        crawl: [0.00, 0.25, 0.50, 0.75],
        trot: [0.00, 0.50, 0.50, 0.00]
    };

    function phase(time, frequency, offset) {
        return ((time * frequency + offset) % 1 + 1) % 1;
    }

    function footTarget(legIndex, time, options) {
        const gait = options.gait || 'crawl';
        const stride = options.stride || 0.12;
        const lift = options.lift || 0.08;
        const duty = gait === 'trot' ? 0.50 : 0.75;
        const legPhase = phase(time, options.frequency || 0.55, offsets[gait][legIndex]);
        let relativeZ;
        let liftY = 0;
        let contactExpected = true;
        if (legPhase < duty) {
            const progress = legPhase / duty;
            relativeZ = -stride / 2 + stride * progress;
        } else {
            contactExpected = false;
            const progress = (legPhase - duty) / (1 - duty);
            relativeZ = stride / 2 - stride * progress;
            liftY = lift * Math.sin(progress * Math.PI);
        }
        return {
            relativeZ: relativeZ,
            relativeY: QuadrupedKinematics.geometry.footHeight -
                QuadrupedKinematics.geometry.hipHeight + liftY,
            phase: legPhase,
            contactExpected: contactExpected
        };
    }

    return {
        footTarget: footTarget
    };
})();
