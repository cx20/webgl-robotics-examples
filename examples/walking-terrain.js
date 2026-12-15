// Static training surfaces in the gait controller's frame (+Z forward).
// The top of the original floor remains at y = 0. Keep the plateaus below
// the stance height tolerance so the same controller and stop test apply.
function walkingTerrain() {
    const kind = document.getElementById('terrain').value;
    const blocks = [];
    function add(from, to, start, end = start) {
        const angle = -Math.atan2(end - start, to - from);
        const height = 0.08;
        blocks.push({
            name: 'terrain-' + blocks.length,
            length: Math.hypot(to - from, end - start), width: 2, height, angle,
            y: (start + end - height * Math.cos(angle)) / 2,
            z: (from + to - height * Math.sin(angle)) / 2
        });
    }
    if (kind === 'slope') {
        add(0.58, 1.58, 0, 0.04);
        add(1.58, 5, 0.04);
    } else if (kind === 'step') {
        add(0.68, 5, 0.02);
    } else if (kind === 'rough') {
        [0.012, 0.024, 0.008, 0.016, 0.004, 0.018, 0.009, 0.015].forEach((h, i) =>
            add(0.62 + i * 0.26, 0.88 + i * 0.26, h));
    }
    return blocks;
}
