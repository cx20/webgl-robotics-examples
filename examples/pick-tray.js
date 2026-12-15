// Plan view of the 720 mm tray. Commit the new initial condition on release,
// so dragging does not rebuild the physics scene on every pointer event.
function setupPickTray(commit) {
    const tray = document.getElementById('pick-pad');
    const marker = tray.querySelector('span');
    const output = document.getElementById('pick-offset');
    let offset = [0, 0];
    const clamp = v => Math.max(-150, Math.min(150, Math.round(v)));
    function show([x, z]) {
        marker.style.left = (50 + x / 7.2) + '%';
        marker.style.top = (50 - z / 7.2) + '%';
        output.textContent = 'X ' + x + ' / Z ' + z + ' mm';
    }
    function apply(next) {
        offset = next;
        show(offset);
        commit(offset[0] / 1000, offset[1] / 1000);
    }
    function point(event) {
        const rect = tray.getBoundingClientRect();
        // Use the content box so clicking the visual centre restores the default.
        const left = rect.left + tray.clientLeft, top = rect.top + tray.clientTop;
        return [clamp(((event.clientX - left) / tray.clientWidth - 0.5) * 720),
            clamp((0.5 - (event.clientY - top) / tray.clientHeight) * 720)];
    }
    tray.addEventListener('pointerdown', event => {
        if (!event.isPrimary || event.button !== 0) return;
        tray.setPointerCapture(event.pointerId);
        show(point(event));
    });
    tray.addEventListener('pointermove', event => {
        if (tray.hasPointerCapture(event.pointerId)) show(point(event));
    });
    tray.addEventListener('pointerup', event => {
        if (tray.hasPointerCapture(event.pointerId)) apply(point(event));
    });
    tray.addEventListener('pointercancel', () => show(offset));
    tray.addEventListener('keydown', event => {
        const delta = { ArrowLeft: [-10, 0], ArrowRight: [10, 0], ArrowUp: [0, 10], ArrowDown: [0, -10] }[event.key];
        if (!delta) return;
        event.preventDefault();
        apply(offset.map((v, i) => clamp(v + delta[i])));
    });
    document.getElementById('pick-centre').addEventListener('click', () => apply([0, 0]));
    show(offset);
}
