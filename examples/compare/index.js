'use strict';

const byId = id => document.getElementById(id);
const panels = [
    ['Babylon.js · Havok', 'babylonjs/havok'],
    ['three.js · PhysX', 'threejs/physx'],
    ['PlayCanvas · Ammo.js', 'playcanvas/ammojs'],
    ['Rhodonite · Rapier', 'rhodonite/rapier']
].map(([name, path]) => {
    const card = document.querySelector('template').content.firstElementChild.cloneNode(true);
    const link = card.querySelector('a');
    const frame = card.querySelector('iframe');
    card.querySelector('h2').textContent = name;
    link.href = '../' + path + '/inverse_kinematics/';
    frame.title = name;
    frame.src = link.href + '?compare&renderer=webgl';
    document.querySelector('main').appendChild(card);
    return { frame, error: card.querySelector('span'), timing: card.querySelector('output') };
});

let ticks = 0;
let playing = false;
let then = 0;
let remainder = 0;
function play(enabled) {
    playing = enabled;
    then = performance.now();
    byId('play').textContent = playing ? 'Pause' : 'Play';
    byId('step').disabled = playing;
}

function advance(count) {
    for (const panel of panels) {
        const result = panel.sim.advance(count);
        if (panel.sim.ticks !== ticks + count) {
            play(false);
            byId('play').disabled = byId('step').disabled = true;
            byId('status').hidden = false;
            byId('status').textContent = panel.frame.title + ' is out of sync. Reset to start again.';
            return;
        }
        panel.error.textContent = 'Error · ' + result.error;
        if (count) {
            panel.samples.push(result.elapsed);
            panel.batches.push(count);
            panel.steps += count;
            while (panel.steps > 240) {
                panel.steps -= panel.batches.shift();
                panel.samples.shift();
            }
            const total = panel.samples.reduce((sum, ms) => sum + ms, 0);
            panel.timing.textContent = (total / panel.steps).toFixed(2) + ' ms/step';
        }
    }
    ticks += count;
    byId('time').textContent = (ticks / 240).toFixed(3) + ' s';
}

function reset() {
    play(false);
    byId('status').hidden = true;
    byId('play').disabled = false;
    ticks = remainder = 0;
    for (const panel of panels) {
        panel.sim.reset();
        panel.samples = [];
        panel.batches = [];
        panel.steps = 0;
        panel.timing.textContent = '— ms/step';
    }
    advance(0);
}

function frame(now) {
    if (playing) {
        remainder += Math.min(50, Math.max(0, now - then)) * 0.24;
        then = now;
        const count = Math.floor(remainder);
        remainder -= count;
        if (count) advance(count);
    }
    requestAnimationFrame(frame);
}

byId('play').onclick = () => play(!playing);
byId('step').onclick = () => advance(1);
byId('reset').onclick = reset;
const started = performance.now();
function ready() {
    for (const panel of panels) {
        const win = panel.frame.contentWindow;
        panel.sim = win.comparison;
        const problem = win.document.querySelector('#error:not([hidden])');
        if (panel.sim) panel.error.textContent = 'Ready';
        else if (problem?.textContent) panel.error.textContent = problem.textContent;
    }
    if (panels.every(panel => panel.sim)) {
        byId('status').hidden = true;
        byId('play').disabled = byId('reset').disabled = false;
        reset();
        requestAnimationFrame(frame);
    } else {
        if (performance.now() - started > 30000) {
            byId('status').textContent = 'Still waiting for a simulation. Check WebGL and CDN access in the individual sample links.';
        }
        setTimeout(ready, 250);
    }
}
ready();
