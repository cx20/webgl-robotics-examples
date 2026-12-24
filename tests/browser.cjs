// Runs the browser tests of the samples in a headless Chromium. It needs Playwright:
//   npm install --no-save playwright && npx playwright install chromium
//   node tests/browser.cjs [--smoke] [--stack=threejs/physx] [--shard=1/2] [sample ...]
// --smoke only opens each page and waits for its controls.
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');
const { parseArgs } = require('node:util');
const { chromium } = require('playwright');

const ROOT = path.join(__dirname, '..');
const LOAD_TIMEOUT = 60_000;
const TEST_TIMEOUT = 20 * 60_000;
const STACKS = {
    'babylonjs/havok': '',
    'threejs/physx': 'threejs-physx/',
    'playcanvas/ammojs': 'playcanvas-ammojs/',
    'rhodonite/rapier': 'rhodonite-rapier/',
    'babylonjs/kinematics': ''
};
// Samples that tests/interactive.js supports.
const INTERACTIVE = ['humanoid_robot', 'quadruped_robot', 'pick_and_place'];
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.gltf': 'model/gltf+json' };

const { values: options, positionals } = parseArgs({
    allowPositionals: true,
    options: {
        smoke: { type: 'boolean', default: false },
        stack: { type: 'string', multiple: true, default: Object.keys(STACKS) },
        shard: { type: 'string', default: '1/1' }
    }
});

function listJobs() {
    const jobs = [];
    for (const stack of options.stack) {
        if (!(stack in STACKS)) throw new Error('Unknown stack: ' + stack);
        const folder = path.join(ROOT, 'examples', stack);
        for (const entry of fs.readdirSync(folder, { withFileTypes: true })) {
            const sample = entry.name;
            if (!entry.isDirectory() || positionals.length && !positionals.includes(sample)) continue;
            const page = '/examples/' + stack + '/' + sample + '/';
            if (options.smoke) {
                jobs.push({ name: stack + '/' + sample, page });
                continue;
            }
            jobs.push({ name: stack + '/' + sample, page, test: '/tests/' + STACKS[stack] + sample + '.js' });
            if (stack !== 'babylonjs/kinematics' && INTERACTIVE.includes(sample)) {
                jobs.push({ name: stack + '/' + sample + ' (interactive)', page, test: '/tests/interactive.js' });
            }
        }
    }
    const [index, count] = options.shard.split('/').map(Number);
    if (!(index >= 1 && index <= count)) throw new Error('Use --shard=<index>/<count>.');
    return jobs.filter((job, i) => i % count === index - 1);
}

function serve() {
    const server = http.createServer((request, response) => {
        let file = path.join(ROOT, decodeURIComponent(new URL(request.url, 'http://localhost').pathname));
        if (file.endsWith(path.sep)) file += 'index.html';
        fs.readFile(file, (error, body) => {
            response.writeHead(error ? 404 : 200,
                { 'Content-Type': TYPES[path.extname(file)] || 'application/octet-stream' });
            response.end(body);
        });
    });
    return new Promise(resolve => server.listen(0, '127.0.0.1', () => resolve(server)));
}

// Holds the frames of a page from the moment its controls are ready until its
// test starts. Otherwise the number of physics steps before the test depends on
// the speed of the machine, and with it the state that the test starts from.
function holdFrames() {
    const request = window.requestAnimationFrame.bind(window);
    const held = [];
    let holding = true;
    window.requestAnimationFrame = callback => request(time => {
        const controls = document.querySelector('#controls');
        if (holding && controls && !controls.disabled) held.push(callback);
        else callback(time);
    });
    window.releaseFrames = () => {
        holding = false;
        held.splice(0).forEach(callback => window.requestAnimationFrame(callback));
    };
}

function withTimeout(promise, ms, message) {
    let timer;
    const timeout = new Promise((resolve, reject) => {
        timer = setTimeout(() => reject(new Error(message)), ms);
    });
    return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

async function runTest(page, test) {
    const source = fs.readFileSync(path.join(ROOT, test), 'utf8');
    // The Revo2 test is a plain script for the console; the others are modules.
    if (!/^export /m.test(source)) return page.evaluate(source);
    return page.evaluate(async url => {
        const names = Object.entries(await import(url))
            .filter(([name, value]) => /^run\w*Tests$/.test(name) && typeof value === 'function');
        if (names.length !== 1) throw new Error(url + ' must export one run...Tests function.');
        const result = names[0][1]();
        window.releaseFrames();
        await result;
    }, test);
}

async function runJob(browser, origin, job) {
    const page = await browser.newPage({ viewport: { width: 1000, height: 640 } });
    const problems = [];
    page.on('pageerror', error => problems.push('Page error: ' + error.message));
    page.on('console', message => {
        if (message.type() === 'error') problems.push('Console: ' + message.text() + ' ' + message.location().url);
    });
    try {
        if (job.test) await page.addInitScript(holdFrames);
        await page.goto(origin + job.page + '?renderer=webgl', { timeout: LOAD_TIMEOUT });
        await page.waitForFunction(() => {
            const error = document.querySelector('#error');
            if (error && !error.hidden && error.textContent) throw new Error(error.textContent);
            const controls = document.querySelector('#controls');
            return controls ? !controls.disabled : window.revo2MimicDemo;
        }, null, { timeout: LOAD_TIMEOUT, polling: 200 });
        if (job.test) {
            await withTimeout(runTest(page, job.test), TEST_TIMEOUT, 'The test took too long.');
        } else {
            // Leave time for the first frames.
            await page.waitForTimeout(500);
        }
    } catch (error) {
        problems.unshift(error.message);
    }
    return problems;
}

async function main() {
    const jobs = listJobs();
    if (!jobs.length) throw new Error('No sample matches.');
    const server = await serve();
    const origin = 'http://127.0.0.1:' + server.address().port;
    let failed = 0;
    for (const job of jobs) {
        const start = Date.now();
        // A browser of its own for each job: a hung page cannot hold up the next one.
        // --use-angle=swiftshader is left out on purpose: it also moves 2D canvases to
        // the software GPU, where getImageData returned pixels that were cleared before.
        const browser = await chromium.launch({ args: ['--enable-unsafe-swiftshader'] });
        const problems = await runJob(browser, origin, job);
        await browser.close();
        const seconds = ((Date.now() - start) / 1000).toFixed(1);
        console.log((problems.length ? 'FAIL ' : 'ok   ') + job.name + ' (' + seconds + ' s)');
        for (const problem of problems) console.log('     ' + problem);
        if (problems.length) failed++;
    }
    server.close();
    console.log((jobs.length - failed) + ' of ' + jobs.length + ' passed');
    if (failed) process.exitCode = 1;
}

main().catch(error => {
    console.error(error);
    process.exit(1);
});
