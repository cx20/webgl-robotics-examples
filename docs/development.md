# Structure, local use and tests

## Structure

```text
index.html
examples/
  catalog.js
  babylonjs/
    havok/
      cdn-loader.js
      robot_arm/
        index.html
        index.js
  threejs/
    physx/
      physx-common.js
      left-handed-math.js
      robot_arm/
        index.html
        index.js
  playcanvas/
    ammojs/
      ammo-common.js
      robot_arm/
        index.html
        index.js
  rhodonite/
    rapier/
      rhodonite-rapier-common.js
      robot_arm/
        index.html
        index.js
assets/
  models/
    gltf/
    urdf/
  screenshot/
docs/
  samples/
  engines/
tests/
  robot_arm.js
  threejs-physx/
  playcanvas-ammojs/
  rhodonite-rapier/
```

The layout follows [webgl-physics-examples](https://github.com/cx20/webgl-physics-examples):
`examples/<rendering-library>/<physics-engine>/<sample>/`.
Future engines should preserve the same robot dimensions, joint conventions and
controls. Model creation, joint control and rendering are separate functions in
the sample; no common framework is required yet. Model files that several
stacks load are kept once, in `assets/models/<format>/`, and the samples load
them by a relative path.

[`index.html`](../index.html) is the overview page. It builds its list from
[`examples/catalog.js`](../examples/catalog.js): a new sample needs a line there
and a picture in `assets/screenshot/`. Each sample has the link "All samples"
back to it, at the top of its panel.

The stacks of this repository:

| Stack | Folder | Tests | Notes |
|:--|:--|:--|:--|
| Babylon.js + Havok | [`examples/babylonjs/havok/`](../examples/babylonjs/havok/) | [`tests/`](../tests/) | [Robot Arm (3 DOF)](samples/robot_arm.md#physics-model) |
| three.js + PhysX | [`examples/threejs/physx/`](../examples/threejs/physx/) | [`tests/threejs-physx/`](../tests/threejs-physx/) | [three.js + PhysX](engines/threejs-physx.md) |
| PlayCanvas + Ammo.js | [`examples/playcanvas/ammojs/`](../examples/playcanvas/ammojs/) | [`tests/playcanvas-ammojs/`](../tests/playcanvas-ammojs/) | [PlayCanvas + Ammo.js](engines/playcanvas-ammojs.md) |
| Rhodonite + Rapier | [`examples/rhodonite/rapier/`](../examples/rhodonite/rapier/) | [`tests/rhodonite-rapier/`](../tests/rhodonite-rapier/) | [Rhodonite + Rapier](engines/rhodonite-rapier.md) |

## Local use

No build step or package installation is required. Serve the repository with any
static HTTP server (for example `python -m http.server 8000`), then open
`http://localhost:8000/examples/<rendering-library>/<physics-engine>/<sample>/`,
for example `http://localhost:8000/examples/babylonjs/havok/robot_arm/`.
The page of each sample under [samples/](samples/) has its URLs.
Use localhost or HTTPS for WebGPU. Opening HTML via `file:` is not supported.
An internet connection is needed for CDN JavaScript and WASM.

## Four-engine comparison

Open [the comparison page](../examples/compare/) at
`http://localhost:8000/examples/compare/` after starting the server. The four
embedded IK examples use WebGL and the same 240 Hz motion. The page waits for
all four simulations, resets them, and starts paused. Each frame runs the same
number of steps on every engine. The page caps catch-up at 50 ms per frame,
so a slow device may run below real time. The clock shows simulated time.

The position and orientation errors compare the physical tool with the moving
target. The initial large error is the distance from Home to the demo's starting
pose. Timing covers control and physics calls, averaged over up to 240 steps.
It excludes drawing and is affected by browser scheduling and the other views.
Use it to investigate trends on the same machine. Reset clears the timing window.
The comparison shares a clock only when a sample is embedded with `?compare`.

## Pinned dependencies

- Babylon.js **9.38.0**, loaded as a classic script from jsDelivr.
- `@babylonjs/havok` **1.3.14**, with matching UMD JavaScript and WASM URLs.
- WebGPU shader translators from the Babylon.js **9.38.0** tag, also via jsDelivr.
- PlayCanvas **2.24.3**, with its Ammo WASM glue and binary from the matching
  PlayCanvas Engine **2.24.3** tag.
- Rhodonite **0.28.2**, loaded as ESM from jsDelivr.
- `@dimforge/rapier3d-compat` **0.21.0**, including Rapier's bundled WASM.

The Babylon.js HTML script URLs are the single source of truth for its
dependency versions.
[`cdn-loader.js`](../examples/babylonjs/havok/cdn-loader.js) derives the adjacent
Havok WASM URL and Babylon shader-translator URLs from the actually loaded script
URLs. Versioned query strings on that loader and each sample entry point prevent
an older cached entry script from pairing assets from a different release. The
PlayCanvas import map and `ammo-common.js` pin the corresponding engine and Ammo
asset tag. The Rhodonite / Rapier import maps and
`rhodonite-rapier-common.js` pin the remaining dependency pair.

The versions of three.js and PhysX are in the page of [three.js + PhysX](engines/threejs-physx.md).

## GitHub Pages

Publish from **Settings > Pages > Deploy from a branch > main > / (root)**.
GitHub serves the HTML and JavaScript directly, without a custom Actions workflow.
The samples are under `https://cx20.github.io/webgl-robotics-examples/examples/<rendering-library>/<physics-engine>/<sample>/`, for example:

https://cx20.github.io/webgl-robotics-examples/examples/babylonjs/havok/robot_arm/

## Tests

GitHub Actions runs all the tests on every push
([`tests.yml`](../.github/workflows/tests.yml)): the Node tests below, and the
browser tests of each stack in a headless Chromium with software WebGL.

To run the browser tests locally, install Playwright once and start the runner.
It serves the repository itself and loads the libraries from the CDN.

```text
npm install --no-save --no-package-lock playwright@1.63.0
npx playwright install chromium
node tests/browser.cjs
node tests/browser.cjs --stack=threejs/physx robot_arm cart_pole
```

`--smoke` only opens each page and waits for its controls. `--shard=1/4` runs a
quarter of the tests. WebGPU is not covered.

Run `node --test tests/*.test.cjs` for the final IK iteration, the Robot Lab
recovery and wrist clearance checks, and the list of the overview page. The tests use Node's built-in
test runner and the repository's own math modules. They need no network access.

For the new controls, open Humanoid Robot, Quadruped Robot or Pick and Place
and run the following in the console after the controls become active. It
checks the free balance trial, the three courses or a shifted pick, then
restores the default scenario.

```javascript
(await import('../../../../tests/interactive.js')).runInteractiveTests();
```

Every sample has a regression test in [`tests/`](../tests/), one file for each stack.
Open the sample, wait for the controls, then run its test in the browser console. For the Robot Arm (3 DOF):

```javascript
(await import('../../../../tests/robot_arm.js')).runRobotArmTests();
```

The page of each sample has its line, and its results under "Validation".

The dependency-free regression checks pause each sample's fixed-step loop,
exercise the actual physics world, then reset and resume the sample. A failure
throws an error. The tests directly step the selected engine only to accelerate
simulation time; production uses the normal render update.

[Back to the overview](../README.md)
