(function () {
  'use strict';

  const byId = (id) => document.getElementById(id);
  const slider = byId('input');
  const fileInput = byId('urdf');
  const reset = byId('reset');
  const status = byId('status');
  const error = byId('error');
  const deg = (value) => value * 180 / Math.PI;
  const rad = (value) => value * Math.PI / 180;
  const clamp = (value, min, max) => Math.min(max, Math.max(min, value));
  // Angles are radians internally. Values come from the Revo2 right-hand index joint specs.
  const builtIn = { multiplier: 1.155, offset: 0, proximal: [0, 1.41], distal: [0, 1.63] };
  let model = builtIn;

  function readModel(text) {
    const root = new DOMParser().parseFromString(text, 'application/xml').documentElement;
    if (root.localName !== 'robot') throw new Error('Expected a valid URDF robot.');
    const joints = [...root.children].filter((element) => element.localName === 'joint');
    const joint = (name) => joints.find((element) => element.getAttribute('name') === name);
    const proximal = joint('right_index_proximal_joint');
    const distal = joint('right_index_distal_joint');
    const mimic = distal?.querySelector('mimic');
    if (proximal?.getAttribute('type') !== 'revolute' || distal?.getAttribute('type') !== 'revolute' ||
        mimic?.getAttribute('joint') !== 'right_index_proximal_joint') {
      throw new Error('Expected the Revo2 right index-finger mimic pair.');
    }
    function number(element, name, fallback) {
      const raw = element?.getAttribute(name);
      const value = raw == null ? fallback : raw.trim() === '' ? NaN : Number(raw);
      if (!Number.isFinite(value)) throw new Error('Invalid or absent URDF number: ' + name);
      return value;
    }
    function bounds(jointNode) {
      const limit = jointNode.querySelector('limit');
      const range = [number(limit, 'lower'), number(limit, 'upper')];
      if (range[0] > range[1]) throw new Error('Joint limit lower exceeds upper.');
      return range;
    }
    return {
      multiplier: number(mimic, 'multiplier', 1), offset: number(mimic, 'offset', 0),
      proximal: bounds(proximal), distal: bounds(distal)
    };
  }

  function start() {
    const B = window.BABYLON;
    if (!B || !B.Engine.isSupported()) throw new Error('Babylon.js or WebGL is unavailable.');
    const canvas = byId('view');
    const engine = new B.Engine(canvas, true);
    const scene = new B.Scene(engine);
    scene.clearColor = new B.Color4(0.071, 0.12, 0.18, 1);
    const v = (x, y, z) => new B.Vector3(x, y, z);
    const camera = new B.ArcRotateCamera('camera', -1.9, 1.2, 10, v(0.5, 1.5, 0), scene);
    camera.lowerRadiusLimit = 5;
    camera.upperRadiusLimit = 17;
    camera.wheelDeltaPercentage = 0.025;
    camera.attachControl(canvas, true);
    new B.HemisphericLight('sky', v(0, 1, 0), scene).intensity = 0.85;
    new B.DirectionalLight('key', v(-1, -2, 1), scene).intensity = 1.25;
    function material(name, hex) {
      const mat = new B.StandardMaterial(name, scene);
      mat.diffuseColor = B.Color3.FromHexString(hex);
      mat.specularColor = new B.Color3(0.25, 0.25, 0.25);
      return mat;
    }
    const baseMaterial = material('base', '#526A84');
    const hingeMaterial = material('hinges', '#BACBDA');
    const proximalMaterial = material('proximal', '#43CDBD');
    const distalMaterial = material('distal', '#F8A64C');

    function box(name, width, height, depth, parent, position, mat) {
      const mesh = B.MeshBuilder.CreateBox(name, { width, height, depth }, scene);
      mesh.parent = parent;
      mesh.position = position;
      mesh.material = mat;
      return mesh;
    }
    function hinge(name, parent) {
      const mesh = B.MeshBuilder.CreateCylinder(name, { diameter: 0.56, height: 0.72 }, scene);
      mesh.parent = parent;
      mesh.rotation.x = Math.PI / 2;
      mesh.material = hingeMaterial;
    }
    box('platform', 3.1, 0.24, 2.4, null, v(0, -0.43, 0), baseMaterial);
    box('fixed palm', 1.45, 0.97, 0.92, null, v(0, 0.12, 0), baseMaterial);

    const proximal = new B.TransformNode('proximal pivot', scene);
    proximal.position = v(0, 0.64, 0);
    const distal = new B.TransformNode('distal pivot', scene);
    distal.parent = proximal;
    distal.position = v(0, 1.48, 0);
    const tip = new B.TransformNode('tip', scene);
    tip.parent = distal;
    tip.position = v(0, 1.14, 0);
    hinge('base hinge', proximal);
    hinge('tip hinge', distal);
    box('proximal link', 0.43, 1.40, 0.53, proximal, v(0, 0.74, 0), proximalMaterial);
    box('distal link', 0.38, 1.05, 0.48, distal, v(0, 0.55, 0), distalMaterial);
    const pad = B.MeshBuilder.CreateSphere('tip cap', { diameter: 0.38 }, scene);
    pad.parent = distal;
    pad.position = v(0, 1.06, 0);
    pad.material = distalMaterial;

    for (let i = -5; i <= 5; i += 1) {
      const gridX = B.MeshBuilder.CreateLines('grid x', { points: [v(-4, -0.57, i * 0.75), v(4, -0.57, i * 0.75)] }, scene);
      const gridZ = B.MeshBuilder.CreateLines('grid z', { points: [v(i * 0.75, -0.57, -4), v(i * 0.75, -0.57, 4)] }, scene);
      gridX.color = gridZ.color = B.Color3.FromHexString('#2B4359');
    }

    function apply() {
      const input = clamp(rad(slider.valueAsNumber), ...model.proximal);
      const commanded = model.multiplier * input + model.offset;
      const local = clamp(commanded, ...model.distal);
      // Both visual pivots bend in one plane; the distal rotation is relative to its parent.
      proximal.rotation.z = -input;
      distal.rotation.z = -local;
      byId('proximal').value = deg(input).toFixed(2) + '°';
      byId('distal').value = deg(local).toFixed(2) + '°' + (local === commanded ? '' : ' (limit)');
    }

    function configure(next) {
      model = next;
      slider.min = String(deg(model.proximal[0]));
      slider.max = String(deg(model.proximal[1]));
      // Continuous range preserves the exact joint limits.
      slider.step = 'any';
      const offset = deg(model.offset);
      byId('rule').textContent = 'Distal = ' + model.multiplier + ' × proximal ' +
        (offset < 0 ? '− ' : '+ ') + Math.abs(offset).toFixed(2) + '°, limited to ' +
        deg(model.distal[0]).toFixed(2) + '°–' + deg(model.distal[1]).toFixed(2) + '°.';
      slider.value = String(clamp(30, Number(slider.min), Number(slider.max)));
      apply();
    }

    let readVersion = 0;
    fileInput.addEventListener('change', async () => {
      const file = fileInput.files[0];
      if (!file) return;
      const version = ++readVersion;
      fileInput.value = '';
      error.hidden = true;
      try {
        if (file.size > 2 * 1024 * 1024) throw new Error('Choose a URDF smaller than 2 MiB.');
        const next = readModel(await file.text());
        if (version !== readVersion) return;
        configure(next);
        status.textContent = 'Using joint parameters from ' + file.name + '.';
      } catch (cause) {
        if (version !== readVersion) return;
        error.textContent = cause.message + ' Kept the current joint model.';
        error.hidden = false;
      }
    });
    slider.addEventListener('input', apply);
    reset.addEventListener('click', () => {
      slider.value = String(clamp(30, Number(slider.min), Number(slider.max)));
      apply();
    });

    configure(builtIn);
    slider.disabled = fileInput.disabled = reset.disabled = false;
    status.textContent = 'Using the built-in Revo2 index-finger parameters.';
    window.addEventListener('resize', () => engine.resize());
    engine.runRenderLoop(() => scene.render());

    // Console tests use the scene transforms rather than trusting the HTML readout.
    window.revo2MimicDemo = {
      pose: () => {
        tip.computeWorldMatrix(true);
        return {
          proximal: deg(-proximal.rotation.z),
          distal: deg(-distal.rotation.z),
          tip: tip.getAbsolutePosition().asArray()
        };
      }
    };
  }

  try {
    start();
  } catch (cause) {
    status.textContent = 'The 3D demo could not start.';
    error.textContent = cause.message;
    error.hidden = false;
  }
}());
