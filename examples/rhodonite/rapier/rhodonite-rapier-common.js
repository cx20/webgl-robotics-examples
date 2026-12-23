import Rn from 'rhodonite';
import RAPIER from 'rapier3d';

export const RHODONITE_VERSION = '0.28.2';
export const RAPIER_VERSION = '0.21.0';
export const RAPIER_URL =
    'https://cdn.jsdelivr.net/npm/@dimforge/rapier3d-compat@' +
    RAPIER_VERSION + '/dist/rapier.mjs';

export const DEG = Math.PI / 180;
export const GRAVITY = -9.81;

// Reflection in Z, in either direction between task space and the engine.
export function mirrorPoint(v) {
    return { x: v.x, y: v.y, z: -v.z };
}

// Rotation axes (including angular velocities) are axial, not polar vectors.
export function mirrorAxis(v) {
    return { x: -v.x, y: -v.y, z: v.z };
}

export function mirrorRotation(q) {
    return { x: -q.x, y: -q.y, z: q.z, w: q.w };
}

export async function loadRapier() {
    await RAPIER.init();
    return RAPIER;
}

export async function createApp(canvas, requestedRenderer) {
    const requested = requestedRenderer || 'auto';
    if (!['auto', 'webgl', 'webgpu'].includes(requested)) {
        throw new Error('Unknown renderer. Use auto, webgl or webgpu.');
    }
    const attempts = requested === 'webgpu'
        ? ['webgpu']
        : requested === 'webgl'
            ? ['webgl']
            : ['webgpu', 'webgl'];
    let engine;
    let renderer;
    let lastError;
    for (const attempt of attempts) {
        try {
            engine = await Rn.Engine.init({
                backend: attempt === 'webgpu'
                    ? Rn.RenderBackend.WebGPU
                    : Rn.RenderBackend.WebGL2,
                canvas: canvas,
                config: new Rn.Config({
                    cgApiDebugConsoleOutput: false
                })
            });
            renderer = attempt === 'webgpu' ? 'WebGPU' : 'WebGL 2';
            break;
        } catch (error) {
            lastError = error;
            if (requested !== 'auto') {
                throw error;
            }
        }
    }
    if (!engine) {
        throw lastError || new Error('Could not initialize Rhodonite.');
    }
    const expression = new Rn.Expression();
    const renderPass = new Rn.RenderPass(engine);
    renderPass.clearColor = Rn.Vector4.fromCopy4(0.97, 0.98, 0.99, 1);
    renderPass.toClearColorBuffer = true;
    renderPass.toClearDepthBuffer = true;
    expression.addRenderPasses([renderPass]);
    return { Rn, engine, expression, renderPass, renderer };
}

export function resizeApp(app, canvas) {
    const bounds = canvas.parentElement.getBoundingClientRect();
    app.engine.resizeCanvas(
        Math.max(1, Math.round(bounds.width)),
        Math.max(1, Math.round(bounds.height)));
}

export function refreshEntities(app, entities) {
    app.renderPass.clearEntities();
    app.renderPass.addEntities(entities);
}

export function render(app) {
    app.engine.process([app.expression]);
}

// Materials of physics shapes: createMesh draws a mesh with such a material
// as the lines of its wireframe. The samples use magenta lines: white lines,
// as in the samples of the other engines, do not show on their light surfaces.
const wireframeMaterials = new WeakSet();
// A wireframe is drawn this much outside its shape, so the surface of a mesh
// of the same size does not hide it.
const WIREFRAME_MARGIN = 0.001;

export function createMaterial(engine, hex, options) {
    const material = Rn.MaterialHelper.createPbrUberMaterial(engine, {
        isLighting: options?.wireframe ? false : options?.lighting ?? true,
        isShadow: options?.shadow ?? false
    });
    if (options?.wireframe) wireframeMaterials.add(material);
    const value = Number.parseInt(hex.replace('#', ''), 16);
    const opacity = options?.opacity ?? 1;
    material.setParameter('baseColorFactor', Rn.Vector4.fromCopy4(
        ((value >> 16) & 255) / 255,
        ((value >> 8) & 255) / 255,
        (value & 255) / 255,
        opacity));
    material.setParameter('metallicRoughnessFactor',
        Rn.Vector2.fromCopy2(options?.metallic ?? 0, options?.roughness ?? 0.72));
    if (opacity < 1) {
        material.alphaMode = Rn.AlphaMode.Blend;
        material.zWriteWhenBlend = false;
    }
    return material;
}

// The lines of the wireframe of a box, cylinder or sphere, as pairs of points:
// the edges of a box and a diagonal of each face, the rims and spokes of a
// cylinder (axis along Y), and meridians and parallels of a sphere.
function wireframeLines(options) {
    const lines = [];
    const add = function (a, b) { lines.push(a[0], a[1], a[2], b[0], b[1], b[2]); };
    const circle = function (radius, place) {
        const segments = 32;
        for (let index = 0; index < segments; index++) {
            const from = index / segments * Math.PI * 2;
            const to = (index + 1) / segments * Math.PI * 2;
            add(place(radius * Math.cos(from), radius * Math.sin(from)),
                place(radius * Math.cos(to), radius * Math.sin(to)));
        }
    };
    if (options.type === 'box') {
        const x = options.size.x / 2 + WIREFRAME_MARGIN;
        const y = options.size.y / 2 + WIREFRAME_MARGIN;
        const z = options.size.z / 2 + WIREFRAME_MARGIN;
        for (const a of [-1, 1]) {
            for (const b of [-1, 1]) {
                add([-x, a * y, b * z], [x, a * y, b * z]);
                add([a * x, -y, b * z], [a * x, y, b * z]);
                add([a * x, b * y, -z], [a * x, b * y, z]);
            }
            add([a * x, -y, -z], [a * x, y, z]);
            add([-x, a * y, -z], [x, a * y, z]);
            add([-x, -y, a * z], [x, y, a * z]);
        }
    } else if (options.type === 'cylinder') {
        const radius = options.radius + WIREFRAME_MARGIN;
        const y = options.height / 2 + WIREFRAME_MARGIN;
        for (const side of [-1, 1]) {
            circle(radius, function (u, v) { return [u, side * y, v]; });
        }
        for (let index = 0; index < 12; index++) {
            const angle = index / 12 * Math.PI * 2;
            const u = radius * Math.cos(angle);
            const v = radius * Math.sin(angle);
            add([u, -y, v], [u, y, v]);
            add([0, -y, 0], [u, -y, v]);
            add([0, y, 0], [u, y, v]);
        }
    } else if (options.type === 'sphere') {
        const radius = options.radius + WIREFRAME_MARGIN;
        for (let index = 0; index < 4; index++) {
            const angle = index / 4 * Math.PI;
            circle(radius, function (u, v) {
                return [u * Math.cos(angle), v, u * Math.sin(angle)];
            });
        }
        for (const latitude of [-Math.PI / 4, 0, Math.PI / 4]) {
            circle(radius * Math.cos(latitude), function (u, v) {
                return [u, radius * Math.sin(latitude), v];
            });
        }
    } else {
        throw new Error('No wireframe for the Rhodonite mesh type: ' + options.type);
    }
    return lines;
}

function createWireframe(engine, options) {
    const primitive = Rn.Primitive.createPrimitive(engine, {
        attributes: [new Float32Array(wireframeLines(options))],
        attributeSemantics: [Rn.VertexAttribute.Position.XYZ],
        primitiveMode: Rn.PrimitiveMode.Lines,
        material: options.material
    });
    return Rn.MeshHelper.createShape(engine, primitive);
}

export function createMesh(engine, options) {
    let entity;
    if (wireframeMaterials.has(options.material)) {
        entity = createWireframe(engine, options);
    } else if (options.type === 'box') {
        entity = Rn.MeshHelper.createCube(engine, {
            widthVector: Rn.Vector3.fromCopy3(
                options.size.x, options.size.y, options.size.z),
            material: options.material
        });
    } else if (options.type === 'cylinder') {
        entity = Rn.MeshHelper.createCylinder(engine, {
            radiusBottom: options.radius,
            radiusTop: options.radius,
            height: options.height,
            radialSegments: options.radialSegments ?? 32,
            material: options.material
        });
    } else if (options.type === 'sphere') {
        entity = Rn.MeshHelper.createSphere(engine, {
            radius: options.radius,
            widthSegments: options.widthSegments ?? 32,
            heightSegments: options.heightSegments ?? 20,
            material: options.material
        });
    } else if (options.type === 'plane') {
        entity = Rn.MeshHelper.createPlane(engine, {
            width: options.width,
            height: options.height,
            material: options.material
        });
    } else {
        throw new Error('Unknown Rhodonite mesh type: ' + options.type);
    }
    if (options.position) {
        entity.position = Rn.Vector3.fromCopy3(
            options.position.x, options.position.y, options.position.z);
    }
    if (options.rotation) {
        entity.rotation = Rn.Quaternion.fromCopy4(
            options.rotation.x, options.rotation.y,
            options.rotation.z, options.rotation.w);
    }
    return entity;
}

// Orbit settings use the Babylon.js ArcRotateCamera frame (angles in radians).
export function createStage(app, canvas, view = {
    alpha: -Math.PI / 2, beta: 72 * DEG, radius: 5.2, target: [0, 1.25, 0],
    fov: 55 * DEG
}) {
    const entities = [];
    const target = Rn.createGroupEntity(app.engine);
    let [tx, ty, tz] = view.target;
    target.position = Rn.Vector3.fromCopy3(tx, ty, -tz);
    const light = Rn.createLightEntity(app.engine);
    light.getLight().type = Rn.LightType.Directional;
    light.getLight().color = Rn.Vector3.fromCopy3(1, 0.98, 0.94);
    light.getLight().intensity = 3.0;
    light.getLight().range = 20;
    light.getLight().castShadow = true;
    light.eulerAngles = Rn.Vector3.fromCopy3(45 * DEG, 30 * DEG, 0);
    const fill = Rn.createLightEntity(app.engine);
    fill.getLight().type = Rn.LightType.Directional;
    fill.getLight().color = Rn.Vector3.fromCopy3(0.55, 0.68, 0.9);
    fill.getLight().intensity = 0.8;
    fill.eulerAngles = Rn.Vector3.fromCopy3(-30 * DEG, -110 * DEG, 0);
    const camera = Rn.createCameraEntity(app.engine, true);
    camera.getCamera().zNear = 0.05;
    camera.getCamera().zFar = 100;
    const initialAlpha = view.alpha ?? -Math.PI / 2.5;
    const initialBeta = view.beta ?? Math.PI / 2.9;
    let alpha = initialAlpha;
    let beta = initialBeta;
    let radius = view.radius;
    let nearest = view.nearest ?? 2.5;
    let dragging = false;
    let previousX = 0;
    let previousY = 0;
    function updateCamera() {
        const x = Math.cos(alpha) * Math.sin(beta);
        const y = Math.cos(beta);
        const z = -Math.sin(alpha) * Math.sin(beta);
        camera.position = Rn.Vector3.fromCopy3(tx + radius * x, ty + radius * y, -tz + radius * z);
        camera.getCamera().direction = Rn.Vector3.fromCopy3(
            -x, -y, -z);
        camera.getCamera().up = Rn.Vector3.fromCopy3(0, 1, 0);
    }
    function resize() {
        resizeApp(app, canvas);
        const bounds = canvas.parentElement.getBoundingClientRect();
        const aspect = Math.max(0.1, bounds.width / Math.max(1, bounds.height));
        camera.getCamera().aspect = aspect;
        const fovy = view.horizontalFov
            ? 2 * Math.atan(Math.tan(view.horizontalFov / 2) / aspect)
            : view.fov ?? 0.8;
        camera.getCamera().setFovyAndChangeFocalLength(fovy / DEG);
    }
    canvas.addEventListener('pointerdown', function (event) {
        dragging = true;
        previousX = event.clientX;
        previousY = event.clientY;
        canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', function (event) {
        if (!dragging) return;
        alpha -= (event.clientX - previousX) * 0.35 * DEG;
        beta = Math.min(95 * DEG, Math.max(
            10 * DEG, beta - (event.clientY - previousY) * 0.2 * DEG));
        previousX = event.clientX;
        previousY = event.clientY;
        updateCamera();
    });
    canvas.addEventListener('pointerup', function () { dragging = false; });
    canvas.addEventListener('pointercancel', function () { dragging = false; });
    canvas.addEventListener('wheel', function (event) {
        event.preventDefault();
        radius = Math.min(view.farthest ?? 12, Math.max(
            nearest, radius * Math.exp(event.deltaY * 0.001)));
        updateCamera();
    }, { passive: false });
    const observer = new ResizeObserver(resize);
    observer.observe(canvas.parentElement);
    updateCamera();
    resize();
    return {
        entities, target, light, fill, camera, observer,
        // `next` can replace alpha, beta, radius, target and nearest of the
        // view until the next reset.
        resetCamera(next = {}) {
            alpha = next.alpha ?? initialAlpha;
            beta = next.beta ?? initialBeta;
            radius = next.radius ?? view.radius;
            nearest = next.nearest ?? view.nearest ?? 2.5;
            [tx, ty, tz] = next.target ?? view.target;
            updateCamera();
        }
    };
}

export function setEntityPose(entity, body) {
    const position = body.translation();
    const rotation = body.rotation();
    entity.position = Rn.Vector3.fromCopy3(position.x, position.y, position.z);
    entity.rotation = Rn.Quaternion.fromCopy4(
        rotation.x, rotation.y, rotation.z, rotation.w);
}

export function bodyVolume(type, size) {
    if (type === 'box') {
        return size.x * size.y * size.z;
    }
    if (type === 'cylinder') {
        return Math.PI * size.radius * size.radius * size.height;
    }
    return 4 * Math.PI * Math.pow(size.radius, 3) / 3;
}

export function createRigidBody(world, options) {
    const mass = options.mass;
    const description = mass > 0
        ? RAPIER.RigidBodyDesc.dynamic()
        : RAPIER.RigidBodyDesc.fixed();
    description.setTranslation(
        options.position.x, options.position.y, options.position.z);
    description.setRotation(options.rotation || { x: 0, y: 0, z: 0, w: 1 });
    if (mass > 0) {
        description.setLinearDamping(options.linearDamping ?? 0.05);
        description.setAngularDamping(options.angularDamping ?? 0.15);
    }
    const body = world.createRigidBody(description);
    let colliderDescription;
    if (options.type === 'box') {
        colliderDescription = RAPIER.ColliderDesc.cuboid(
            options.size.x * 0.5,
            options.size.y * 0.5,
            options.size.z * 0.5);
    } else if (options.type === 'cylinder') {
        colliderDescription = RAPIER.ColliderDesc.cylinder(
            options.height * 0.5, options.radius);
    } else {
        colliderDescription = RAPIER.ColliderDesc.ball(options.radius);
    }
    colliderDescription
        .setFriction(options.friction ?? 0.6)
        .setRestitution(options.restitution ?? 0);
    if (mass > 0) {
        const volume = bodyVolume(options.type,
            options.type === 'box' ? options.size : options);
        colliderDescription.setDensity(mass / volume);
    }
    if (options.group !== undefined || options.mask !== undefined) {
        colliderDescription.setCollisionGroups(packGroups(
            options.group ?? 0xffff, options.mask ?? 0xffff));
    }
    const collider = world.createCollider(colliderDescription, body);
    return { body, collider, mass };
}

function packGroups(group, mask) {
    return ((group & 0xffff) << 16) | (mask & 0xffff);
}

export function quaternionMultiply(a, b) {
    return {
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

export function quaternionInverse(q) {
    const lengthSq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return {
        x: -q.x / lengthSq, y: -q.y / lengthSq,
        z: -q.z / lengthSq, w: q.w / lengthSq
    };
}

export function quaternionFromAxis(axis, angleDegrees) {
    const length = Math.hypot(axis.x, axis.y, axis.z);
    const half = angleDegrees * DEG * 0.5;
    const sine = Math.sin(half) / length;
    return {
        x: axis.x * sine, y: axis.y * sine,
        z: axis.z * sine, w: Math.cos(half)
    };
}

export function rotateVector(vector, rotation) {
    const input = { x: vector.x, y: vector.y, z: vector.z, w: 0 };
    const result = quaternionMultiply(
        quaternionMultiply(rotation, input), quaternionInverse(rotation));
    return { x: result.x, y: result.y, z: result.z };
}

export function addVector(a, b) {
    return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function subtractVector(a, b) {
    return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function dot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function normalizeVector(vector) {
    const length = Math.hypot(vector.x, vector.y, vector.z);
    return { x: vector.x / length, y: vector.y / length, z: vector.z / length };
}

export function localPoint(body, point) {
    const position = body.translation();
    return rotateVector(
        subtractVector(point, position), quaternionInverse(body.rotation()));
}

export function localAxis(body, axis) {
    return rotateVector(axis, quaternionInverse(body.rotation()));
}

export function createHinge(world, options) {
    const axisA = localAxis(options.bodyA, options.axis);
    const axisB = localAxis(options.bodyB, options.axis);
    const parameters = RAPIER.JointData.revoluteWithAxes(
        localPoint(options.bodyA, options.position),
        localPoint(options.bodyB, options.position),
        axisA, axisB);
    parameters.limitsEnabled = true;
    parameters.limits = [options.limitMin * DEG, options.limitMax * DEG];
    const joint = world.createImpulseJoint(
        parameters, options.bodyA, options.bodyB, true);
    joint.setLimits(options.limitMin * DEG, options.limitMax * DEG);
    joint.setContactsEnabled(false);
    joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
    return {
        joint,
        initialRelative: quaternionMultiply(
            quaternionInverse(options.bodyA.rotation()),
            options.bodyB.rotation())
    };
}

export function createFixed(world, options) {
    const parameters = RAPIER.JointData.fixed(
        localPoint(options.bodyA, options.position),
        options.rotationA || options.bodyA.rotation(),
        localPoint(options.bodyB, options.position),
        options.rotationB || options.bodyB.rotation());
    const joint = world.createImpulseJoint(
        parameters, options.bodyA, options.bodyB, true);
    joint.setContactsEnabled(false);
    return joint;
}

export function jointAngle(record) {
    const reference = record.referenceAxis ||
        (Math.abs(record.localAxis.y) > 0.9
            ? { x: 1, y: 0, z: 0 }
            : { x: 0, y: 1, z: 0 });
    const parentReference = rotateVector(reference, record.parent.body.rotation());
    const childReference = rotateVector(reference, record.child.body.rotation());
    const axis = rotateVector(record.localAxis, record.parent.body.rotation());
    const cross = {
        x: parentReference.y * childReference.z -
            parentReference.z * childReference.y,
        y: parentReference.z * childReference.x -
            parentReference.x * childReference.z,
        z: parentReference.x * childReference.y -
            parentReference.y * childReference.x
    };
    return Math.atan2(dot(cross, axis),
        dot(parentReference, childReference)) / DEG;
}

export function jointAnchorGap(record) {
    const pointA = addVector(
        record.child.body.translation(),
        rotateVector(record.anchorA, record.child.body.rotation()));
    const pointB = addVector(
        record.parent.body.translation(),
        rotateVector(record.anchorB, record.parent.body.rotation()));
    return Math.hypot(
        pointA.x - pointB.x, pointA.y - pointB.y, pointA.z - pointB.z);
}

export function disposeEntities(engine, entities) {
    for (const entity of entities) {
        engine.entityRepository.deleteEntity(entity.entityUID);
    }
    entities.length = 0;
}

export class FixedStepLoop {
    constructor(step, callback) {
        this.step = step;
        this.callback = callback;
        this.accumulator = 0;
        this.running = true;
    }

    reset() { this.accumulator = 0; }
    stop() { this.running = false; }
    start() { this.running = true; }

    advance(seconds) {
        if (!this.running) {
            return;
        }
        this.accumulator += Math.min(seconds, 0.1);
        while (this.accumulator + 1e-12 >= this.step) {
            this.callback(this.step);
            this.accumulator -= this.step;
        }
    }
}
