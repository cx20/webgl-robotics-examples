import * as pc from 'playcanvas';

export const PLAYCANVAS_VERSION = '2.24.3';
export const AMMO_TAG = '2.24.3';
export const AMMO_ASSET_BASE =
    'https://cdn.jsdelivr.net/gh/playcanvas/engine@' + AMMO_TAG + '/examples/assets/wasm/ammo/';

export const AMMO_URLS = {
    glueUrl: AMMO_ASSET_BASE + 'ammo.wasm.js',
    wasmUrl: AMMO_ASSET_BASE + 'ammo.wasm.wasm',
    fallbackUrl: AMMO_ASSET_BASE + 'ammo.js'
};

export function parseHex(hex) {
    const value = Number.parseInt(hex.replace('#', ''), 16);
    return {
        r: ((value >> 16) & 255) / 255,
        g: ((value >> 8) & 255) / 255,
        b: (value & 255) / 255
    };
}

export function color(hex) {
    const value = parseHex(hex);
    return new pc.Color(value.r, value.g, value.b);
}

export function material(device, hex, options) {
    const result = new pc.StandardMaterial();
    const properties = options || {};
    result.diffuse = color(hex);
    result.specular = new pc.Color(0.16, 0.16, 0.16);
    if (properties.opacity !== undefined) {
        result.opacity = properties.opacity;
        result.blendType = pc.BLEND_NORMAL;
        result.depthWrite = false;
    }
    if (properties.wireframe) {
        // The lines of a physics shape: one colour, without lighting.
        result.diffuse = new pc.Color(0, 0, 0);
        result.specular = new pc.Color(0, 0, 0);
        result.emissive = color(hex);
        result.useLighting = false;
    } else {
        // A surface is drawn a little deeper, so the lines of a physics
        // shape of the same size are not hidden by it.
        result.depthBias = 1;
        result.slopeDepthBias = 1;
    }
    result.update();
    return result;
}

export async function loadAmmo() {
    pc.WasmModule.setConfig('Ammo', AMMO_URLS);
    const instance = await new Promise((resolve) => {
        pc.WasmModule.getInstance('Ammo', resolve);
    });
    globalThis.Ammo = instance;
    return instance;
}

export async function createApp(canvas, requestedRenderer) {
    const requested = requestedRenderer || 'auto';
    if (!['auto', 'webgl', 'webgpu'].includes(requested)) {
        throw new Error('Unknown renderer. Use auto, webgl or webgpu.');
    }
    const deviceTypes = requested === 'webgpu'
        ? ['webgpu']
        : requested === 'webgl'
            ? ['webgl2']
            : ['webgpu', 'webgl2'];
    const device = await pc.createGraphicsDevice(canvas, {
        deviceTypes: deviceTypes,
        antialias: true
    });
    device.maxPixelRatio = Math.min(window.devicePixelRatio || 1, 2);
    const options = new pc.AppOptions();
    options.graphicsDevice = device;
    options.componentSystems = [
        pc.RenderComponentSystem,
        pc.CameraComponentSystem,
        pc.LightComponentSystem,
        pc.CollisionComponentSystem,
        pc.RigidBodyComponentSystem,
        pc.JointComponentSystem
    ];
    options.resourceHandlers = [];
    const app = new pc.AppBase(canvas);
    app.init(options);
    app.setCanvasFillMode(pc.FILLMODE_NONE);
    app.setCanvasResolution(pc.RESOLUTION_AUTO);
    return { app, device };
}

export function configurePhysics(app, timeStep) {
    const system = app.systems.rigidbody;
    system.fixedTimeStep = timeStep;
    system.maxSubSteps = 1;
    system.timeScale = 0;
    system.gravity.set(0, -9.81, 0);
    const solver = system.dynamicsWorld.getSolverInfo();
    if (solver && typeof solver.set_m_numIterations === 'function') {
        solver.set_m_numIterations(20);
    }
}

export function createBoxBody(app, root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(options.size);
    entity.addComponent('render', {
        type: 'box',
        material: options.material
    });
    entity.addComponent('collision', {
        type: 'box',
        halfExtents: new pc.Vec3(
            options.size.x * 0.5, options.size.y * 0.5, options.size.z * 0.5)
    });
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction ?? 0.6,
        restitution: options.restitution ?? 0
    });
    entity.render.castShadows = options.castShadows ?? true;
    entity.render.receiveShadows = options.receiveShadows ?? true;
    entity.rigidbody.linearDamping = options.linearDamping ?? 0.05;
    entity.rigidbody.angularDamping = options.angularDamping ?? 0.15;
    root.addChild(entity);
    return entity;
}

export function createCylinderBody(app, root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    if (options.rotation) {
        entity.setRotation(options.rotation);
    }
    entity.setLocalScale(
        options.radius * 2, options.height, options.radius * 2);
    entity.addComponent('render', {
        type: 'cylinder',
        material: options.material
    });
    entity.addComponent('collision', {
        type: 'cylinder',
        radius: options.radius,
        height: options.height,
        axis: 1
    });
    entity.addComponent('rigidbody', {
        type: options.mass > 0 ? 'dynamic' : 'static',
        mass: options.mass,
        friction: options.friction ?? 0.6,
        restitution: options.restitution ?? 0
    });
    entity.render.castShadows = options.castShadows ?? true;
    entity.render.receiveShadows = options.receiveShadows ?? true;
    entity.rigidbody.linearDamping = options.linearDamping ?? 0.05;
    entity.rigidbody.angularDamping = options.angularDamping ?? 0.15;
    root.addChild(entity);
    return entity;
}

// Draws the mesh of a physics shape as the lines of its wireframe.
function showAsWireframe(entity) {
    entity.render.renderStyle = pc.RENDERSTYLE_WIREFRAME;
    entity.render.castShadows = false;
    entity.render.receiveShadows = false;
    return entity;
}

// The wireframe of a physics shape: a box, cylinder or sphere of unit size
// with options.scale, or a capsule of options.radius and options.height. A
// scaled capsule has ends that are not round, so its mesh is made at its size.
export function createShapeOverlay(app, root, options) {
    const entity = new pc.Entity(options.name);
    if (options.type === 'capsule') {
        const mesh = pc.Mesh.fromGeometry(app.graphicsDevice, new pc.CapsuleGeometry({
            radius: options.radius, height: options.height
        }));
        entity.addComponent('render', {
            meshInstances: [new pc.MeshInstance(mesh, options.material)]
        });
    } else {
        entity.addComponent('render', {
            type: options.type,
            material: options.material
        });
        entity.setLocalScale(options.scale);
    }
    showAsWireframe(entity);
    root.addChild(entity);
    return entity;
}

export function createHinge(root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation);
    root.addChild(entity);
    entity.addComponent('joint', {
        type: pc.JOINTTYPE_HINGE,
        entityA: options.entityA,
        entityB: options.entityB,
        enableCollision: false,
        enableLimits: true,
        limits: new pc.Vec2(options.limitMin, options.limitMax),
        motorSpeed: 0,
        maxMotorForce: options.maxMotorForce
    });
    return entity;
}

export function createFixed(root, options) {
    const entity = new pc.Entity(options.name);
    entity.setPosition(options.position);
    entity.setRotation(options.rotation);
    root.addChild(entity);
    entity.addComponent('joint', {
        type: pc.JOINTTYPE_FIXED,
        entityA: options.entityA,
        entityB: options.entityB,
        enableCollision: false
    });
    return entity;
}

export function quaternionFromAxis(axis, angleDegrees) {
    const result = new pc.Quat();
    return result.setFromAxisAngle(axis, angleDegrees);
}

export function alignFromY(direction) {
    const normalized = direction.clone().normalize();
    const axis = new pc.Vec3().cross(pc.Vec3.UP, normalized);
    if (axis.lengthSq() < 0.000001) {
        return new pc.Quat().setFromAxisAngle(
            pc.Vec3.RIGHT, normalized.y < 0 ? 180 : 0);
    }
    axis.normalize();
    const angle = Math.acos(pc.math.clamp(pc.Vec3.UP.dot(normalized), -1, 1));
    const result = new pc.Quat();
    return result.setFromAxisAngle(axis, angle * 180 / Math.PI);
}

export function setVisible(entity, visible) {
    entity.enabled = visible;
}

export function destroyEntity(entity) {
    if (entity && !entity.destroyed) {
        entity.destroy();
    }
}

export function destroyMaterial(value) {
    if (value) {
        value.destroy();
    }
}

export class FixedStepLoop {
    constructor(step, callback) {
        this.step = step;
        this.callback = callback;
        this.accumulator = 0;
        this.running = true;
    }

    reset() {
        this.accumulator = 0;
    }

    stop() {
        this.running = false;
    }

    start() {
        this.running = true;
    }

    advance(seconds) {
        this.accumulator += Math.min(seconds, 0.1);
        while (this.accumulator + 1e-12 >= this.step) {
            this.callback(this.step);
            this.accumulator -= this.step;
        }
    }
}
