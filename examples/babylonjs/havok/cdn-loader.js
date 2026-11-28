const RoboticsCdn = (function () {
    function loadedScript(pathPart, label) {
        const script = Array.from(document.scripts).find(function (entry) {
            return entry.src && entry.src.includes(pathPart);
        });
        if (!script) {
            throw new Error('Unable to locate loaded ' + label + ' script URL.');
        }
        return new URL(script.src);
    }

    const babylonUrl = loadedScript('/npm/babylonjs@', 'Babylon.js');
    const havokUrl = loadedScript('/npm/@babylonjs/havok@', 'Havok');
    const babylonMatch = babylonUrl.pathname.match(/\/babylonjs@([^/]+)\//);
    const havokMatch = havokUrl.pathname.match(/\/@babylonjs\/havok@([^/]+)\//);
    if (!babylonMatch || !havokMatch) {
        throw new Error('Unable to determine pinned dependency versions from loaded script URLs.');
    }

    const babylonVersion = babylonMatch[1];
    const havokVersion = havokMatch[1];
    const havokRoot = new URL('./', havokUrl);
    const shaderRoot = new URL(
        'https://cdn.jsdelivr.net/gh/BabylonJS/Babylon.js@' + babylonVersion +
        '/packages/tools/babylonServer/public/');

    function havokFile(path) {
        return new URL(path, havokRoot).href;
    }

    function shaderFile(path) {
        return new URL(path, shaderRoot).href;
    }

    return Object.freeze({
        babylonVersion: babylonVersion,
        havokVersion: havokVersion,
        havokFile: havokFile,
        shaderFile: shaderFile
    });
})();
