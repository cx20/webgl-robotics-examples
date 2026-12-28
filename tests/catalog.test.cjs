// The overview page lists every sample, and what it links to exists.
const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const ROOT = path.join(__dirname, '..');

test('The overview page lists every sample of every stack', async () => {
    const { STACKS, CATEGORIES } = await import('../examples/catalog.js');
    const ids = CATEGORIES.flatMap(category => category.samples.map(([id]) => id)).sort();
    for (const stack of STACKS) {
        const folders = fs.readdirSync(path.join(ROOT, 'examples', stack.path), { withFileTypes: true })
            .filter(entry => entry.isDirectory()).map(entry => entry.name).sort();
        assert.deepEqual(ids, folders, stack.path);
    }
    const readme = fs.readFileSync(path.join(ROOT, 'README.md'), 'utf8');
    for (const [id, name] of CATEGORIES.flatMap(category => category.samples)) {
        assert.ok(fs.existsSync(path.join(ROOT, 'assets/screenshot', id + '.jpg')), id + ' has no screenshot');
        assert.ok(readme.includes('| [' + name + '](docs/samples/' + id + '.md) |'), id + ' has another name in the README');
        assert.ok(fs.existsSync(path.join(ROOT, 'docs/samples', id + '.md')), id + ' has no page');
    }
});

test('Every sample links back to the overview page', () => {
    for (const file of fs.globSync('examples/*/*/*/index.html', { cwd: ROOT })) {
        const html = fs.readFileSync(path.join(ROOT, file), 'utf8');
        assert.ok(html.includes('<a class="all-samples" href="../../../../">'), file);
    }
});
