// Mirror only validated browser assets. Authentication stays inside github-script.
const fs = require('node:fs/promises');
const path = require('node:path');

function allowed(name) {
  return ['.gitignore', '.nojekyll', 'index.html', 'formulas.html',
    'a/app.mjs', 'a/transport.mjs', 'a/style.css',
    'vendor/katex/katex.mjs', 'vendor/katex/katex.min.css', 'vendor/katex/LICENSE'].includes(name)
    || /^vendor\/katex\/fonts\/[A-Za-z0-9_-]+\.woff2$/.test(name);
}

module.exports = async function publishPages({ github, context, core, directory = 'dist/pages' }) {
  if (!['refs/heads/main', 'refs/heads/publish'].includes(context.ref)) {
    throw Error('Build from the main or publish source branch.');
  }
  const files = [];
  async function collect(folder, prefix = '') {
    for (const item of await fs.readdir(folder, { withFileTypes: true })) {
      const name = prefix + item.name;
      if (item.isSymbolicLink()) throw Error('Symlinks cannot be published: ' + name);
      if (item.isDirectory()) await collect(path.join(folder, item.name), name + '/');
      else if (!item.isFile() || !allowed(name)) throw Error('Unexpected website file: ' + name);
      else files.push({ name, file: path.join(folder, item.name) });
    }
  }
  await collect(directory);
  for (const required of ['index.html', 'formulas.html', 'a/app.mjs', 'a/transport.mjs', 'a/style.css', '.nojekyll', '.gitignore']) {
    if (!files.some(item => item.name === required)) throw Error('Missing website file: ' + required);
  }
  const repo = context.repo;
  let parent;
  try {
    parent = (await github.rest.git.getRef({ ...repo, ref: 'heads/gh-pages' })).data.object.sha;
  } catch (error) {
    if (error.status !== 404) throw error;
  }
  const entries = [];
  for (const item of files.sort((a, b) => a.name.localeCompare(b.name))) {
    const blob = await github.rest.git.createBlob({ ...repo,
      content: (await fs.readFile(item.file)).toString('base64'), encoding: 'base64' });
    entries.push({ path: item.name, mode: '100644', type: 'blob', sha: blob.data.sha });
  }
  // No base_tree: files from older builds disappear from the new tree.
  const tree = await github.rest.git.createTree({ ...repo, tree: entries });
  const commit = await github.rest.git.createCommit({ ...repo,
    message: 'Build frontend from ' + context.sha, tree: tree.data.sha, parents: parent ? [parent] : [] });
  if (parent) {
    await github.rest.git.updateRef({ ...repo, ref: 'heads/gh-pages', sha: commit.data.sha, force: false });
  } else {
    await github.rest.git.createRef({ ...repo, ref: 'refs/heads/gh-pages', sha: commit.data.sha });
  }
  core.info('Updated gh-pages with ' + files.length + ' browser assets.');
};
