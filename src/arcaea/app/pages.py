"""Package only browser assets; never copy snapshots, runs or private state."""
from pathlib import Path
import shutil

from arcaea.common.paths import ROOT


def build():
    output = ROOT / 'dist/pages'
    # This directory is exclusively owned by this builder.
    if output.exists():
        shutil.rmtree(output)
    (output / 'a').mkdir(parents=True)
    for name in ('index.html', 'formulas.html'):
        text = (ROOT / 'web/independent-a' / name).read_text()
        text = text.replace('<head>', '<head>\n  <meta name="arcaea-pages" content="true">\n  <meta name="referrer" content="no-referrer">')
        # Relative assets support both /arcaea-analyzer/ and local previews.
        text = text.replace('href="/"', 'href="./"').replace('href="/', 'href="./').replace('src="/', 'src="./')
        (output / name).write_text(text)
    for name in ('app.mjs', 'transport.mjs', 'style.css'):
        shutil.copyfile(ROOT / 'web/independent-a' / name, output / 'a' / name)
    shutil.copytree(ROOT / 'vendor/katex', output / 'vendor/katex',
                    ignore=shutil.ignore_patterns('package.json', 'contrib'))
    (output / '.nojekyll').touch()
    print('Pages assets: ' + str(output))
    return 0
