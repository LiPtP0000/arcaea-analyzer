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
    vendor = output / 'vendor/katex'
    vendor.mkdir(parents=True)
    for name in ('katex.mjs', 'katex.min.css', 'LICENSE'):
        source = ROOT / 'vendor/katex' / name
        if source.is_file():
            shutil.copyfile(source, vendor / name)
    (vendor / 'fonts').mkdir()
    for font in sorted((ROOT / 'vendor/katex/fonts').glob('*.woff2')):
        shutil.copyfile(font, vendor / 'fonts' / font.name)
    # The generated branch is an output directory, never a source workspace.
    (output / '.gitignore').write_text("""# Generated frontend only. Edit the source branch.
*
!/.gitignore
!/.nojekyll
!/index.html
!/formulas.html
!/a/
!/a/app.mjs
!/a/transport.mjs
!/a/style.css
!/vendor/
!/vendor/katex/
!/vendor/katex/katex.mjs
!/vendor/katex/katex.min.css
!/vendor/katex/LICENSE
!/vendor/katex/fonts/
!/vendor/katex/fonts/*.woff2
""")
    (output / '.nojekyll').touch()
    print('Pages assets: ' + str(output))
    return 0
