"""Package browser assets and explicitly exported public presentation JSON."""
import json
import time
from urllib.parse import quote
from arcaea.app.pages_data import chart_file, export_data, preview_file
from pathlib import Path
import shutil

from arcaea.common.paths import ROOT


def build(require_data=False):
    output = ROOT / 'dist/pages'
    # This directory is exclusively owned by this builder.
    if output.exists():
        shutil.rmtree(output)
    (output / 'a').mkdir(parents=True)
    manifest_file = ROOT / 'public/pages-data/manifest.json'
    release = json.loads(manifest_file.read_text()) if manifest_file.exists() else {}
    version = quote(str(release.get('modelVersion', '')) + '-' + str(time.time_ns()), safe='') if release else ''
    for name in ('index.html', 'formulas.html'):
        text = (ROOT / 'web/independent-a' / name).read_text()
        text = text.replace('<head>', '<head>\n  <meta name="arcaea-pages" content="true">\n  <meta name="referrer" content="no-referrer">')
        # Relative assets support both /arcaea-analyzer/ and local previews.
        text = text.replace('href="/"', 'href="./"').replace('href="/', 'href="./').replace('src="/', 'src="./')
        if version:
            text = text.replace('src="./a/app.mjs"', 'src="./a/app.mjs?v=' + version + '"')
            text = text.replace('href="./a/style.css"', 'href="./a/style.css?v=' + version + '"')
        (output / name).write_text(text)
    for name in ('app.mjs', 'transport.mjs', 'anomaly-effects.mjs', 'chart-preview.mjs', 'style.css'):
        origin = ROOT / 'web/independent-a' / name
        if name == 'app.mjs' and version:
            # Version the imported module too: the browser caches each module URL separately.
            script = origin.read_text().replace("import('./transport.mjs')", "import('./transport.mjs?v=" + version + "')")
            script = script.replace("from './anomaly-effects.mjs'", "from './anomaly-effects.mjs?v=" + version + "'")
            script = script.replace("from './chart-preview.mjs'", "from './chart-preview.mjs?v=" + version + "'")
            (output / 'a' / name).write_text(script)
        else:
            shutil.copyfile(origin, output / 'a' / name)
    vendor = output / 'vendor/katex'
    vendor.mkdir(parents=True)
    for name in ('katex.mjs', 'katex.min.css', 'LICENSE'):
        source = ROOT / 'vendor/katex' / name
        if source.is_file():
            shutil.copyfile(source, vendor / name)
    (vendor / 'fonts').mkdir()
    for font in sorted((ROOT / 'vendor/katex/fonts').glob('*.woff2')):
        shutil.copyfile(font, vendor / 'fonts' / font.name)
    source = ROOT / 'public/pages-data'
    if source.exists():
        manifest = json.loads((source / 'manifest.json').read_text())
        if manifest.get('format') != 'arcaea-pages-data/1' or not manifest.get('chartIds'):
            raise ValueError('Invalid public analysis manifest')
        files = ['manifest.json', 'model.json', 'formulas.json', 'charts.json', 'trends.json']
        files += [route + '/' + chart_file(chart_id) + ('.gz' if route == 'explain' else '') for chart_id in manifest['chartIds'] for route in ('predict', 'explain')]
        previews = manifest.get('chartPreviewModes')
        if previews is not None:
            if set(previews) != set(manifest['chartIds']) or any(modes not in (['normal'], ['normal', 'anomaly']) for modes in previews.values()):
                raise ValueError('Invalid public chart preview manifest')
            files.extend(preview_file(chart_id, mode) for chart_id, modes in previews.items() for mode in modes)
        for name in files:
            origin = source / name
            if origin.is_symlink() or any(parent.is_symlink() for parent in origin.parents):
                raise ValueError('Public data must not contain symlinks')
            target = output / 'pages-data' / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(origin, target)
    elif require_data:
        raise ValueError('No public analysis snapshot. Run ./analyzer pages --export-data locally first.')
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
!/a/anomaly-effects.mjs
!/a/chart-preview.mjs
!/a/style.css
!/pages-data/
!/pages-data/manifest.json
!/pages-data/model.json
!/pages-data/formulas.json
!/pages-data/charts.json
!/pages-data/trends.json
!/pages-data/predict/
!/pages-data/predict/*.json
!/pages-data/explain/
!/pages-data/explain/*.json.gz
!/pages-data/chart-preview/
!/pages-data/chart-preview/normal/
!/pages-data/chart-preview/normal/*.json.gz
!/pages-data/chart-preview/anomaly/
!/pages-data/chart-preview/anomaly/*.json.gz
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
