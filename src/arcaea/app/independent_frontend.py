"""Serve a selected frozen A snapshot and preserve the existing analysis backend.

No training, execution search or database writes are performed by A endpoints.
The legacy backend owns its existing API and state. Unknown AFFs never acquire
predictions by silently substituting a different execution snapshot.
"""
from __future__ import annotations

import argparse
from functools import lru_cache
import gzip
import hashlib
import http.client
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, quote, urlsplit

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from arcaea.common import json_codec as json
from arcaea.common.chart_scope import included
from arcaea.app.chart_preview import PreviewCache, preview_row

MAX_BODY = 4 * 1024 * 1024


def read(path):
    path = Path(path)
    with (gzip.open(path, 'rt') if path.suffix == '.gz' else path.open()) as stream:
        return json.load(stream)


class Snapshot:
    def __init__(self, directory, model=None, *, index_aff=True):
        self.directory = Path(directory).resolve()
        self.model = model or read(self.directory / 'model.json')
        self.estimate = self.predict_features
        self.rows = {r['id']: r for r in read(self.directory / 'frozen-features.json.gz')['rows'] if included(r['id'])}
        self.contract = {r['id']: r for r in read(self.directory / 'contract.json')['rows'] if included(r['id'])}
        if self.rows.keys() != self.contract.keys():
            raise ValueError('Snapshot feature and trace chart IDs differ')
        program = "import fs from 'node:fs';import {independentAFormulas} from './formula-catalog.mjs';let data='';for await(const part of process.stdin)data+=part;console.log(JSON.stringify(independentAFormulas(JSON.parse(data),JSON.parse(fs.readFileSync('config/formulas.json')))));"
        generated = subprocess.run(['node', '--single-threaded', '--input-type=module', '-e', program],
                                   cwd=ROOT, input=json.dumps(self.model), text=True, capture_output=True, check=True, timeout=20)
        self.formulas = json.loads(generated.stdout)
        self._trends = None
        self._trend_lock = threading.Lock()
        self.aff_ids = {}
        self.preview_inputs = {}
        self.preview_catalog = []
        self.execution_inputs = {}
        self.execution_provenance = {}
        self.execution_analysis = {}
        for chart_id, row in (self.contract.items() if index_aff else ()):
            # Content IDs for upload lookup only; not integrity/release checks.
            text = (Path(row['input']) / 'chart.aff').read_text()
            self.aff_ids.setdefault(self.aff_key(text), chart_id)

    @staticmethod
    def aff_key(text):
        return hashlib.sha256(text.replace('\r\n', '\n').strip().encode()).hexdigest()

    @staticmethod
    def predict_features(model, features):
        from arcaea.model.independent import point_details
        result = dict(point_details(features, model), modelVersion=model['modelVersion'])
        if model.get('presentation', {}).get('method') == 'eight-loads-plus-bonus/1':
            groups = {k: 0. for k in ('density', 'bonus', *model['presentation']['axes'])}
            for key, value in result['axisContributions'].items():
                groups[model['groupMapping'][key]] += value
            result.update(groupedContributions=groups, radarRaw={k: groups[k] for k in model['presentation']['axes']},
                          bonusContribution=groups['bonus'], affIndependentDemandIndex=None, affIndependentAxes=[],
                          affIndependentIndexSource='Separate frozen AFF coordinate; feature names and predictions never define S')
        return result

    def trends(self):
        with self._trend_lock:
            if self._trends is None:
                from arcaea.model.independent import grouped_s_trends
                self._trends = grouped_s_trends([self.point(key) for key in self.rows])
            return self._trends

    def add_load_profile(self, result, features):
        from arcaea.app.load_profile import PhysicalReference
        if "radarRaw" in result:
            if not hasattr(self, "_physical_reference"):
                self._physical_reference = PhysicalReference(getattr(self, 'physical_reference_rows', self.rows), self.model)
            result["loadProfile"] = self._physical_reference.profile(result, features)
        return result

    def add_execution_analysis(self, result, chart_id, mode):
        if provenance := getattr(self, 'execution_provenance', {}).get((chart_id, mode)):
            from arcaea.app.pages_data import execution_fields
            result.update(execution_fields(provenance))
        if analysis := getattr(self, 'execution_analysis', {}).get((chart_id, mode)):
            result['executionAnalysis'] = analysis
        return result

    def point(self, chart_id):
        if chart_id in getattr(self, 'preview_inputs', {}):
            previews = {mode: self.preview_point(chart_id, mode) for mode in ('normal', 'anomaly')}
            return dict(previews['normal'], previews=previews)
        row = self.rows.get(chart_id)
        if row is None:
            raise ValueError('Chart is outside the deployed frozen A input contract')
        features = row['features']
        result = self.add_load_profile(self.estimate(self.model, features), features)
        if 'affIndependentDemandIndex' in row:
            result['affIndependentDemandIndex'] = row['affIndependentDemandIndex']
        result.update(chartId=chart_id, features=features,
                      quality=self.contract[chart_id]['quality'], inputMode='frozen-AFF-and-B',
                      explanationUrl='/api/a/explain?id=' + quote(chart_id),
                      affUrl='/api/a/chart?id=' + quote(chart_id))
        return self.add_execution_analysis(result, chart_id, 'normal')

    def preview_point(self, chart_id, mode):
        row = self.preview_inputs[chart_id][mode]
        preview_only = row.get('previewOnly', False)
        result = {} if preview_only else self.add_load_profile(self.estimate(self.model, row['features']), row['features'])
        if preview_only:
            result['previewOnly'] = True
        else:
            result['features'] = row['features']
        result.update(chartId=chart_id, quality=row['quality'],
                      previewMode=mode, officialComparable=mode == 'normal' and not preview_only,
                      affIndependentDemandIndex=self.rows.get(chart_id, {}).get('affIndependentDemandIndex') if mode == 'normal' else None, inputMode='mode-specific-AFF-and-B',
                      explanationUrl='/api/a/explain?id=' + quote(chart_id),
                      affUrl='/api/a/chart?id=' + quote(chart_id) + '&mode=' + mode)
        return self.add_execution_analysis(result, chart_id, mode)

    @lru_cache(maxsize=32)
    def explain(self, chart_id):
        if chart_id in getattr(self, 'preview_inputs', {}):
            from arcaea.model.independent import join_trace
            previews = {}
            for mode, row in self.preview_inputs[chart_id].items():
                point = self.preview_point(chart_id, mode)
                if point.get('previewOnly'):
                    previews[mode] = dict(point, id=chart_id)
                    continue
                plan = read(Path(preview_row(self, chart_id, mode)['input']) / 'execution.json.gz')
                local = read(Path(row['input']) / 'evidence.json.gz')['evidence']
                join_trace(local, plan, row['quality']['tier'])
                previews[mode] = dict(point, id=chart_id, allSegments=local, segments=local[:10],
                    accountedEstimate=point['estimate'], segmentContributionsAvailable=False,
                    unallocatedObservedContribution=point['observedDemandContributionSum'])
            return dict(previews['normal'], previews=previews)
        if chart_id not in self.rows:
            raise ValueError('Chart is outside the deployed frozen A input contract')
        if self.model.get('presentation', {}).get('method') == 'eight-loads-plus-bonus/1':
            from arcaea.model.independent import join_trace
            row = self.contract[chart_id]
            record = read(self.directory / row['featureArtifact'])
            plan = read(Path(preview_row(self, chart_id, 'normal')['input']) / 'execution.json.gz')
            # These are original B witnesses, not allocations from the old A model.
            local = [dict(startMs=e['startMs'], endMs=e['endMs'], sources=e['sources'],
                          contributions={}, totalContribution=None, contributionStatus='unallocated') for e in record['evidence']]
            join_trace(local, plan, row['quality']['tier'])
            point = self.point(chart_id)
            accounted = point['intercept'] + sum(point['axisContributions'].values())
            if abs(accounted - point['estimate']) > 1e-8:
                raise ValueError('Candidate term ledger does not reconcile')
            return dict(point, id=chart_id, allSegments=local, segments=local[:10],
                        accountedEstimate=accounted, segmentContributionsAvailable=False,
                        unallocatedObservedContribution=point['observedDemandContributionSum'],
                        note='Whole-chart term ledger reconciles. Segments retain frozen Source/contact/judgment witnesses only; contributions for the new formulas are unallocated, not zero.')
        from arcaea.model.independent import explain
        result = explain(self.directory, chart_id, contract=self.contract, bundle=self.model)
        expected = self.point(chart_id)['estimate']
        if abs(result['estimate'] - expected) > 1e-8:
            raise ValueError('Point prediction and segment explanation disagree')
        result['modelVersion'] = self.model['modelVersion']
        return self.add_execution_analysis(result, chart_id, 'normal')


def selected_snapshot(*, index_aff=True):
    """Extend frozen inputs using measured caches and the selected preprocessing.

    The original development rows, model and radar reference distributions stay
    untouched. Reproduce every development feature before accepting this cache.
    No label, fitter or execution solver is used here.
    """
    version = read(ROOT / 'models/active.json')['modelVersion']
    selected = ROOT / 'models' / version
    snapshot = Snapshot(ROOT / read(selected / 'deployment.json')['snapshot'],
                        read(selected / 'model.json'), index_aff=False)
    extra = read(ROOT / 'config/frontend-a.json').get('additionalInputs')
    if extra:
        if snapshot.model.get('presentation', {}).get('method') != 'eight-loads-plus-bonus/1':
            raise ValueError('Additional raw input cache requires the selected preprocessing contract')
        from arcaea.model.input_transform import transform_raw
        def transform(raw):return transform_raw(raw, snapshot.model)
        development = read(ROOT / extra['developmentRaw'])
        for cid, row in snapshot.rows.items():
            if transform(development[cid]) != row['features']:
                raise ValueError('Measured cache does not reproduce selected frozen features: ' + cid)
        directory = ROOT / extra['contractSnapshot']
        contract = {r['id']: r for r in read(directory / 'contract.json')['rows']}
        if not snapshot.rows.keys() <= contract.keys():
            raise ValueError('Full input contract is missing selected development charts')
        from arcaea.model.independent import point_details
        coordinate_model = read(directory / 'model.json')
        coordinates = {r['id']: r.get('affIndependentDemandIndex',
            point_details(r['features'], coordinate_model)['affIndependentDemandIndex'])
            for r in read(directory / 'frozen-features.json.gz')['rows']}
        if coordinates.keys() != contract.keys():
            raise ValueError('Full input contract and AFF coordinates differ')
        raw = read(ROOT / extra['additionalRaw'])[extra['rawKey']]
        if set(raw) != contract.keys() - snapshot.rows.keys():
            raise ValueError('Additional measured inputs do not cover the catalog exactly')
        for cid, values in raw.items():
            row = dict(contract[cid])
            row['featureArtifact'] = str(directory / row['featureArtifact'])
            snapshot.contract[cid] = row
            snapshot.rows[cid] = dict(id=cid, features=transform(values),
                                      affIndependentDemandIndex=coordinates[cid])
    frontend = read(ROOT / 'config/frontend-a.json')
    previews = frontend.get('previewInputs')
    preview_ids = set(frontend.get('optionalInputCharts', []))
    snapshot.physical_reference_rows = dict(snapshot.rows)
    if previews:
        preview_paths = [previews] if isinstance(previews, str) else previews
        preview_entries = [entry for path in preview_paths for entry in read(ROOT / path)['charts']]
        for entry in preview_entries:
            cid = entry['id']
            if not included(cid) or cid not in preview_ids:
                continue
            if cid in snapshot.preview_inputs:
                raise ValueError('Duplicate chart preview: ' + cid)
            modes = {}
            for mode in ('normal', 'anomaly'):
                row = dict(entry['previews'][mode])
                if not row.get('previewOnly'):
                    from arcaea.model.input_transform import transform_raw
                    row['features'] = transform_raw(row.pop('raw'), snapshot.model)
                modes[mode] = row
            snapshot.preview_inputs[cid] = modes
            snapshot.preview_catalog.append(entry['catalog'])
            coordinate = entry.get('affIndependentDemandIndex', snapshot.rows.get(cid, {}).get('affIndependentDemandIndex'))
            snapshot.rows[cid] = dict(id=cid, features=modes['normal']['features'], affIndependentDemandIndex=coordinate)
            if not modes['anomaly'].get('previewOnly'):
                snapshot.physical_reference_rows[cid] = snapshot.rows[cid]
            snapshot.contract[cid] = dict(modes['normal'])
    expected = {(cid, mode) for cid in snapshot.contract
                for mode in snapshot.preview_inputs.get(cid, {'normal': None})}
    overrides = {(cid, mode): dict(row['executionProvenance'], input=row['input'])
                 for cid, modes in snapshot.preview_inputs.items() for mode, row in modes.items()
                 if 'executionProvenance' in row}

    def selected_rows(payload, *, executions=False, fresh=False):
        rows = {}
        for row in payload['rows']:
            cid = row['id'].removesuffix('__anomaly')
            mode = 'anomaly' if cid != row['id'] else 'normal'
            key = (cid, mode)
            if key in rows:
                raise ValueError('Duplicate chart mode: ' + row['id'])
            rows[key] = row
        required = expected
        if not fresh:
            if executions:
                rows.update(overrides)
            else:
                required = expected - overrides.keys()
                rows = {key: row for key, row in rows.items() if key not in overrides}
        if rows.keys() != required:
            raise ValueError('Execution data and the selected chart modes differ')
        return rows
    analysis = frontend.get('executionAnalysis')
    predictions = read(ROOT / analysis['predictions']) if analysis else {}
    prediction_run = predictions.get('report', {}).get('sourceRun')
    fresh = predictions.get('report', {}).get('method') == 'fixed-converter-rescore'
    execution_data = {}
    if execution_inputs := frontend.get('executionInputs'):
        execution_data = read(ROOT / execution_inputs)
        snapshot.execution_provenance = selected_rows(execution_data, executions=True, fresh=fresh)
        snapshot.execution_inputs = {key: str(ROOT / row['input'])
                                     for key, row in snapshot.execution_provenance.items()}
    if analysis:
        if fresh and (not prediction_run or not execution_data.get('sourceRun')
                      or (ROOT / prediction_run).resolve() != (ROOT / execution_data['sourceRun']).resolve()):
            raise ValueError('Execution predictions and hand sequences come from different runs')
        snapshot.execution_analysis = selected_rows(predictions, fresh=fresh)
        model = read(ROOT / analysis['model'])
        if any(row['modelVersion'] != model['modelVersion'] for row in snapshot.execution_analysis.values()):
            raise ValueError('Execution predictions and formula model use different versions')
        program = "import fs from 'node:fs';import {modelFormulas} from './formula-catalog.mjs';let data='';for await(const part of process.stdin)data+=part;console.log(JSON.stringify(modelFormulas(JSON.parse(data),JSON.parse(fs.readFileSync('config/formulas.json')))));"
        native_formulas = subprocess.run(['node', '--single-threaded', '--input-type=module', '-e', program],
                                         cwd=ROOT, input=json.dumps(model), text=True, capture_output=True,
                                         check=True, timeout=20)
        snapshot.formulas['executionAnalysis'] = json.loads(native_formulas.stdout)
    if index_aff:
        for cid, row in snapshot.contract.items():
            current = preview_row(snapshot, cid, 'normal')
            snapshot.aff_ids.setdefault(snapshot.aff_key((Path(current['input']) / 'chart.aff').read_text()), cid)
        if previews:
            for entry in preview_entries:
                if entry['id'] not in snapshot.preview_inputs:
                    continue
                for path in [entry['originalAff'], *(str(Path(preview_row(snapshot, entry['id'], mode)['input']) / 'chart.aff')
                                                     for mode in entry['previews'])]:
                    snapshot.aff_ids.setdefault(snapshot.aff_key(Path(path).read_text()), entry['id'])
    return snapshot


class Server(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 16

    def __init__(self, address, snapshot, upstream):
        self.snapshot = snapshot
        self.upstream = urlsplit(upstream)
        self.chart_library = None
        self.library_lock = threading.Lock()
        self.explanation_slots = threading.BoundedSemaphore(1)
        self.chart_previews = PreviewCache(snapshot)
        super().__init__(address, Handler)


class Handler(BaseHTTPRequestHandler):
    server_version = 'Arcaea-A/1'

    def log_message(self, fmt, *args):
        # Keep request bodies and uploaded features out of logs.
        print('%s %s' % (self.log_date_time_string(), fmt % args), flush=True)

    def send(self, status, data, content_type='application/json; charset=utf-8', cache_control=None):
        body = json.dumps(data, ensure_ascii=False, allow_nan=False).encode() if isinstance(data, (dict, list)) else data
        compress = False
        if len(body) >= 1024:
            for encoding in self.headers.get('Accept-Encoding', '').lower().split(','):
                name, *parameters = encoding.split(';')
                if name.strip() != 'gzip':
                    continue
                quality = 1.
                for parameter in parameters:
                    key, separator, value = parameter.strip().partition('=')
                    if separator and key.strip() == 'q':
                        try:
                            quality = float(value)
                        except ValueError:
                            quality = 0.
                compress = 0 < quality <= 1
                break
        if compress:
            body = gzip.compress(body, compresslevel=5, mtime=0)
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Vary', 'Accept-Encoding')
        if compress:
            self.send_header('Content-Encoding', 'gzip')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', cache_control or ('private, max-age=300, must-revalidate' if status == 200 and self.command in ('GET', 'HEAD') and self.path.startswith('/api/a/') else 'no-store'))
        self.send_header('X-Content-Type-Options', 'nosniff')
        try:
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            # The browser can abort a preview when switching charts.
            return

    def upstream_request(self, path, body=None, method=None):
        url = self.server.upstream
        connection = http.client.HTTPConnection(url.hostname, url.port, timeout=180)
        ignored = {'host', 'connection', 'content-length', 'transfer-encoding', 'accept-encoding'}
        headers = {k: v for k, v in self.headers.items() if k.lower() not in ignored}
        # The incoming origin was checked against the public listener below.
        # Translate it with Host so the preserved backend's mutation guard sees
        # the same origin after forwarding to its private loopback port.
        headers = {k: ('http://' + url.netloc if k.lower() == 'origin' else v)
                   for k, v in headers.items()}
        try:
            connection.request(method or self.command, path, body=body, headers=headers)
            response = connection.getresponse()
            return response.status, dict(response.getheaders()), response.read()
        finally:
            connection.close()

    def body(self):
        length = int(self.headers.get('Content-Length', '0'))
        if length < 0 or length > MAX_BODY:
            raise ValueError('Request body exceeds the 4 MiB limit')
        return self.rfile.read(length)

    def do_HEAD(self):
        self.handle_request()

    def do_GET(self):
        self.handle_request()

    def do_POST(self):
        self.handle_request()

    def do_PUT(self):
        self.handle_request()

    def do_DELETE(self):
        self.handle_request()

    def handle_request(self):
        try:
            host = self.headers.get('Host', '')
            suffix = ':' + str(self.server.server_port)
            if host not in ('localhost' + suffix, '127.0.0.1' + suffix, '[::1]' + suffix):
                self.send(403, dict(error='Local Host header required'))
                return
            origin = self.headers.get('Origin')
            if self.command not in ('GET', 'HEAD') and origin and origin not in ('http://' + host, 'https://' + host):
                self.send(403, dict(error='Cross-origin mutation rejected'))
                return
            self.route()
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
            self.send(400, dict(error=str(error)))
        except (ConnectionError, TimeoutError, OSError, http.client.HTTPException):
            self.send(502, dict(error='The preserved analysis backend is temporarily unavailable'))
        except Exception as error:
            print('A endpoint failed: ' + repr(error), file=sys.stderr, flush=True)
            self.send(500, dict(error='Model explanation failed; see service log'))

    def route(self):
        path = urlsplit(self.path)
        query = parse_qs(path.query)
        snapshot = self.server.snapshot
        chart_id = query.get('id', [''])[0]
        if path.path.startswith('/api/a/'):
            if self.command == 'POST' and path.path == '/api/a/predict':
                data = json.loads(self.body())
                if 'aff' in data:
                    chart_id = snapshot.aff_ids.get(snapshot.aff_key(data['aff']))
                    if chart_id is None:
                        self.send(422, dict(error='此 AFF 不在新模型的冻结输入中。请使用原分析页；新手序接入前需要单独校验。', legacyUrl='/legacy.html'))
                        return
                    self.send(200, snapshot.point(chart_id))
                elif 'chartId' in data:
                    self.send(200, snapshot.point(data['chartId']))
                else:
                    result = snapshot.estimate(snapshot.model, data['features'])
                    result.update(inputMode='caller-supplied-features', traceAvailable=False)
                    self.send(200, result)
                return
            if self.command not in ('GET', 'HEAD'):
                self.send(405, dict(error='Method not allowed'))
                return
            if path.path == '/api/a/model':
                self.send(200, snapshot.model)
            elif path.path == '/api/a/formulas':
                self.send(200, snapshot.formulas)
            elif path.path == '/api/a/charts':
                with self.server.library_lock:
                    if self.server.chart_library is None:
                        status, _, body = self.upstream_request('/api/charts', method='GET')
                        if status != 200:
                            self.send(502, dict(error='Chart library is temporarily unavailable'))
                            return
                        charts = json.loads(body)['charts']
                        fields = ('id', 'key', 'title', 'artist', 'difficulty', 'level', 'official')
                        rows = [dict({k: c.get(k) for k in fields}, available=c['id'] in snapshot.rows,
                                     qualityTier=snapshot.contract[c['id']]['quality']['tier'] if c['id'] in snapshot.rows else None) for c in charts if included(c['id'])]
                        existing = {r['id'] for r in rows}
                        rows.extend(dict(c, available=True, qualityTier=snapshot.contract[c['id']]['quality']['tier'])
                                    for c in getattr(snapshot, 'preview_catalog', []) if c['id'] not in existing)
                        self.server.chart_library = dict(modelVersion=snapshot.model['modelVersion'], charts=rows,
                                                        supported=len(snapshot.rows), total=len(rows))
                self.send(200, self.server.chart_library)
            elif path.path == '/api/a/trends':
                self.send(200, snapshot.trends())
            elif path.path == '/api/a/predict':
                self.send(200, snapshot.point(chart_id))
            elif path.path == '/api/a/explain':
                with self.server.explanation_slots:
                    self.send(200, snapshot.explain(chart_id))
            elif path.path == '/api/a/chart-preview':
                mode = query.get('mode', ['normal'])[0]
                try:
                    preview = self.server.chart_previews.get(chart_id, mode)
                except (OSError, ValueError, subprocess.SubprocessError) as error:
                    print('Chart preview failed: ' + repr(error), file=sys.stderr, flush=True)
                    self.send(503, dict(error='暂时无法生成此谱面的预览'))
                    return
                if preview is None:
                    self.send(404, dict(error='此谱面或模式没有预览'))
                else:
                    self.send(200, preview)
            elif path.path == '/api/a/chart':
                snapshot.point(chart_id)
                mode = query.get('mode', ['normal'])[0] if chart_id in snapshot.preview_inputs else 'normal'
                row = preview_row(snapshot, chart_id, mode)
                if row is None:
                    raise ValueError('Chart mode is outside the selected input contract')
                self.send(200, (Path(row['input']) / 'chart.aff').read_bytes(), 'text/plain; charset=utf-8')
            else:
                self.send(404, dict(error='Unknown A endpoint'))
            return
        assets = {'/': 'index.html', '/index.html': 'index.html',
                  '/formulas.html': 'formulas.html', '/a/app.mjs': 'app.mjs', '/a/style.css': 'style.css',
                  '/a/anomaly-effects.mjs': 'anomaly-effects.mjs', '/a/chart-preview.mjs': 'chart-preview.mjs'}
        if path.path in assets and self.command in ('GET', 'HEAD'):
            name = assets[path.path]
            types = {'.html': 'text/html; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8'}
            self.send(200, (ROOT / 'web/independent-a' / name).read_bytes(), types[Path(name).suffix], cache_control='public, max-age=0, must-revalidate')
            return
        if path.path == '/api/v1/health' and self.command in ('GET', 'HEAD'):
            status, _, body = self.upstream_request('/api/v1/health', method='GET')
            legacy = json.loads(body)
            self.send(status, dict(status=legacy.get('status'), backend='independent-a+cpp17',
                                   modelVersion=snapshot.model['modelVersion'],
                                   featureVersion=snapshot.model['featureVersion'],
                                   frozenCharts=len(snapshot.rows), legacyModelVersion=legacy.get('modelVersion')))
            return
        target = '/index.html' + ('?' + path.query if path.query else '') if path.path == '/legacy.html' else self.path
        if path.path == '/legacy-formulas.html':
            target = '/formulas.html'
        body = self.body() if self.command in ('POST', 'PUT', 'DELETE') else None
        status, headers, content = self.upstream_request(target, body)
        if path.path == '/legacy.html' and status == 200:
            banner = ('<div style="padding:12px;background:#fff3cb;color:#272318;text-align:center">'
                      '原分析页：这里仍使用原模型。<a href="/">返回新模型 A</a></div>')
            content = content.replace(b'<body>', ('<body>' + banner).encode(), 1)
        self.send_response(status)
        ignored = {'connection', 'content-length', 'transfer-encoding', 'server', 'date'}
        for key, value in headers.items():
            if key.lower() not in ignored:
                self.send_header(key, value)
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(content)


def serve(port=8796, snapshot=None, upstream=None):
    child = None
    if snapshot is None:
        snapshot = selected_snapshot()
    else:
        snapshot = Snapshot(snapshot)
    server = None
    try:
        if upstream is None:
            config = read(ROOT / 'config/frontend-a.json')
            upstream = config['upstream']
            command = [str(ROOT / a[2:]) if a.startswith('./') else a for a in config['legacyCommand']]
            child = subprocess.Popen(command, cwd=ROOT)
            for _ in range(100):
                if child.poll() is not None:
                    raise RuntimeError('Preserved backend exited during startup')
                url = urlsplit(upstream)
                try:
                    connection = http.client.HTTPConnection(url.hostname, url.port, timeout=1)
                    connection.request('GET', '/api/v1/health')
                    healthy = connection.getresponse().status == 200
                    connection.close()
                    if healthy:
                        break
                except OSError:
                    pass
                time.sleep(.1)
            else:
                raise RuntimeError('Preserved backend did not become healthy')
        server = Server(('127.0.0.1', port), snapshot, upstream)

        def stop(signum, frame):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop)
        print(json.dumps(dict(event='ready', port=port, modelVersion=snapshot.model['modelVersion'],
                              frozenCharts=len(snapshot.rows), pid=__import__('os').getpid()), ensure_ascii=False), flush=True)
        server.serve_forever(poll_interval=.25)
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.server_close()
        if child and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Serve a frozen independent A snapshot with its original segment traces.')
    parser.add_argument('--port', type=int, default=8796)
    parser.add_argument('--snapshot', type=Path, help='Explicit frozen snapshot for staging; defaults to models/active.json.')
    parser.add_argument('--upstream', help='Existing legacy HTTP backend; omit to start the preserved backend as an owned child.')
    args = parser.parse_args()
    sys.exit(serve(args.port, args.snapshot, args.upstream))
