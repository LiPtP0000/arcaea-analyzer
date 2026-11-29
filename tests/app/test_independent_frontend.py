"""Preserved mutation guards and lossless forwarding, without production state."""
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import unittest

from arcaea.app.independent_frontend import Server


class Echo(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        body = self.rfile.read(int(self.headers.get('Content-Length', '0')))
        data = json.dumps(dict(origin=self.headers.get('Origin'),
                               host=self.headers.get('Host'), body=body.decode())).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


class IndependentFrontendTransport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.backend = ThreadingHTTPServer(('127.0.0.1', 0), Echo)
        cls.server = Server(('127.0.0.1', 0), object(),
                            'http://127.0.0.1:' + str(cls.backend.server_port))
        cls.threads = [threading.Thread(target=s.serve_forever, daemon=True)
                       for s in (cls.backend, cls.server)]
        for thread in cls.threads:
            thread.start()

    @classmethod
    def tearDownClass(cls):
        for server in (cls.server, cls.backend):
            server.shutdown()
            server.server_close()
        for thread in cls.threads:
            thread.join(timeout=2)

    def request(self, headers):
        connection = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=5)
        try:
            payload = json.dumps(dict(note='既有标注接口'), ensure_ascii=False).encode()
            connection.request('POST', '/api/v1/drafts', payload,
                               {'Content-Type': 'application/json', **headers})
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_foreign_host_is_rejected_before_proxying(self):
        status, _ = self.request({'Host': 'untrusted.example'})
        self.assertEqual(status, 403)

    def test_foreign_origin_is_rejected_before_proxying(self):
        status, _ = self.request({'Origin': 'https://untrusted.example'})
        self.assertEqual(status, 403)

    def test_valid_public_origin_is_translated_for_private_backend(self):
        status, data = self.request({'Origin': 'http://127.0.0.1:' + str(self.server.server_port)})
        self.assertEqual(status, 200)
        self.assertEqual(data['origin'], 'http://' + data['host'])
        self.assertEqual(data['host'], '127.0.0.1:' + str(self.backend.server_port))
        self.assertEqual(json.loads(data['body']), dict(note='既有标注接口'))

    def test_originless_cli_forwarding_preserves_payload(self):
        status, data = self.request({})
        self.assertEqual(status, 200)
        self.assertIsNone(data['origin'])
        self.assertEqual(json.loads(data['body']), dict(note='既有标注接口'))


class IndependentFrontendWithoutSockets(unittest.TestCase):
    def test_grouped_candidate_keeps_bonus_external_and_aff_coordinate_independent(self):
        from arcaea.app.independent_frontend import Snapshot
        axes=['burst','endurance','aim','technique','arc','coordination','rhythm','visual']
        model=dict(modelVersion='fixture', features=['burst_same_finger','bonus_instant'],
                   method='floored-spline', observed=[True,True], scale=[1.,1.], median=[0.,0.],
                   knots=[1.,1.], upperSlopeFloor=.2, parameters=[7.,.2,.3,.05,.1],
                   presentation=dict(method='eight-loads-plus-bonus/1',axes=axes),
                   groupMapping=dict(burst_same_finger='burst',bonus_instant='bonus'))
        features=dict(burst_same_finger=1.,bonus_instant=1.)
        point=Snapshot.predict_features(model,features)
        self.assertEqual(list(point['radarRaw']),axes)
        self.assertNotIn('bonus',point['radarRaw'])
        self.assertAlmostEqual(point['estimate'],point['intercept']+sum(point['groupedContributions'].values()))
        self.assertAlmostEqual(point['bonusContribution'],.3)
        self.assertIsNone(point['affIndependentDemandIndex'])
        snapshot=object.__new__(Snapshot);snapshot.model=model
        snapshot.rows={'chart':dict(features=features,affIndependentDemandIndex=.731)}
        snapshot.contract={'chart':dict(quality={})}
        snapshot.estimate=Snapshot.predict_features
        self.assertEqual(snapshot.point('chart')['affIndependentDemandIndex'],.731)
        flat=dict(model,parameters=[7.,0.,0.,0.,0.])
        zero=Snapshot.predict_features(flat,features)
        self.assertFalse(zero['marginalShareDefined'])
        self.assertTrue(all(v is None for v in zero['marginalShares'].values()))

    def test_browser_filters_deeplinks_quality_and_debounce(self):
        import subprocess
        from arcaea.common.paths import ROOT
        program="""import assert from 'node:assert/strict';
        import {findChart,matchesChart,qualityNames,debounce} from './web/independent-a/app.mjs';
        const a={id:'id-a',key:'key-a',title:'Track',difficulty:'FTR',available:true,qualityTier:'explained'};
        const b={id:'id-b',key:'key-b',title:'Other',difficulty:'BYD',available:false};
        assert.equal(findChart([a,b],'key-a'),a);assert.equal(findChart([a,b],'id-a'),a);
        assert.equal(findChart([a,b],'absent'),undefined);
        assert(matchesChart(a,{query:' TRACK ',coverage:'covered',difficulty:'FTR',quality:'explained'}));
        assert(!matchesChart(a,{coverage:'legacy'}));assert(matchesChart(b,{coverage:'legacy'}));
        assert(!matchesChart(b,{quality:'explained'}));
        for(const key of ['replay-only','explained','unreliable'])assert(qualityNames[key]);
        let count=0,last;const fn=debounce(x=>{count++;last=x;},5);fn(1);fn(2);
        await new Promise(resolve=>setTimeout(resolve,20));assert.equal(count,1);assert.equal(last,2);
        """
        subprocess.run(['node','--single-threaded','--input-type=module','-e',program],cwd=ROOT,check=True,capture_output=True,timeout=20)

    def test_chart_library_is_cached_without_repeating_upstream_reads(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from arcaea.app.independent_frontend import Handler
        handler=object.__new__(Handler);handler.path='/api/a/charts';handler.command='GET'
        snapshot=SimpleNamespace(rows={'id-a':{}},contract={'id-a':dict(quality=dict(tier='explained'))},model=dict(modelVersion='fixture'))
        handler.server=SimpleNamespace(snapshot=snapshot,library_lock=threading.Lock(),chart_library=None)
        handler.upstream_request=Mock(return_value=(200,{},json.dumps(dict(charts=[dict(id='id-a',title='Track',key='key-a')])).encode()))
        handler.send=Mock();handler.route();handler.route()
        self.assertEqual(handler.upstream_request.call_count,1)
        self.assertEqual(handler.send.call_args.args[1]['charts'][0]['qualityTier'],'explained')

    def test_gzip_and_cache_control_preserve_json_without_a_socket(self):
        import gzip
        import io
        from unittest.mock import Mock
        from arcaea.app.independent_frontend import Handler
        handler=object.__new__(Handler);handler.command='GET';handler.path='/api/a/charts'
        handler.headers={'Accept-Encoding':'gzip'};handler.wfile=io.BytesIO();handler.send_response=Mock();handler.end_headers=Mock();handler.send_header=Mock()
        data=dict(text='已冻结需求'*1000);handler.send(200,data)
        headers=dict(call.args for call in handler.send_header.call_args_list)
        self.assertEqual(json.loads(gzip.decompress(handler.wfile.getvalue())),data)
        self.assertEqual(headers['Content-Encoding'],'gzip');self.assertIn('max-age=300',headers['Cache-Control'])
        handler.headers={'Accept-Encoding':'gzip;q=0'};handler.wfile=io.BytesIO();handler.send_header.reset_mock();handler.send(200,data)
        self.assertNotIn('Content-Encoding',dict(call.args for call in handler.send_header.call_args_list))
        self.assertEqual(json.loads(handler.wfile.getvalue()),data)

    def test_explanation_passes_cached_contract_and_model_and_caches_32_charts(self):
        from unittest.mock import patch
        from arcaea.app.independent_frontend import Snapshot
        snapshot=object.__new__(Snapshot);snapshot.directory=__import__('pathlib').Path('/not-read')
        snapshot.rows={str(i):{} for i in range(40)};snapshot.contract=dict(snapshot.rows);snapshot.model=dict(modelVersion='fixture')
        snapshot.point=lambda chart_id:dict(estimate=8.)
        with patch('arcaea.model.independent.explain',return_value=dict(estimate=8.)) as explain:
            for i in range(32):snapshot.explain(str(i))
            snapshot.explain('0');self.assertEqual(explain.call_count,32)
            self.assertIs(explain.call_args.kwargs['contract'],snapshot.contract)
            self.assertIs(explain.call_args.kwargs['bundle'],snapshot.model)
        snapshot.explain.cache_clear()


class JSONSharing(unittest.TestCase):
    def setUp(self):
        from arcaea.app.sharing import ShareServer
        from unittest.mock import Mock
        self.hits = Mock()
        hits = self.hits

        class Fixture(BaseHTTPRequestHandler):
            def log_message(self, *args): pass
            def do_GET(self):
                hits(self.path, dict(self.headers))
                data = json.dumps(dict(estimate=9.2, features=dict(aim=None),
                    explanationUrl='/api/a/explain?id=a', executionArtifact='/private/run/plan.json',
                    segments=[dict(sourceArtifact='/private/source', sources=['source-1'])])).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers(); self.wfile.write(data)
        self.backend = ThreadingHTTPServer(('127.0.0.1', 0), Fixture)
        self.share = ShareServer(('127.0.0.1', 0), 'http://127.0.0.1:'+str(self.backend.server_port))
        self.threads = [threading.Thread(target=s.serve_forever, daemon=True) for s in (self.backend, self.share)]
        for thread in self.threads: thread.start()

    def tearDown(self):
        for server in (self.share, self.backend): server.shutdown(); server.server_close()
        for thread in self.threads: thread.join(timeout=2)

    def get(self, path, method='GET'):
        connection = http.client.HTTPConnection('127.0.0.1', self.share.server_port, timeout=5)
        try:
            connection.request(method, path, headers={'Cookie':'private=secret','Authorization':'secret'})
            response = connection.getresponse()
            return response.status, dict(response.getheaders()), response.read()
        finally: connection.close()

    def test_allowed_json_preserves_null_and_removes_local_artifacts(self):
        status, headers, body = self.get(self.share.prefix+'/api/a/predict?id=a')
        self.assertEqual(status,200)
        data=json.loads(body);self.assertIsNone(data['features']['aim'])
        self.assertEqual(data['estimate'],9.2)
        self.assertNotIn('executionArtifact',data);self.assertNotIn('sourceArtifact',data['segments'][0])
        self.assertEqual(data['segments'][0]['sources'],['source-1'])
        self.assertEqual(headers['Access-Control-Allow-Origin'],'https://liptp0000.github.io')
        self.assertIn('no-store',headers['Cache-Control'])
        self.assertNotIn('Authorization',self.hits.call_args.args[1])
        self.assertNotIn('Cookie',self.hits.call_args.args[1])

    def test_no_proxy_for_private_paths_wrong_tokens_queries_or_mutations(self):
        for path in ('/api/a/model','/share/wrong/api/a/model',self.share.prefix+'/api/v1/drafts',
                     self.share.prefix+'/api/a/chart?id=a',self.share.prefix+'/../../config/app.json'):
            self.assertEqual(self.get(path)[0],404)
        for path in ('/api/a/model?x=1','/api/a/predict','/api/a/predict?id=a&id=b'):
            self.assertEqual(self.get(self.share.prefix+path)[0],400)
        for method in ('POST','PUT','DELETE','PATCH','OPTIONS'):
            self.assertEqual(self.get(self.share.prefix+'/api/a/predict?id=a',method)[0],405)
        self.hits.assert_not_called()

    def test_index_head_and_expiry(self):
        path=self.share.prefix+'/index.json'
        self.assertEqual(json.loads(self.get(path)[2])['format'],'arcaea-json-share/1')
        self.assertEqual(self.get(path,'HEAD')[2],b'')
        self.share.deadline=0
        self.assertEqual(self.get(self.share.prefix+'/api/a/model')[0],410)
        self.hits.assert_not_called()

    def test_upstream_and_lifetime_are_bounded(self):
        from arcaea.app.sharing import ShareServer
        for upstream in ('https://remote.test','http://127.0.0.1/private','http://user:secret@localhost'):
            with self.assertRaises(ValueError): ShareServer(('127.0.0.1',0),upstream)
        for lifetime in (0,-1,1441,float('nan')):
            with self.assertRaises(ValueError): ShareServer(('127.0.0.1',0),'http://localhost',lifetime)


class PagesPackaging(unittest.TestCase):
    def test_asset_allowlist_and_subdirectory_paths(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from arcaea.app.pages import build
        with TemporaryDirectory() as temporary:
            root=Path(temporary)
            (root/'web/independent-a').mkdir(parents=True)
            for name in ('index.html','formulas.html'):
                (root/'web/independent-a'/name).write_text('<head></head><a href="/formulas.html">x</a><script src="/a/app.mjs"></script>')
            for name in ('app.mjs','transport.mjs','style.css'):
                (root/'web/independent-a'/name).write_text('fixture')
            (root/'vendor/katex').mkdir(parents=True)
            (root/'vendor/katex/katex.mjs').write_text('fixture')
            (root/'vendor/katex/private.json').write_text('{}')
            (root/'runs').mkdir();(root/'runs/secret.json').write_text('{}')
            with patch('arcaea.app.pages.ROOT',root): build()
            output=root/'dist/pages'
            self.assertFalse(list(output.rglob('*.json')))
            html=(output/'index.html').read_text()
            self.assertIn('arcaea-pages',html);self.assertIn('src="./a/app.mjs"',html)
            self.assertIn('href="./formulas.html"',html)
            self.assertTrue((output/'a/transport.mjs').exists())
            self.assertTrue((output/'vendor/katex/katex.mjs').exists())
            self.assertFalse((output/'vendor/katex/private.json').exists())
            self.assertTrue((output/'.gitignore').exists())
            import subprocess
            subprocess.run(['git','init','-q',str(output)],check=True)
            blocked=['AGENTS.md','SESSION.md','src/secret.py','data/debug.json','a/debug.json','vendor/katex/private.json','notes.tmp']
            result=subprocess.run(['git','check-ignore','--stdin'],input='\n'.join(blocked)+'\n',cwd=output,text=True,capture_output=True,check=True)
            self.assertEqual(result.stdout.splitlines(),blocked)
            for name in ('index.html','a/app.mjs','vendor/katex/katex.mjs','vendor/katex/fonts/KaTeX_Main-Regular.woff2'):
                self.assertEqual(subprocess.run(['git','check-ignore','-q',name],cwd=output).returncode,1,name)


class PublicPagesData(unittest.TestCase):
    def test_public_data_keeps_nulls_and_numerical_trace_without_machine_locations(self):
        from arcaea.app.pages_data import public_value
        value = public_value(dict(sourceARun='/home/user/runs/private', affUrl='/api/a/chart',
                                  features=dict(aim=None, arc=0), segments=[dict(contribution=1.25)],
                                  nested=dict(path='/mnt/d/private/input', executionArtifact='runs/private')))
        self.assertEqual(value['features'], dict(aim=None, arc=0))
        self.assertEqual(value['segments'], [dict(contribution=1.25)])
        self.assertNotIn('affUrl', value)
        self.assertNotIn('sourceARun', value)
        self.assertNotIn('/mnt/', str(value))
        self.assertNotIn('executionArtifact', value['nested'])

    def test_snapshot_packaging_requires_all_chart_files(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from unittest.mock import patch
        from arcaea.app.pages import build
        import json
        with TemporaryDirectory() as temp:
            root=Path(temp)
            (root/'web/independent-a').mkdir(parents=True)
            for name in ('index.html','formulas.html','app.mjs','transport.mjs','style.css'):
                (root/'web/independent-a'/name).write_text('<head></head>')
            (root/'vendor/katex/fonts').mkdir(parents=True)
            data=root/'public/pages-data';data.mkdir(parents=True)
            (data/'manifest.json').write_text(json.dumps(dict(format='arcaea-pages-data/1',chartIds=['test:future'])))
            for name in ('model','formulas','charts','trends'):(data/(name+'.json')).write_text('{}')
            with patch('arcaea.app.pages.ROOT',root):
                with self.assertRaises(FileNotFoundError):build(require_data=True)
                (data/'predict').mkdir();(data/'predict/test--future.json').write_text('{}')
                (data/'explain').mkdir();(data/'explain/test--future.json.gz').write_bytes(b'fixture')
                (data/'private.json').write_text('secret')
                build(require_data=True)
                self.assertTrue((root/'dist/pages/pages-data/explain/test--future.json.gz').exists())
                self.assertFalse((root/'dist/pages/pages-data/private.json').exists())
                # A frontend-only rebuild of the same snapshot must use fresh URLs,
                # including the dynamically imported transport module.
                (root/'web/independent-a/index.html').write_text('<head></head><script src="/a/app.mjs"></script>')
                (root/'web/independent-a/app.mjs').write_text("await import('./transport.mjs');")
                with patch('arcaea.app.pages.time.time_ns',return_value=100):build(require_data=True)
                first=(root/'dist/pages/index.html').read_text()
                self.assertIn('app.mjs?v=-100',first)
                self.assertIn('transport.mjs?v=-100',(root/'dist/pages/a/app.mjs').read_text())
                with patch('arcaea.app.pages.time.time_ns',return_value=200):build(require_data=True)
                self.assertNotEqual(first,(root/'dist/pages/index.html').read_text())
                self.assertIn('transport.mjs?v=-200',(root/'dist/pages/a/app.mjs').read_text())
