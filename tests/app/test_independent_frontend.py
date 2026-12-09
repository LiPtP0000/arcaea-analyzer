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




class IndependentFrontendWithoutSockets(unittest.TestCase):

    def test_trace_exports_path_once_with_chart_time_origin(self):
        from arcaea.model.independent import join_trace
        plan = dict(timeOriginMs=100, contacts=[dict(id='c', finger='L.index', startMs=0, endMs=1000,
                    path=[dict(timeMs=0, point=[0, 0]), dict(timeMs=1000, point=[1, 0])])],
                    report=dict(judgmentHits=[]))
        local = [dict(startMs=100, endMs=600), dict(startMs=600, endMs=1100)]
        join_trace(local, plan, 'replay-only')
        self.assertEqual(local[0]['contacts'][0]['path'],
                         [dict(timeMs=100, point=[0, 0]), dict(timeMs=1100, point=[1, 0])])
        self.assertNotIn('path', local[1]['contacts'][0])
        self.assertEqual(plan['contacts'][0]['path'][0]['timeMs'], 0)


    def test_timeline_uses_real_evidence_and_separated_windows(self):
        import subprocess
        from arcaea.common.paths import ROOT
        program = """import assert from 'node:assert/strict';
        import fs from 'node:fs';import {gunzipSync} from 'node:zlib';
        import {buildLoadTimeline,handTravel} from './web/independent-a/app.mjs';
        assert.equal(buildLoadTimeline({allSegments:[]}),null);
        const contact=(id,finger,a,b,p,q)=>({id,finger,startMs:a,endMs:b,path:[{timeMs:a,point:p},{timeMs:b,point:q}]});
        const left=contact('l','L.index',0,1000,[0,0],[3,4]);
        const right=contact('r','R.index',0,1000,[0,0],[0,2]);
        const next=contact('n','L.index',2000,3000,[6,8],[6,8]);
        const distance=cs=>handTravel(cs).reduce((v,m)=>v+m.distance,0);
        assert.equal(distance([left,right,next]),12,'Both hands and released travel count');
        assert.equal(distance([left,{...left,id:'extra',finger:'L.middle'}]),5,'Same-hand coincident fingers do not double travel');
        const split={...left,path:[left.path[0],{timeMs:500,point:[1.5,2]},left.path[1]]};
        assert.equal(distance([split]),distance([left]),'Collinear subdivision preserves distance');
        const fixture={allSegments:[{startMs:0,endMs:4000,contacts:[left,right,next],judgments:[],totalContribution:999}]};
        const measured=buildLoadTimeline(fixture);
        assert.deepEqual(measured.bins.map(b=>b.intensity),buildLoadTimeline({...fixture,segmentContributionsAvailable:false}).bins.map(b=>b.intensity),'Allocation cannot change ranking');
        for(const b of measured.bins)assert.equal(b.intensity,(b.relative.actions+b.relative.movement)/2);
        assert(Math.abs(Math.max(...measured.bins.map(b=>b.relative.actions))-1)<1e-10);
        assert(Math.abs(Math.max(...measured.bins.map(b=>b.relative.movement))-1)<1e-10);

        for(const id of ['sayonarahatsukoi--future','acheron--future','namelesspassion--future','designant--future']){
          const raw=JSON.parse(gunzipSync(fs.readFileSync('public/pages-data/explain/'+id+'.json.gz')));
          const before=JSON.stringify(raw),data=buildLoadTimeline(raw);
          assert.equal(JSON.stringify(raw),before,'Presentation mutated prediction payload');
          assert.equal(data.allocated,false);assert.equal(data.peaks.length,3);
          assert(data.bins.length>=60&&data.bins.length<=100);
          const contacts=new Map(raw.allSegments.flatMap(s=>s.contacts).map(c=>[c.id,c]));
          for(const bin of data.bins){
            assert(Number.isFinite(bin.intensity)&&bin.intensity>=0&&bin.intensity<=1);
            const starts=[...contacts.values()].filter(c=>c.startMs>=bin.startMs&&c.startMs<bin.endMs).length;
            assert(Math.abs(bin.metrics.actions-starts*1000/(bin.endMs-bin.startMs))<1e-10);
          }
          for(const peak of data.peaks){
            assert.equal(peak.endMs-peak.startMs,6000);
            assert(peak.tags.length>0&&peak.tags.length<=2);
            assert(peak.tags.every(t=>['触键密集','位移密集'].includes(t)));
          }
          const ordered=[...data.peaks].sort((a,b)=>a.startMs-b.startMs);
          for(let i=1;i<ordered.length;i++)assert(ordered[i].startMs-ordered[i-1].endMs>=6000);
          // Repeated contact records cannot inflate the displayed physical evidence.
          const duplicated={...raw,allSegments:raw.allSegments.map(s=>({...s,contacts:[...s.contacts,...s.contacts]}))};
          assert.deepEqual(buildLoadTimeline(duplicated).bins,data.bins);
          const silent={allSegments:raw.allSegments.map(s=>({...s,contacts:[],judgments:[]}))};
          assert(buildLoadTimeline(silent).bins.every(b=>b.intensity===0));
          assert.equal(buildLoadTimeline(silent).peaks.length,0);
        }
        """
        subprocess.run(['node','--single-threaded','--input-type=module','-e',program],cwd=ROOT,check=True,capture_output=True,timeout=30)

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









class ChartPreviewProjection(unittest.TestCase):
    def test_uses_actual_input_consumption_and_aff_time(self):
        from arcaea.app.chart_preview import project
        source = dict(timeOriginMs=2274, judgments=[dict(id='judge-0', source='object-0')],
                      objects=[dict(id='object-0', kind='sky', timeMs=0, endMs=0, point=[.5,.4],
                                    group=0, width=1, judgmentCount=1, auxiliary=False)])
        plan = dict(timeOriginMs=2274, contacts=[
            dict(id='left', finger='L.thumb', startMs=3, endMs=14),
            dict(id='right', finger='R.index', startMs=-2, endMs=20),
        ], report=dict(judgmentHits=[dict(source='object-0', judgment='judge-0', contact='right', timeMs=0)],
                       timelineAudit=dict(physicalInputConsumptions=[
                           dict(source='object-0', contact='left', timeMs=3, targetJudgmentHit=False),
                       ])))
        data = project('test:future', 'normal', dict(events=[]), source, plan, {})
        note = data['notes'][0]
        self.assertEqual(note['t0'], 2274)
        self.assertEqual(note['hits'], 1)
        self.assertEqual(note['presses'], [dict(contact='left', timeMs=2277, scored=False)])
        self.assertEqual(data['contacts'], {'left': dict(finger='L.thumb', startMs=2277, endMs=2288)})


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
            for name in ('app.mjs','transport.mjs','anomaly-effects.mjs','chart-preview.mjs','style.css'):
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
            self.assertTrue((output/'a/anomaly-effects.mjs').exists())
            self.assertTrue((output/'a/chart-preview.mjs').exists())
            self.assertTrue((output/'vendor/katex/katex.mjs').exists())
            self.assertFalse((output/'vendor/katex/private.json').exists())
            self.assertTrue((output/'.gitignore').exists())
            import subprocess
            subprocess.run(['git','init','-q',str(output)],check=True)
            blocked=['AGENTS.md','SESSION.md','src/secret.py','data/debug.json','a/debug.json','vendor/katex/private.json','notes.tmp']
            result=subprocess.run(['git','check-ignore','--stdin'],input='\n'.join(blocked)+'\n',cwd=output,text=True,capture_output=True,check=True)
            self.assertEqual(result.stdout.splitlines(),blocked)
            for name in ('index.html','a/app.mjs','a/anomaly-effects.mjs','vendor/katex/katex.mjs','vendor/katex/fonts/KaTeX_Main-Regular.woff2'):
                self.assertEqual(subprocess.run(['git','check-ignore','-q',name],cwd=output).returncode,1,name)


class PublicPagesData(unittest.TestCase):
    def test_anomaly_themes_preserve_prediction_mode_boundaries(self):
        import subprocess
        from arcaea.common.paths import ROOT
        program = """import assert from 'node:assert/strict';import fs from 'node:fs';
        import {ANOMALY_THEMES,SONG_THEMES,MODE_PREVIEW_IDS,anomalyPresentation as view} from './web/independent-a/anomaly-effects.mjs';
        const charts=JSON.parse(fs.readFileSync('public/pages-data/charts.json')).charts;
        const expected={grievouslady:'grievous',fractureray:'fracture',tempestissimo:'tempest',testify:'testify',deinosphainein:'deinos',aegleseeker:'aegleseeker',arghena:'insight',alterego:'alterego',undyingmacula:'macula',cataclysmcry:'cataclysm',arcanaeden:'arcanaeden',pentiment:'pentiment',worldender:'maou',infinitestrife:'infinitestrife'};
        assert.deepEqual(SONG_THEMES,expected);assert.equal(Object.keys(ANOMALY_THEMES).length,14);
        assert.deepEqual(MODE_PREVIEW_IDS,['designant:future','designant:beyond','lamentrain:future','lamentrain:beyond','yourbestnightmare:beyond']);
        for(const [song,key] of Object.entries(expected)){
          const rows=charts.filter(c=>c.id.split(':')[0]===song);assert(rows.length,song);
          for(const row of rows)for(const mode of ['normal','anomaly'])for(const has of [false,true]){
            const state=view(row.id,mode,has);assert.equal(state.themeKey,key);assert.equal(state.canSwitch,false);assert.equal(state.modeAnomaly,false);assert.equal(state.officialComparable,true);
          }
          for(const difficulty of ['past','present','future','beyond','eternal','inscribed'])assert.equal(view(song+':'+difficulty).themeKey,key);
        }
        for(const id of MODE_PREVIEW_IDS){
          assert.deepEqual(view(id,'normal',true),{canSwitch:true,modeAnomaly:false,themeKey:null,officialComparable:true});
          assert.deepEqual(view(id,'anomaly',true),{canSwitch:true,modeAnomaly:true,themeKey:'insight',officialComparable:false});
          assert.equal(view(id,'anomaly',false).themeKey,null);
        }
        for(const id of ['designant:past','designant:present','worldvanquisher:future','vexaria:future'])assert.equal(view(id,'anomaly',true).themeKey,null);
        assert.equal(ANOMALY_THEMES.aegleseeker.title,'In that light, I found deliverance');
        assert.equal(ANOMALY_THEMES.tempest.base,'#1f1e33');assert.equal(ANOMALY_THEMES.insight.highlight,'#fde047');
        assert.equal(ANOMALY_THEMES.maou.title,'The border of divinity');
        // 魔王 is World Ender; both catalog difficulties retain ordinary data.
        assert.deepEqual(charts.filter(c=>c.id.startsWith('worldender:')).map(c=>c.id).sort(),['worldender:beyond','worldender:future']);
        assert.equal(view('worldender:future').themeKey,'maou');assert(!Object.hasOwn(SONG_THEMES,'worldvanquisher'));
        // All text tokens over each theme's opaque data surface meet AA.
        function lum(hex){const c=hex.match(/../g).slice(1).map(x=>parseInt(x,16)/255).map(x=>x<=.04045?x/12.92:((x+.055)/1.055)**2.4);return c[0]*.2126+c[1]*.7152+c[2]*.0722;}
        function L(hex){return lum('00'+hex.slice(1));}
        for(const t of Object.values(ANOMALY_THEMES))for(const text of ['#f8f6fc','#c9c5d8',t.highlight])assert((L(text)+.05)/(L(t.surface)+.05)>=4.5,t.title+' contrast');
        """
        subprocess.run(['node','--single-threaded','--input-type=module','-e',program],cwd=ROOT,check=True,capture_output=True,timeout=20)

    def test_production_scope_and_stale_preview_inputs(self):
        import gzip
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace
        from unittest.mock import patch
        from arcaea.app import independent_frontend as frontend
        from arcaea.common.paths import ROOT
        from arcaea.common.chart_scope import EXCLUDED_CHART_IDS
        original_read = frontend.read
        config = original_read(ROOT/'config/frontend-a.json')
        expected = {'designant:future', 'designant:beyond', 'lamentrain:future', 'lamentrain:beyond', 'yourbestnightmare:beyond'}
        self.assertEqual(set(config['optionalInputCharts']), expected)
        # Publication CI has the committed public catalog, not local corpus/run caches.
        public = ROOT/'public/pages-data'
        ids = {r['id'] for r in original_read(public/'charts.json')['charts']}
        self.assertEqual(len(ids), 728)
        self.assertFalse(EXCLUDED_CHART_IDS & ids)
        self.assertTrue(expected <= ids)
        self.assertEqual(set(original_read(public/'manifest.json')['chartIds']), ids)
        model = original_read(public/'model.json')
        self.assertFalse(EXCLUDED_CHART_IDS & set(model['trainingIds'] + model['testIds']))
        for cid in EXCLUDED_CHART_IDS:
            name = cid.replace(':', '--') + '.json'
            self.assertFalse((public/'predict'/name).exists())
            self.assertFalse((public/'explain'/(name+'.gz')).exists())

        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            def write(name, value):
                path = root/name
                path.parent.mkdir(parents=True, exist_ok=True)
                payload = json.dumps(value).encode()
                path.write_bytes(gzip.compress(payload) if path.suffix == '.gz' else payload)
            write('models/active.json', dict(modelVersion='fixture'))
            write('models/fixture/model.json', model)
            write('models/fixture/deployment.json', dict(snapshot='snapshot'))
            write('config/frontend-a.json', dict(
                optionalInputCharts=sorted(expected), previewInputs='previews.json',
                executionInputs='accepted.json',
                executionAnalysis=dict(predictions='predictions.json', model='converter.json')))
            # Stale snapshot rows and malformed preview entries must be excluded
            # before any attempt to read their nonexistent physical artifacts.
            stale = expected | EXCLUDED_CHART_IDS
            write('snapshot/frozen-features.json.gz', dict(rows=[dict(id=cid, features={}, affIndependentDemandIndex=.5) for cid in sorted(stale)]))
            write('snapshot/contract.json', dict(rows=[dict(id=cid, quality={}) for cid in sorted(stale)]))
            raw = dict.fromkeys(model['features'], 1.)
            raw.update(burst_same_finger=4., bonus_event=model['preprocessing']['bonusGate'] + 2.)
            previews = [dict(id=cid, catalog=dict(id=cid), previews={mode:dict(raw=raw, quality={}) for mode in ('normal','anomaly')}) for cid in sorted(expected)]
            green = next(entry for entry in previews if entry['id']=='yourbestnightmare:beyond')
            green['previews']['anomaly'] = dict(previewOnly=True, quality={}, input='stale-plan',
                                                executionProvenance=dict(softwareAccepted=False))
            modes = [(cid, cid + '__anomaly') for cid in sorted(expected)]
            ids_by_mode = [cid for pair in modes for cid in pair]
            write('accepted.json', dict(sourceRun=str(root / 'fresh'), rows=[dict(id=cid, input=f'fresh/{cid}', softwareAccepted=True,
                                                  yellowLineClear=True) for cid in ids_by_mode]))
            write('converter.json', dict(modelVersion='fixed-converter'))
            write('predictions.json', dict(report=dict(sourceRun='fresh', method='fixed-converter-rescore'),
                                          rows=[dict(id=cid, estimate=10.5, modelVersion='fixed-converter')
                                                  for cid in ids_by_mode]))
            previews.extend(dict(id=cid) for cid in sorted(EXCLUDED_CHART_IDS | {'unconfigured:future'}))
            write('previews.json', dict(charts=previews))
            # Formula generation is independent of chart admission; keep this
            # test on the real snapshot/preview loader without invoking Node.
            with patch.object(frontend, 'ROOT', root), patch.object(frontend.subprocess, 'run', return_value=SimpleNamespace(stdout='{}')):
                snapshot = frontend.selected_snapshot(index_aff=False)
            self.assertEqual(set(snapshot.rows), expected)
            self.assertEqual(set(snapshot.contract), expected)
            self.assertEqual(set(snapshot.preview_inputs), expected)
            self.assertEqual({r['id'] for r in snapshot.preview_catalog}, expected)
            for modes in snapshot.preview_inputs.values():
                self.assertEqual(set(modes), {'normal', 'anomaly'})
                for row in modes.values():
                    if row.get('previewOnly'):
                        self.assertNotIn('features', row)
                        continue
                    self.assertEqual(row['features']['burst_same_finger'], 2.)
                    self.assertAlmostEqual(row['features']['bonus_instant'], 2.)
            anomaly = snapshot.preview_point('yourbestnightmare:beyond', 'anomaly')
            self.assertFalse(anomaly['officialComparable'])
            self.assertNotIn('estimate', anomaly)
            self.assertEqual(anomaly['executionAnalysis']['estimate'], 10.5)
            self.assertEqual(anomaly['executionStatus'], 'accepted')
            self.assertEqual(snapshot.execution_inputs[('yourbestnightmare:beyond', 'anomaly')],
                             str(root / 'fresh/yourbestnightmare:beyond__anomaly'))
            for cid in EXCLUDED_CHART_IDS:
                with self.assertRaises(ValueError): snapshot.point(cid)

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
            for name in ('index.html','formulas.html','app.mjs','transport.mjs','anomaly-effects.mjs','chart-preview.mjs','style.css'):
                (root/'web/independent-a'/name).write_text('<head></head>')
            (root/'vendor/katex/fonts').mkdir(parents=True)
            data=root/'public/pages-data';data.mkdir(parents=True)
            (data/'manifest.json').write_text(json.dumps(dict(format='arcaea-pages-data/1',chartIds=['test:future'],
                                                              chartPreviewModes={'test:future':['normal']})))
            for name in ('model','formulas','charts','trends'):(data/(name+'.json')).write_text('{}')
            with patch('arcaea.app.pages.ROOT',root):
                with self.assertRaises(FileNotFoundError):build(require_data=True)
                (data/'predict').mkdir();(data/'predict/test--future.json').write_text('{}')
                (data/'explain').mkdir();(data/'explain/test--future.json.gz').write_bytes(b'fixture')
                with self.assertRaises(FileNotFoundError):build(require_data=True)
                previews=data/'chart-preview/normal';previews.mkdir(parents=True)
                (previews/'test--future.json.gz').write_bytes(b'preview')
                (data/'private.json').write_text('secret')
                build(require_data=True)
                self.assertTrue((root/'dist/pages/pages-data/explain/test--future.json.gz').exists())
                self.assertTrue((root/'dist/pages/pages-data/chart-preview/normal/test--future.json.gz').exists())
                self.assertFalse((root/'dist/pages/pages-data/private.json').exists())
                # A frontend-only rebuild of the same snapshot must use fresh URLs,
                # including the dynamically imported transport module.
                (root/'web/independent-a/index.html').write_text('<head></head><script src="/a/app.mjs"></script>')
                (root/'web/independent-a/app.mjs').write_text("await import('./transport.mjs');import {createAnomalyEffects} from './anomaly-effects.mjs';")
                with patch('arcaea.app.pages.time.time_ns',return_value=100):build(require_data=True)
                first=(root/'dist/pages/index.html').read_text()
                self.assertIn('app.mjs?v=-100',first)
                self.assertIn('transport.mjs?v=-100',(root/'dist/pages/a/app.mjs').read_text())
                self.assertIn('anomaly-effects.mjs?v=-100',(root/'dist/pages/a/app.mjs').read_text())
                with patch('arcaea.app.pages.time.time_ns',return_value=200):build(require_data=True)
                self.assertNotEqual(first,(root/'dist/pages/index.html').read_text())
                self.assertIn('transport.mjs?v=-200',(root/'dist/pages/a/app.mjs').read_text())


class DualLoadProfileTest(unittest.TestCase):
    def test_positive_reference_and_ties(self):
        from arcaea.app.load_profile import contribution_score, grade
        self.assertIsNone(contribution_score(1e-12,[.001,1],[0,100]))
        self.assertEqual(grade(None),'—')
        self.assertEqual(contribution_score(.0001,[.001,1],[0,100]),0)
        self.assertAlmostEqual(contribution_score(.5005,[.001,1],[0,100]),5)
        self.assertEqual([grade(x) for x in [0,2,4,6,8,9.5]],['F','D','C','B','A','S'])

    def test_physical_aggregation_and_missing(self):
        from arcaea.app.load_profile import physical_values, AXES, PhysicalReference
        model=dict(features=['burst_same_finger','tech_a','tech_b'],scale=[2,2,4],
                   groupMapping=dict(burst_same_finger='burst',tech_a='technique',tech_b='technique'))
        v=physical_values(dict(burst_same_finger=3,tech_a=2,tech_b=8),model)
        self.assertEqual(v['burst'],9)
        self.assertEqual(v['technique'],1.5)
        self.assertIsNone(v['rhythm'])
