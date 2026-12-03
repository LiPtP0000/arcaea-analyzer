"""Artifact reuse/resume and process cleanup across actual CLI boundaries."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from arcaea.common.paths import ROOT
from arcaea.common import json_codec as json
from arcaea.app.pipeline import native,configuration


class PipelineTest(unittest.TestCase):

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(dir=ROOT/'runtime',prefix='pipeline-test-');self.addCleanup(self.temp.cleanup)
        self.folder=Path(self.temp.name);self.aff=self.folder/'sample.aff'
        self.aff.write_text('AudioOffset:0\n-\ntiming(0,150,4);(0,1);(100,4);hold(300,1000,2);')

    def cli(self,*args,code=0):
        result=subprocess.run([str(ROOT/'analyzer'),*map(str,args)],cwd=self.folder,text=True,capture_output=True)
        self.assertEqual(result.returncode,code,result.stderr);return result


    def test_cache_and_resume_restore_subset_and_data_directory(self):
        data=self.folder/'data';first=self.folder/'first';second=self.folder/'second'
        self.cli('run','--file',self.aff,'--data',data,'--output',first)
        a=json.loads((first/'manifest.json').read_bytes());self.assertEqual(a['total'],1);self.assertEqual(a['counts']['valid'],1)
        self.assertFalse(a['configuration']['annotationInput']);self.assertFalse(a['configuration']['officialInput'])
        self.assertFalse(any(a['rows'][0]['cacheHits'].values()))
        self.cli('run','--file',self.aff,'--data',data,'--output',second)
        b=json.loads((second/'manifest.json').read_bytes());self.assertTrue(all(b['rows'][0]['cacheHits'].values()))
        self.cli('run','--resume',first)
        resumed=json.loads((first/'manifest.json').read_bytes());self.assertEqual(resumed['rows'],a['rows']);self.assertEqual(resumed['total'],1)
        self.cli('run','--resume',first,'--beam-width','13',code=2)
        self.assertEqual(json.loads((first/'manifest.json').read_bytes())['rows'],a['rows'])

    def test_unsupported_chart_stays_in_denominator(self):
        self.aff.write_text('AudioOffset:0\nTimingPointDensityFactor:-1\n-\ntiming(0,150,4);hold(0,1000,1);')
        out=self.folder/'special'
        self.cli('run','--file',self.aff,'--data',self.folder/'data','--output',out,code=1)
        m=json.loads((out/'manifest.json').read_bytes());self.assertEqual(m['completed'],1);self.assertEqual(m['total'],1)
        self.assertEqual(m['counts']['unsupported'],1);self.assertNotIn('execution',m['rows'][0]['artifacts'])





    def test_worker_timeout_stops_owned_children(self):
        script=self.folder/'slow';script.write_text('#!/bin/sh\nsleep 30 &\nwait\n');script.chmod(0o755)
        config=configuration();config['engine']=str(script)
        with patch('arcaea.app.pipeline.configuration',return_value=config):
            with self.assertRaisesRegex(ValueError,'process group was stopped'):
                native('judgment',self.aff,timeout=.1,work=self.folder/'worker')
        process=json.loads((self.folder/'worker/process.json').read_bytes())
        # No live (non-zombie) process may retain the owned group after cleanup.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():continue
            try:
                stat=(entry/'stat').read_text().split(') ',1)[1].split()
                self.assertFalse(int(stat[2])==process['pgid'] and stat[0]!='Z')
            except (FileNotFoundError,ProcessLookupError):pass

    def test_zero_timeout_waits_for_completion(self):
        script=self.folder/'finite-worker'
        script.write_text("#!/bin/sh\nsleep 0.05\nprintf '{\"ok\":true}\\n'\n")
        script.chmod(0o755)
        config=configuration();config['engine']=str(script)
        with patch('arcaea.app.pipeline.configuration',return_value=config):
            result=native('judgment',self.aff,timeout=0,work=self.folder/'finite')
        self.assertEqual(result,dict(ok=True))
