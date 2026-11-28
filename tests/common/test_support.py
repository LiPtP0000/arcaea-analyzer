"""Shared model selection for isolated development tests, never production activation."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
import os
from pathlib import Path

ROOT = PROJECT_ROOT


def model_path():
    explicit = os.environ.get('ANALYZER_TEST_MODEL')
    if explicit:
        return Path(explicit).resolve()
    version=json.loads((ROOT/'models/active.json').read_text())['modelVersion']
    bundle=json.loads((ROOT/'models'/version/'model.json').read_bytes())
    if bundle.get('format')=='independent-a-model/1':
        # Native transport tests need a native family fixture, independent of
        # whether the selected frontend uses the separate frozen-A contract.
        bundle=risk_fixture_bundle()
    # Deliberately arbitrary weights: this exercises transport and formula parity,
    # and is never a calibrated candidate or a production selection.
    bundle.update(modelVersion='execution-v2-test-fixture',judgmentSemantics='judgment/2',executionSemantics='execution/2')
    target=ROOT/'runtime/test-fixtures/model.json';target.parent.mkdir(parents=True,exist_ok=True)
    target.write_text(json.dumps(bundle))
    return target



def model_bundle():
    return json.loads(model_path().read_text())


def local_fixture_bundle():
    """An explicit local-aggregation family fixture, independent of selection."""
    import sys
    sys.path.insert(0,str(ROOT/'src'))
    from arcaea.model.local import make_bundle
    spec=json.loads((ROOT/'config/local_model.json').read_text())
    spec['candidateVersion']='local-family-fixture'
    bundle=make_bundle(dict(format='arcaea-analyzer-model/1',range=dict(score=dict(min=7,max=13)),display={},readingEnvironment=dict(lightFactor=1.1)),spec)
    bundle.update(judgmentSemantics='judgment/2',executionSemantics='execution/2',featureVersion='demands/2')
    return bundle


def risk_fixture_bundle():
    import sys
    sys.path.insert(0,str(ROOT/'src'))
    from arcaea.model.formulas import initial_parameters
    spec=json.loads((ROOT/'config/model.json').read_text())
    axes=('burst','endurance','aim','arc','rhythm','coordination','multi','reading')
    references={a:1. for a in axes};distributions={a:[] for a in axes}
    # A complete native API fixture uses arbitrary unit references and empty
    # display samples. It never reads rating labels or changes model selection.
    return dict(format='arcaea-analyzer-model/1',
                demandReferences=references,
                range=dict(score=dict(min=7.,max=13.),features={a:dict(min=0.,max=1.) for a in axes}),
                display=dict(sampleCount=0,distributions=distributions,burdenReferences=references,
                    burdenDistributions=distributions,equivalentReferences=references,equivalentDistributions=distributions),
                readingEnvironment=dict(lightFactor=1.),
                judgmentSemantics='judgment/2',executionSemantics='execution/2',modelVersion='risk-family-fixture',featureVersion=spec['factsVersion'],
                predictor=dict(method='calibrated-risk',riskModel=dict(formulas=spec['formulas'],total=spec['total'],
                    reference={a:1 for a in ('burst','endurance','aim','arc','rhythm','coordination','multi','reading')},parameters=initial_parameters())))
