import fs from 'node:fs';
import path from 'node:path';
import {modelFormulas,jointExecutionFormulas,TEMPLATE_PATH} from '../../../formula-catalog.mjs';
import katex from '../../../vendor/katex/katex.mjs';
const modelIndex=process.argv.indexOf('--model'),fileIndex=process.argv.indexOf('--model-file');
const model=modelIndex>=0?process.argv[modelIndex+1]:JSON.parse(fs.readFileSync('models/active.json','utf8')).modelVersion;
if(!/^[A-Za-z0-9._-]+$/.test(model))throw Error('Invalid model identifier');
const bundle=JSON.parse(fs.readFileSync(fileIndex>=0?process.argv[fileIndex+1]:(process.env.ANALYZER_TEST_MODEL||`models/${model}/model.json`),'utf8'));
const formulas=modelFormulas(bundle,JSON.parse(fs.readFileSync(TEMPLATE_PATH,'utf8')));
const profile=process.env.ANALYZER_CONFIG?JSON.parse(fs.readFileSync(process.env.ANALYZER_CONFIG,'utf8')):null;
const rulesDirectory=process.env.ARCAEA_RULES_DIR||profile?.rules||'rules';
const execution=jointExecutionFormulas(JSON.parse(fs.readFileSync(TEMPLATE_PATH,'utf8')),...['execution','judgment','techniques'].map(name=>JSON.parse(fs.readFileSync(path.resolve(rulesDirectory,`${name}.json`),'utf8'))));
for(const card of [...formulas.relation,...formulas.aspects,...execution.cards])for(const equation of card.equations){if(/[\u3400-\u9fff]/u.test(equation))throw Error(`Chinese prose inside formula ${card.id}`);katex.renderToString(equation,{throwOnError:true,strict:'error',trust:false});}
process.stdout.write(JSON.stringify(process.argv.includes('--summary')?{passed:true,modelVersion:bundle.modelVersion,cards:formulas.relation.length+formulas.aspects.length,executionCards:execution.cards.length}:{formulas,execution})+'\n');
