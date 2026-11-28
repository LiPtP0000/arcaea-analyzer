// Development entrypoint: native sensitivity, Python assembly, local KaTeX validation.
import {spawnSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
const root=fileURLToPath(new URL('../../../',import.meta.url));
const result=spawnSync(path.join(root,'src/arcaea/app/python.sh'),[path.join(root,'src/arcaea/model/explain.py'),...process.argv.slice(2)],{cwd:root,stdio:'inherit'});
if(result.error)throw result.error;
process.exit(result.status??1);
