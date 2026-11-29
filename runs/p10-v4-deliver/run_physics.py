from common import *
for name in ('B1f-q18','B1f-q16'):
    child([OUT/'physical.py',name],OUT/f'logs/physics-{name}.log')
    print('COMPLETE',name,flush=True)
