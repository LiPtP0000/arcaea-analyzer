"""Single fit worker, same serial task process group; no retries."""
from run import make_fold,make_inner
from common import *
if __name__=='__main__':
    if sys.argv[1]=='inner':
        _,seed,fold,infold,name,spec=sys.argv[1:]
        process('inner-worker-'+seed+'-'+fold+'-'+infold+'-'+name)
        make_inner(int(seed),int(fold),int(infold),name,json.loads(spec))
    else:
        name,seed,fold,spec=sys.argv[1:]
        process('worker-'+name+'-'+seed+'-'+fold)
        make_fold(name,int(seed),int(fold),json.loads(spec))
