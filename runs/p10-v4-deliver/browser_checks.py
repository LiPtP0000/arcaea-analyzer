"""Bounded owned local HTTP/browser smoke check of selected-model endpoints."""
from common import *
import http.client

def main():
    serverlog=(OUT/'browser-server.log').open('w');server=subprocess.Popen([sys.executable,'-B',str(OUT/'preview_server.py')],cwd=ROOT,stdout=serverlog,stderr=subprocess.STDOUT,start_new_session=True)
    write(OUT/'browser-server-process.json',dict(pid=server.pid,pgid=server.pid,started=time.time(),command='preview_server.py'))
    browser=None
    try:
        for _ in range(100):
            if server.poll() is not None:raise RuntimeError('Local smoke server exited; inspect browser-server.log')
            try:
                c=http.client.HTTPConnection('127.0.0.1',18896,timeout=1);c.request('GET','/api/a/model');ready=c.getresponse().status==200;c.close()
                if ready:break
            except OSError:pass
            time.sleep(.1)
        else:raise RuntimeError('Local smoke server did not become ready')
        env=dict(os.environ,ANALYZER_FRONTEND_URL='http://127.0.0.1:18896',ANALYZER_FRONTEND_OUTPUT=str(OUT/'browser'))
        browser=subprocess.Popen(['node','--single-threaded',str(ROOT/'src/arcaea/app/independent_frontend_browser.mjs')],cwd=ROOT,env=env,start_new_session=True)
        try:code=browser.wait(timeout=240)
        except BaseException:terminate_tree(browser);raise
        if code:raise RuntimeError('API browser smoke failed: '+str(code))
        print('PASS: selected-model HTTP/browser smoke, desktop and mobile',flush=True)
    finally:
        if browser and browser.poll() is None:terminate_tree(browser)
        if server.poll() is None:terminate_tree(server)
        serverlog.close()
if __name__=='__main__':main()
