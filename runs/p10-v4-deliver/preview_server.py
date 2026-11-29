"""Read-only selected-model smoke server; no legacy process or DB mutation."""
from common import *
from arcaea.app.independent_frontend import selected_snapshot,Server
from http.server import SimpleHTTPRequestHandler,ThreadingHTTPServer
import threading
class Assets(SimpleHTTPRequestHandler):
    def __init__(self,*args,**kwargs):super().__init__(*args,directory=str(ROOT),**kwargs)
    def do_GET(self):
        if not self.path.startswith('/vendor/katex/'):self.send_error(404);return
        super().do_GET()
backend=ThreadingHTTPServer(('127.0.0.1',0),Assets)
thread=threading.Thread(target=backend.serve_forever,daemon=True);thread.start()
snapshot=selected_snapshot(index_aff=False)
server=Server(('127.0.0.1',18896),snapshot,'http://127.0.0.1:'+str(backend.server_port))
server.chart_library=read(ROOT/'public/pages-data/charts.json')
def stop(signum,frame):raise KeyboardInterrupt
signal.signal(signal.SIGTERM,stop)
print('READY',snapshot.model['modelVersion'],flush=True)
try:server.serve_forever(poll_interval=.25)
except KeyboardInterrupt:pass
finally:server.server_close();backend.shutdown();backend.server_close();thread.join(timeout=2)
