"""One bounded CPU optimization at a time, streamed to the SpotWeldCell UI."""
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from threading import Lock
from time import perf_counter
import base64,gzip,json,os,traceback,gc
from engine import Solver
import layout

LOCK=Lock()
SITE=os.environ.get('SITE','https://socs-multirobotspots.onrender.com')
class Handler(BaseHTTPRequestHandler):
    protocol_version='HTTP/1.0'
    def headers_for(self,status,kind):
        self.send_response(status)
        self.send_header('Content-Type',kind)
        self.send_header('Access-Control-Allow-Origin',SITE)
        self.send_header('Cache-Control','no-store')
        self.end_headers()
    def do_GET(self):
        if self.path not in ('/','/health'):return self.send_error(404)
        self.headers_for(200,'application/json')
        self.wfile.write(json.dumps({'engine':'SpotWeldCell CPU','busy':LOCK.locked()}).encode())
    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header('Access-Control-Allow-Origin',SITE)
        self.send_header('Access-Control-Allow-Headers','Content-Type')
        self.send_header('Access-Control-Allow-Methods','POST')
        self.end_headers()
    def emit(self,**data):
        self.wfile.write(json.dumps(data,separators=(',',':')).encode()+b'\n')
        self.wfile.flush()
    def do_POST(self):
        if self.path!='/optimize':return self.send_error(404)
        if self.headers.get('Origin')!=SITE:return self.send_error(403)
        if self.headers.get('Content-Type')!='application/json' or not 0<int(self.headers.get('Content-Length','0'))<=2048:
            return self.send_error(400)
        try:
            body=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            width=body['width']
            if type(width)!=int or width not in (1,3,5,10) or body['fixture'] not in ('clear100','layout'):raise ValueError()
            if body['fixture']=='layout':layout.validate(body)
        except (TypeError,ValueError,KeyError):return self.send_error(400)
        if not LOCK.acquire(False):
            self.headers_for(409,'application/json')
            return self.emit(error='CPU busy. Please try again after the current run.')
        try:
            self.headers_for(200,'application/x-ndjson')
            t=perf_counter()
            def progress(message):
                elapsed=perf_counter()-t
                if elapsed>900:raise TimeoutError()
                self.emit(progress=message,elapsed=round(elapsed,2))
            progress('Preparing CPU mesh BVH')
            result=layout.solve(body,progress) if body['fixture']=='layout' else Solver(progress,width).optimize()
            result['elapsed']=round(perf_counter()-t,3)
            result['width']=width
            progress('Validated. Encoding replay')
            packed=gzip.compress(json.dumps(result,separators=(',',':')).encode(),3)
            self.emit(result=base64.b64encode(packed).decode())
        except layout.LayoutError as ex:self.emit(error=str(ex))
        except ConnectionError:pass
        except Exception:
            traceback.print_exc()
            self.emit(error='Run failed or timed out. No unverified solution was published.')
        finally:
            gc.collect()
            LOCK.release()

if __name__=='__main__':
    ThreadingHTTPServer(('0.0.0.0',int(os.getenv('PORT','8080'))),Handler).serve_forever()

