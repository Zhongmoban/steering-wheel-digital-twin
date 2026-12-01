"""JAKA local digital twin. Python 3.8 standard library, loopback only."""
import argparse
import json
import mimetypes
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit
from controller import Workbench, runtime_info
from trajectory import default_route, import_route
ROOT=Path(__file__).resolve().parent
WEB=ROOT/'web'
CAD_MESHES=('base_link.STL',)+tuple('%d.STL'%i for i in range(1,7))

def create_server(port=3120,controller=None):
    controller=controller or Workbench(default_route())
    csrf=secrets.token_urlsafe(32)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def valid_host(self):
            return self.headers.get('Host','').split(':')[0] in ('127.0.0.1','localhost')
        def reply(self,status,value):
            raw=json.dumps(value,ensure_ascii=False,allow_nan=False).encode('utf8')
            self.send_response(status);self.send_header('Content-Type','application/json; charset=utf-8');self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
        def do_GET(self):
            if not self.valid_host():return self.reply(403,dict(error='仅允许本机访问'))
            name=urlsplit(self.path).path
            if name=='/api/bootstrap':
                runtime=runtime_info()
                has_cad=all((WEB/'models/jaka-zu12'/mesh).is_file() for mesh in CAD_MESHES)
                return self.reply(200,dict(ok=True,token=csrf,points=default_route(),python=runtime['version'],
                                           runtime=runtime,service='jaka-workbench-v1',hasCad=has_cad))
            if name=='/api/state':
                if self.headers.get('X-Twin-Token')!=csrf:return self.reply(403,dict(error='页面会话已过期，请刷新'))
                return self.reply(200,dict(ok=True,data=controller.snapshot()))
            if name.startswith('/api/'):return self.reply(404,dict(error='接口不存在'))
            try:
                target=(WEB/unquote(name).lstrip('/')).resolve()
                if target!=WEB.resolve() and WEB.resolve() not in target.parents:return self.reply(403,dict(error='禁止访问'))
                if name=='/':target=WEB/'index.html'
                if not target.is_file():return self.reply(404,dict(error='文件不存在'))
                content=target.read_bytes();ext=target.suffix.lower()
                content_type={'.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8','.json':'application/json; charset=utf-8','.stl':'model/stl'}.get(ext,mimetypes.guess_type(str(target))[0] or 'application/octet-stream')
                self.send_response(200);self.send_header('Content-Type',content_type);self.send_header('Content-Length',str(len(content)));self.send_header('Cache-Control','no-cache');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(content)
            except (OSError,BrokenPipeError):pass
        def do_POST(self):
            if not self.valid_host() or self.headers.get('X-Twin-Token')!=csrf:return self.reply(403,dict(error='页面会话无效，请刷新'))
            origin=self.headers.get('Origin','')
            if origin and origin not in ('http://127.0.0.1:%d'%self.server.server_port,'http://localhost:%d'%self.server.server_port):return self.reply(403,dict(error='拒绝跨站请求'))
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=1200000:raise ValueError('请求大小无效')
                body=json.loads(self.rfile.read(size));client=body.get('client','');name=urlsplit(self.path).path
                if name=='/api/connect':controller.connect(body.get('mode'),body.get('ip','127.0.0.1'),client);value={}
                elif name=='/api/disconnect':controller.disconnect(client);value={}
                elif name=='/api/import':value=dict(points=import_route(body.get('filename',''),body.get('text','')))
                elif name=='/api/prepare':value=controller.prepare(body.get('points'),body.get('useLive') is True,client)
                elif name=='/api/review':value=controller.review(body.get('planId'),client)
                elif name=='/api/execute':controller.execute(body.get('planId'),client,body.get('confirmReal'));value={}
                elif name=='/api/stop':controller.request_stop(client);value={}
                elif name=='/api/shutdown':
                    if controller.state['running']:raise ValueError('设备仍在执行，请先请求停止并核对停稳')
                    controller.disconnect(controller.state['owner'] or 'shutdown-client')
                    if controller.thread:controller.thread.join(timeout=3)
                    if controller.thread and controller.thread.is_alive():raise ValueError('SDK尚未退出，请稍后重试，不要强制关闭运行中的程序')
                    threading.Thread(target=self.server.shutdown,daemon=True).start();value={}
                elif name=='/api/heartbeat':controller.heartbeat(client);value={}
                else:return self.reply(404,dict(error='接口不存在'))
                self.reply(200,dict(ok=True,data=value))
            except (ValueError,KeyError,TypeError) as exc:self.reply(409,dict(error=str(exc)))
            except Exception as exc:self.reply(500,dict(error='本地服务异常：'+str(exc)))
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    return server,controller

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=3120);args=parser.parse_args()
    server,controller=create_server(args.port)
    print('Python: %s (%s)' % (runtime_info()['version'],runtime_info()['executable']),flush=True)
    print('JAKA workbench: http://127.0.0.1:%d/ (no device connected)'%server.server_port,flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:print('Exit requested. Network stop cannot replace the physical emergency stop.',flush=True)
    finally:controller.stop.set();controller.close.set();server.server_close()
