"""Loopback keep-alive relay. Run alongside the existing 8771 simulation."""
import json
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.client import HTTPConnection
from urllib.parse import urlsplit

def request(path, body=None):
    conn = HTTPConnection('127.0.0.1', int(os.getenv('WEB_PORT',8771)), timeout=5)
    try:
        conn.request('GET' if body is None else 'POST', path, body, {'Content-Type':'application/json'})
        response = conn.getresponse()
        return response.status, response.getheader('Content-Type'), response.read()
    finally:
        conn.close()

class Relay(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    timeout = 30
    def handle_request(self):
        if self.headers.get('Host') != '127.0.0.1:8773' or self.headers.get('Origin') not in (None,'http://127.0.0.1:8773'):
            return self.send_error(403)
        path = urlsplit(self.path).path
        body = None
        if self.command == 'POST':
            size = int(self.headers.get('Content-Length','0'))
            if path != '/api/control' or not 0<size<=16384 or self.headers.get_content_type()!='application/json':
                return self.send_error(400)
            body = self.rfile.read(size)
        elif path not in ('/', '/api/status') and not path.startswith('/frame/'):
            return self.send_error(404)
        code, kind, data = request(self.path, body)
        if body and code==202 and json.loads(body)['op'] in ('jog','stick'):
            ack = json.loads(data)
            deadline = time.monotonic()+1.6
            while time.monotonic()<deadline:
                time.sleep(.015)
                state = json.loads(request('/api/status')[2])
                if state['ack']>=ack['id']:
                    ack['state']=state
                    data=json.dumps(ack).encode()
                    break
        self.send_response(code)
        self.send_header('Content-Type',kind)
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def dispatch(self):
        try:
            self.handle_request()
        except (OSError, ValueError, KeyError):
            self.close_connection=True
    do_GET = do_POST = dispatch
    def log_message(self,*args):
        pass

if __name__=='__main__':
    ThreadingHTTPServer(('127.0.0.1',8773),Relay).serve_forever()
