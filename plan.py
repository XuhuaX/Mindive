"""Read-only planner for SuperServo X5 routes. All coordinates are millimetres."""
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import numpy as np
from superservo.route import parse, optimize


def plan(data):
    start = np.asarray(data['start'], dtype=float)
    if start.shape != (3,) or not np.isfinite(start).all() or np.max(abs(start)) > 5000:
        raise ValueError('起点坐标无效')
    points = parse(data['text'])
    if any(max(map(abs, p.xyz)) > 5000 for p in points):
        raise ValueError('请检查毫米坐标')
    pieces = optimize((start/1000, np.zeros(3), np.zeros(3)), points, .002)
    samples = []
    for row, (piece, point) in enumerate(zip(pieces, points), 1):
        count = max(2, round(piece.T * 10))
        for i in range(1, count+1):
            xyz = piece.at(piece.T*i/count)[0]*1000
            samples.append([xyz.round(4).tolist(), row, point.action if i==count else 'pass'])
    return dict(samples=samples, seconds=sum(p.T for p in pieces))


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        if (self.headers.get('Host') != '127.0.0.1:8770' or self.path != '/plan'
                or self.headers.get('Origin') not in ('http://127.0.0.1:8768','http://127.0.0.1:8767','http://127.0.0.1:8765')):
            return self.send_error(403)
        try:
            size = int(self.headers.get('Content-Length',0))
            if not 0 < size < 12000:
                raise ValueError('文本过长')
            result = plan(json.loads(self.rfile.read(size)))
            code = 200
        except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as exc:
            result, code = dict(error=str(exc)), 400
        blob = json.dumps(result).encode()
        self.send_response(code)
        self.send_header('Access-Control-Allow-Origin',self.headers['Origin'])
        self.send_header('Content-Type','application/json')
        self.send_header('Content-Length',str(len(blob)))
        self.end_headers()
        self.wfile.write(blob)


if __name__ == '__main__':
    HTTPServer(('127.0.0.1',8770), Handler).serve_forever()
