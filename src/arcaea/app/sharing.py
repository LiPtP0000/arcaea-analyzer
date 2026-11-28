"""Opt-in, expiring, read-only JSON gateway. Never proxy the legacy API."""
from __future__ import annotations

import http.client
import json
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, quote, urlsplit

ORIGIN = 'https://liptp0000.github.io'
ROUTES = {'model', 'formulas', 'charts', 'trends', 'predict', 'explain'}
MAX_RESPONSE = 64 * 1024 * 1024


class ShareServer(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 8

    def __init__(self, address, upstream, minutes=60):
        url = urlsplit(upstream)
        if (url.scheme != 'http' or url.hostname not in ('localhost', '127.0.0.1', '::1')
                or url.username or url.password or url.path not in ('', '/') or url.query or url.fragment):
            raise ValueError('Share upstream must be a loopback HTTP origin')
        if not 0 < minutes <= 1440:
            raise ValueError('Share lifetime must be between 0 and 1440 minutes')
        self.upstream = url
        self.prefix = '/share/' + secrets.token_urlsafe(32)
        self.deadline = time.monotonic() + minutes * 60
        self.slots = threading.BoundedSemaphore(2)
        super().__init__(address, ShareHandler)


class ShareHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # Capability URLs must not enter request logs.

    def reply(self, status, value):
        body = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store, max-age=0')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Robots-Tag', 'noindex, nofollow, noarchive')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Access-Control-Allow-Origin', ORIGIN)
        self.send_header('Vary', 'Origin')
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(body)

    def do_GET(self):
        if time.monotonic() >= self.server.deadline:
            self.reply(410, dict(error='Sharing expired'))
            return
        path = urlsplit(self.path)
        prefix = self.server.prefix
        if not path.path.startswith(prefix + '/'):
            self.reply(404, dict(error='Unknown share'))
            return
        route = path.path[len(prefix):]
        if route == '/index.json' and not path.query:
            self.reply(200, dict(format='arcaea-json-share/1', readOnly=True,
                                 remainingSeconds=max(0, int(self.server.deadline-time.monotonic())),
                                 endpoints={key: prefix + '/api/a/' + key for key in sorted(ROUTES)},
                                 usage='Use charts to choose an id; predict and explain require ?id=CHART_ID. Local artifact paths in explanations are omitted.'))
            return
        if route not in {'/api/a/' + key for key in ROUTES}:
            self.reply(404, dict(error='Endpoint is not shared'))
            return
        query = parse_qs(path.query, keep_blank_values=True)
        needs_id = route.rsplit('/', 1)[-1] in ('predict', 'explain')
        if (needs_id and (set(query) != {'id'} or len(query['id']) != 1 or not query['id'][0]
                          or len(query['id'][0]) > 256)) or (not needs_id and path.query):
            self.reply(400, dict(error='Only a single chart id is accepted'))
            return
        if not self.server.slots.acquire(blocking=False):
            self.reply(503, dict(error='Share is busy; retry later'))
            return
        connection = None
        try:
            url = self.server.upstream
            connection = http.client.HTTPConnection(url.hostname, url.port, timeout=120)
            target = route + ('?id=' + quote(query['id'][0], safe='') if needs_id else '')
            connection.request('GET', target, headers={'Accept': 'application/json'})
            response = connection.getresponse()
            if response.status != 200:
                self.reply(502, dict(error='Selected JSON is unavailable from the local analyzer'))
                return
            if not response.getheader('Content-Type', '').startswith('application/json'):
                raise ValueError('Non-JSON upstream')
            body = response.read(MAX_RESPONSE + 1)
            if len(body) > MAX_RESPONSE:
                raise ValueError('Response exceeds share limit')
            value = sanitize(json.loads(body), prefix)
            self.reply(200, value)
        except (OSError, ValueError, http.client.HTTPException):
            self.reply(502, dict(error='Local analyzer unavailable or JSON exceeds share limits'))
        finally:
            if connection:
                connection.close()
            self.server.slots.release()

    do_HEAD = do_GET

    def reject_mutation(self):
        self.close_connection = True
        self.reply(405, dict(error='Sharing is read-only'))

    do_POST = do_PUT = do_DELETE = do_PATCH = do_OPTIONS = reject_mutation


def sanitize(value, prefix):
    """Remove machine locations and nonshared downloads, retain numerical evidence."""
    if isinstance(value, dict):
        return {key: sanitize(item, prefix) for key, item in value.items()
                if key not in ('affUrl', 'artifacts', 'artifactLocations', 'input', 'snapshot')
                and not key.endswith('Artifact')}
    if isinstance(value, list):
        return [sanitize(item, prefix) for item in value]
    return value


def serve(port=8797, upstream='http://127.0.0.1:8796', minutes=60):
    server = ShareServer(('127.0.0.1', port), upstream, minutes)

    def stop(signum, frame):
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGTERM, stop)
    print('Read-only sharing enabled for %s minutes. Ctrl+C stops new requests.' % minutes, flush=True)
    print('Forward ONLY http://127.0.0.1:%s through your HTTPS tunnel.' % server.server_port, flush=True)
    print('Share path (keep the random part): ' + server.prefix, flush=True)
    print('AI entry: <HTTPS tunnel origin>' + server.prefix + '/index.json', flush=True)
    try:
        server.serve_forever(poll_interval=.25)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        signal.signal(signal.SIGTERM, previous)
    return 0
