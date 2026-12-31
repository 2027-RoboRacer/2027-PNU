#!/usr/bin/env python3
"""rosbag 자동 분석 화면을 로컬 서버로 띄운다. 사용법은 README.md 참고."""

import argparse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from urllib.parse import parse_qs, urlparse
import webbrowser

HERE = Path(__file__).resolve().parent


def find_bags(paths):
    bags = []
    for path in paths:
        if path.is_dir():
            found = [f for p in ('*.db3', '*.db3.zstd', '*.mcap') for f in sorted(path.glob(p))]
            if not found:
                raise SystemExit(f'bag 파일(.db3)이 없는 폴더입니다: {path}')
            bags += found
        elif path.is_file():
            bags.append(path)
        else:
            raise SystemExit(f'파일이나 폴더가 없습니다: {path}')
    return bags


class Handler(SimpleHTTPRequestHandler):
    bags = []

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(HERE), **kwargs)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == '/bags.json':
            info = [{'name': b.name, 'size': b.stat().st_size} for b in self.bags]
            self.reply(json.dumps(info).encode(), 'application/json')
        elif url.path == '/bag':
            # 큰 bag도 메모리에 다 올리지 않도록 화면이 요청한 구간만 보낸다.
            q = {k: int(v[0]) for k, v in parse_qs(url.query).items()}
            with self.bags[q['i']].open('rb') as f:
                f.seek(q['from'])
                self.reply(f.read(q['to'] - q['from']), 'application/octet-stream')
        else:
            super().do_GET()

    def reply(self, body, content_type):
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description='rosbag(.db3)을 브라우저에서 자동 분석합니다.')
    parser.add_argument('bag', nargs='*', type=Path,
                        help='bag 폴더 또는 .db3 파일. 생략하면 예시가 열리고 파일을 끌어다 놓을 수 있습니다.')
    parser.add_argument('--port', type=int, default=0, help='포트 번호 (기본: 빈 포트 자동 선택)')
    args = parser.parse_args()
    Handler.bags = find_bags(args.bag)

    # 이 컴퓨터에서만 접속할 수 있게 127.0.0.1에만 연다.
    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    url = f'http://127.0.0.1:{server.server_port}/'
    print(f'{url} 에서 열렸습니다. 끝내려면 Ctrl+C를 누르세요.', flush=True)
    webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
