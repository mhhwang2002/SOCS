"""Build the static browser viewer from a completed SOCS RMFS execution."""

import argparse
import gzip
import json
from pathlib import Path
from shutil import copy2

from .server import LIVE_LAYOUT, PUBLIC, layout_payload, simulate


def export(output, robots, orders, *, layout_name='original'):
    output.mkdir(parents=True, exist_ok=True)
    pending = output / 'replay.partial'
    result = None
    try:
        with gzip.open(pending, 'wt', encoding='utf-8', compresslevel=5) as stream:
            def record(kind, **data):
                nonlocal result
                if kind == 'error':
                    raise RuntimeError(data['message'])
                if kind == 'progress':
                    return
                if kind == 'result':
                    result = data
                    data = {key: value for key, value in data.items() if key != 'wall'}
                stream.write(json.dumps(dict(kind=kind, **data), separators=(',', ':')) + '\n')

            simulate(robots, orders, True, record, layout_name=layout_name)
        if result is None:
            raise RuntimeError('No complete simulation result was recorded.')
        pending.replace(output / 'replay.ndjson.gz')
    finally:
        pending.unlink(missing_ok=True)

    for name in ('app.js', 'style.css'):
        copy2(PUBLIC / name, output / name)
    html = (PUBLIC / 'index.html').read_text(encoding='utf-8')
    html = (html.replace('<body>', '<body data-replay="./replay.ndjson.gz">')
            .replace('href="/style.css"', 'href="./style.css"')
            .replace('src="/app.js"', 'src="./app.js"'))
    (output / 'index.html').write_text(html, encoding='utf-8')
    (output / 'layout.json').write_text(json.dumps(layout_payload(layout_name), separators=(',', ':')), encoding='utf-8')
    (output / 'scenario.json').write_text(json.dumps(dict(robots=robots, orders=orders, seed=0, layout=layout_name,
        rollingPassage='allow', crossingStops='allow')), encoding='utf-8')
    print(f"Replay: {result['returned']} orders, {result['time']:.2f} simulation s, {result['energy_wh']:.2f} Wh", flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--robots', type=int, default=30)
    parser.add_argument('--orders', type=int, default=100)
    parser.add_argument('--layout', choices=('original', LIVE_LAYOUT), default='original')
    args = parser.parse_args()
    export(args.output, args.robots, args.orders, layout_name=args.layout)
