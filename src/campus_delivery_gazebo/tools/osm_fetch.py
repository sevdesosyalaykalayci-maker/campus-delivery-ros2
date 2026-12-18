#!/usr/bin/env python3
"""
Download the OpenStreetMap data of the campus area once (Overpass API).

The bounding box comes from ``data/campus_frame.yaml`` (``osm_bbox``).  The answer is saved
as is to ``data/osm/south_campus.osm.json``; it carries the ODbL notice and the OSM data
timestamp.  The other tools only read that file, so the world can be rebuilt offline.

    python3 tools/osm_fetch.py [--force]

Data (c) OpenStreetMap contributors, ODbL 1.0 (https://www.openstreetmap.org/copyright).
"""
import argparse
import json
import os
import sys
import urllib.parse
import urllib.request

from campus_geo import load_frame_config, OSM_FILE

SERVERS = ('https://overpass-api.de/api/interpreter',
           'https://overpass.kumi.systems/api/interpreter')

FEATURES = ('way["building"]', 'way["highway"]', 'way["area:highway"]', 'way["barrier"]',
            'way["leisure"]', 'way["landuse"]', 'way["natural"]', 'way["amenity"]',
            'way["man_made"]', 'node["natural"]', 'node["amenity"]', 'node["barrier"]',
            'node["highway"]', 'node["leisure"]', 'node["man_made"]')


def build_query(bbox):
    bb = ','.join(f'{v:.6f}' for v in bbox)
    body = '\n'.join(f'  {f}({bb});' for f in FEATURES)
    return f'[out:json][timeout:120];\n(\n{body}\n);\nout body geom;\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--force', action='store_true', help='download again even if the file exists')
    ap.add_argument('--out', default=OSM_FILE)
    args = ap.parse_args()
    if os.path.exists(args.out) and not args.force:
        print(f'{args.out} exists (use --force to download again)')
        return 0
    query = build_query(load_frame_config()['osm_bbox'])
    for url in SERVERS:
        req = urllib.request.Request(url, data=urllib.parse.urlencode({'data': query}).encode(),
                                     headers={'User-Agent': 'campus-delivery-ros2-osm-fetch/1.0'})
        try:
            with urllib.request.urlopen(req, timeout=180) as r:
                data = r.read()
            osm = json.loads(data)
        except Exception as ex:  # noqa: BLE001  (network errors, error pages that are not JSON)
            print(f'{url}: {ex}', file=sys.stderr)
            continue
        os.makedirs(os.path.dirname(args.out), exist_ok=True)
        with open(args.out, 'w', encoding='utf-8') as f:
            json.dump(osm, f, ensure_ascii=False, separators=(',', ':'))
            f.write('\n')
        print(f'{args.out}: {len(osm["elements"])} elements, OSM data of '
              f'{osm.get("osm3s", {}).get("timestamp_osm_base", "?")} from {url}')
        return 0
    print('no Overpass server answered; try again later', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
