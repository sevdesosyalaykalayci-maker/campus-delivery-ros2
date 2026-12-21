#!/usr/bin/env python3
"""
Scaled plan of the simulated South Campus area (Task 1).

    python3 tools/campus_plan.py

* docs/img/kampus_plani.jpg: the orienteering map in the campus frame (north up), OSM
  building outlines, 50 m grid, the simulated window and the origin;
* docs/kampus_binalari.csv: every OSM building in the window with all corner coordinates,
  its smallest rotated rectangle and its offset from the orienteering map;
* the generated tables in docs/KAMPUS_PLANI.md (between the `<!-- uretilen:... -->` marks).
"""
import csv
import math
import os
import re
import sys

from campus_geo import (load_frame, load_frame_config, load_osm, min_area_rect, osm_features,
                        PKG_DIR, polygon_area, polygon_centroid)
import cv2
from georef_orienteering import evaluate, pyramid
import numpy as np
from orienteering_map import building_mask, load_georef, load_map, raster_grid
from PIL import Image, ImageDraw, ImageFont

REPO = os.path.dirname(os.path.dirname(PKG_DIR))
DOCS = os.path.join(REPO, 'docs')
IMG = os.path.join(DOCS, 'img', 'kampus_plani.jpg')
CSV = os.path.join(DOCS, 'kampus_binalari.csv')
DOC = os.path.join(DOCS, 'KAMPUS_PLANI.md')
RES = 0.25          # m per pixel of the plan image
MARGIN = 20.0       # m drawn around the window
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
CREDIT = ('Zemin: Boğaziçi Üniversitesi oryantiring haritası (haritacı Büşra Nur Kulakoğlu, '
          'Aralık 2017; güncelleme Mehmet Akif Öğrenir, Mart 2026).  '
          'Kırmızı bina çizgileri: © OpenStreetMap katkıcıları (ODbL).')
ROAD_NAMES = {'service': 'service road', 'residential': 'residential road',
              'unclassified': 'unclassified road', 'footway': 'footpath',
              'pedestrian': 'pedestrian area', 'path': 'path', 'steps': 'stairs',
              'tertiary': 'tertiary road'}


def short_name(name, limit=24):
    """`Fen Edebiyat Fakültesi (Anderson Hall)` -> `Anderson Hall`; long names cut at a word."""
    m = re.search(r'\(([^)]+)\)', name)
    name = m.group(1) if m else name
    if len(name) <= limit:
        return name
    out = ''
    for word in name.split():
        if len(out) + len(word) + 1 > limit - 1:
            break
        out = f'{out} {word}'.strip()
    return out + '…'


def font(size, bold=False):
    try:
        return ImageFont.truetype(FONT_BOLD if bold else FONT, size)
    except OSError:
        return ImageFont.load_default()


def in_window(pt, win):
    return win['x_min'] <= pt[0] <= win['x_max'] and win['y_min'] <= pt[1] <= win['y_max']


def draw_plan(rgb, A, feats, buildings, win, frame_cfg):
    L, size = raster_grid(win['x_min'] - MARGIN, win['x_max'] + MARGIN,
                          win['y_min'] - MARGIN, win['y_max'] + MARGIN, RES)
    img = cv2.warpAffine(np.ascontiguousarray(rgb), (L @ A)[:2], size, flags=cv2.INTER_AREA,
                         borderValue=(255, 255, 255))
    pil = Image.fromarray(img)
    d = ImageDraw.Draw(pil, 'RGBA')

    def px(x, y):
        c, r, _ = L @ [x, y, 1.0]
        return (float(c), float(r))

    # 50 m grid with labels on the edges
    f_small, f_lab, f_title = font(13), font(14), font(18, bold=True)
    gx0 = int(math.ceil((win['x_min'] - MARGIN) / 50.0)) * 50
    gy0 = int(math.ceil((win['y_min'] - MARGIN) / 50.0)) * 50
    for gx in range(gx0, int(win['x_max'] + MARGIN) + 1, 50):
        d.line([px(gx, win['y_min'] - MARGIN), px(gx, win['y_max'] + MARGIN)],
               fill=(40, 40, 160, 90), width=1)
        d.text((px(gx, 0)[0] + 3, size[1] - 18), f'x={gx}', fill=(40, 40, 160), font=f_small)
    for gy in range(gy0, int(win['y_max'] + MARGIN) + 1, 50):
        d.line([px(win['x_min'] - MARGIN, gy), px(win['x_max'] + MARGIN, gy)],
               fill=(40, 40, 160, 90), width=1)
        d.text((3, px(0, gy)[1] + 2), f'y={gy}', fill=(40, 40, 160), font=f_small)

    for b in buildings:
        d.polygon([px(x, y) for x, y in b['poly']], outline=(220, 0, 0, 255), width=2)
    for b in buildings:
        if b['name']:
            cx, cy = polygon_centroid(b['poly'])
            x, y = px(cx, cy)
            text = short_name(b['name'])
            w = d.textlength(text, font=f_lab)
            d.text((x - w / 2, y - 8), text, fill=(0, 0, 120), font=f_lab,
                   stroke_width=3, stroke_fill=(255, 255, 255))
    for n in feats['nodes']:
        if n['name'] and n['tags'].get('amenity') in ('food_court', 'cafe', 'restaurant') \
                and in_window(n['xy'], win):
            x, y = px(*n['xy'])
            d.ellipse([x - 6, y - 6, x + 6, y + 6], fill=(255, 120, 0), outline=(0, 0, 0))
            d.text((x + 9, y - 8), n['name'], fill=(160, 60, 0), font=f_lab,
                   stroke_width=3, stroke_fill=(255, 255, 255))

    # simulated window, origin, scale bar, north arrow, title, credit
    d.rectangle([px(win['x_min'], win['y_max']), px(win['x_max'], win['y_min'])],
                outline=(0, 90, 255, 255), width=4)
    ox, oy = px(0.0, 0.0)
    d.line([ox - 12, oy, ox + 12, oy], fill=(255, 0, 0), width=3)
    d.line([ox, oy - 12, ox, oy + 12], fill=(255, 0, 0), width=3)
    d.text((ox + 6, oy + 4), '(0, 0)', fill=(200, 0, 0), font=f_lab,
           stroke_width=3, stroke_fill=(255, 255, 255))
    bx, by = px(win['x_min'] + 5, win['y_min'] + 8)
    d.rectangle([bx, by - 6, bx + 50 / RES, by], fill=(0, 0, 0))
    d.text((bx, by - 26), '50 m', fill=(0, 0, 0), font=f_lab,
           stroke_width=3, stroke_fill=(255, 255, 255))
    nx, ny = size[0] - 50, 70
    d.polygon([(nx, ny - 40), (nx - 14, ny), (nx + 14, ny)], fill=(0, 0, 0))
    d.text((nx - 6, ny + 4), 'K', fill=(0, 0, 0), font=f_title,
           stroke_width=3, stroke_fill=(255, 255, 255))
    w_m, h_m = win['x_max'] - win['x_min'], win['y_max'] - win['y_min']
    d.text((12, 10), f'Simülasyon alanı {w_m:.0f} × {h_m:.0f} m (mavi çerçeve).  '
           f'x = doğu, y = kuzey [m]; (0, 0) = Güney Meydan merkezi '
           f'({frame_cfg["origin"]["lat"]}, {frame_cfg["origin"]["lon"]})',
           fill=(0, 0, 0), font=f_lab, stroke_width=3, stroke_fill=(255, 255, 255))
    strip = Image.new('RGB', (pil.width, 30), 'white')
    ImageDraw.Draw(strip).text((10, 7), CREDIT, fill=(60, 60, 60), font=f_small)
    out = Image.new('RGB', (pil.width, pil.height + 30), 'white')
    out.paste(pil, (0, 0))
    out.paste(strip, (0, pil.height))
    os.makedirs(os.path.dirname(IMG), exist_ok=True)
    out.save(IMG, quality=88)
    return out.size


def road_summary(feats, win):
    total = {}
    for h in feats['highways']:
        for a, b in zip(h['line'], h['line'][1:]):
            if in_window(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), win):
                total[h['kind']] = total.get(h['kind'], 0.0) + math.dist(a, b)
    return sorted(total.items(), key=lambda kv: -kv[1])


def main():
    cfg = load_frame_config()
    win = cfg['window']
    frame = load_frame()
    feats = osm_features(load_osm(), frame)
    buildings = [b for b in feats['buildings'] if any(in_window(p, win) for p in b['poly'])]
    A, georef = load_georef()
    rgb = load_map()
    print('plan image', draw_plan(rgb, A, feats, buildings, win, cfg), '->', IMG)

    _, errors, missing = evaluate(pyramid(building_mask(rgb), ()), buildings, win, A)
    offset = {b['id']: e for e, b, _ in errors}
    not_on_map = {b['id'] for b in missing}

    rows = []
    for b in buildings:
        cx, cy = polygon_centroid(b['poly'])
        rx, ry, length, width, yaw = min_area_rect(b['poly'])
        area = abs(polygon_area(b['poly']))
        rows.append({
            'osm_id': b['id'], 'ad': b['name'],
            'merkez_x': round(cx, 1), 'merkez_y': round(cy, 1), 'alan_m2': round(area),
            'dikdortgen_x': round(rx, 1), 'dikdortgen_y': round(ry, 1),
            'uzunluk': round(length, 1), 'genislik': round(width, 1),
            'yon_derece': round(math.degrees(yaw), 1),
            'dikdortgen_doluluk': round(area / (length * width), 2),
            'tamamen_icinde': all(in_window(p, win) for p in b['poly']),
            'oryantiring_farki_m': (round(offset[b['id']], 1) if b['id'] in offset
                                    else ('haritada yok' if b['id'] in not_on_map else '')),
            'kose_sayisi': len(b['poly']),
            'koseler': '; '.join(f'{x:.1f} {y:.1f}' for x, y in b['poly']),
        })
    rows.sort(key=lambda r: (r['ad'] == '', -r['alan_m2']))
    with open(CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(len(rows), 'buildings ->', CSV)

    lines = ['| Building | Centre (x, y) m | Size m | Angle ° | Corners | Rectangle fit '
             '| Orienteering offset m |', '|---|---|---|---|---|---|---|']
    for r in rows:
        name = short_name(r['ad'], 40) if r['ad'] else f'OSM {r["osm_id"]}'
        if not r['tamamen_icinde']:
            name += ' (at the edge)'
        map_offset = r['oryantiring_farki_m']
        if map_offset == 'haritada yok':
            map_offset = 'not on the map'
        lines.append(f'| {name} | ({r["merkez_x"]}, {r["merkez_y"]}) | {r["uzunluk"]} × '
                     f'{r["genislik"]} | {r["yon_derece"]} | {r["kose_sayisi"]} | '
                     f'{r["dikdortgen_doluluk"]} | '
                     f'{map_offset} |')
    lines += ['', '| Road type (OSM) | Length inside the window |', '|---|---|']
    lines += [f'| {ROAD_NAMES.get(k, k)} (`{k}`) | {v:.0f} m |'
              for k, v in road_summary(feats, win)]
    fit, err = georef['fit'], georef['fit']['centroid_error_m']
    lines += ['', f'Scale {georef["map_scale"]}, map-up rotated '
              f'{georef["map_up_from_true_north_deg"]:+.1f}° from true north; overlap of the '
              f'building masks (IoU) {fit["iou"]}; for the {fit["buildings_matched"]} buildings '
              f'matched one to one, centre offset median {err["median"]} m, '
              f'90% {err["p90"]} m, max {err["max"]} m.']
    with open(DOC, encoding='utf-8') as f:
        doc = f.read()
    start, end = '<!-- uretilen:basla -->', '<!-- uretilen:bitir -->'
    if start in doc and end in doc:
        head, rest = doc.split(start, 1)
        _, tail = rest.split(end, 1)
        with open(DOC, 'w', encoding='utf-8') as f:
            f.write(head + start + '\n' + '\n'.join(lines) + '\n' + end + tail)
        print('tables ->', DOC)
    else:
        print('\n'.join(lines))
    return 0


if __name__ == '__main__':
    sys.exit(main())
