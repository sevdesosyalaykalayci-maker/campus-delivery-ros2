"""
The orienteering map of the South Campus as a raster, and its fit to the campus frame.

Source: ``data/orienteering/bogazici_guney_oryantiring.pdf`` (OpenOrienteering Mapper export,
one embedded image).  It is rendered with Ghostscript at RENDER_DPI; ``data/orienteering/
georef.yaml`` (tools/georef_orienteering.py) maps pixels of that render to campus metres.
"""
import os
import subprocess
import tempfile

from campus_geo import DATA_DIR
import numpy as np
import yaml

MAP_PDF = os.path.join(DATA_DIR, 'orienteering', 'bogazici_guney_oryantiring.pdf')
GEOREF_FILE = os.path.join(DATA_DIR, 'orienteering', 'georef.yaml')
RENDER_DPI = 300

# Buildings are one flat grey in this map (RGB 124..128).
BUILDING_GREY = (115, 135)


def load_map(path=MAP_PDF, dpi=RENDER_DPI):
    """RGB array of the map; a PDF is rendered once into the temp folder."""
    from PIL import Image
    if path.lower().endswith('.pdf'):
        png = os.path.join(tempfile.gettempdir(),
                           f'{os.path.splitext(os.path.basename(path))[0]}_{dpi}dpi.png')
        if not os.path.exists(png) or os.path.getmtime(png) < os.path.getmtime(path):
            subprocess.run(['gs', '-q', '-dSAFER', '-dBATCH', '-dNOPAUSE', '-sDEVICE=png16m',
                            f'-r{dpi}', '-o', png, path], check=True)
        path = png
    Image.MAX_IMAGE_PIXELS = None
    return np.asarray(Image.open(path).convert('RGB'))


def building_mask(rgb):
    r, g, b = (rgb[..., i].astype(np.int16) for i in range(3))
    lo, hi = BUILDING_GREY
    return ((abs(r - g) < 10) & (abs(g - b) < 10) & (r >= lo) & (r <= hi)).astype(np.uint8)


def load_georef(path=GEOREF_FILE):
    """Return the 3x3 matrix [u, v, 1] (render pixels, v down) -> [x, y, 1] campus metres."""
    with open(path, encoding='utf-8') as f:
        g = yaml.safe_load(f)
    a = np.array(g['pixel_to_campus'], dtype=float)
    return np.vstack([a, [0.0, 0.0, 1.0]]), g


def raster_grid(x_min, x_max, y_min, y_max, res):
    """
    Build a north-up raster grid over a campus rectangle.

    Returns (L, (width, height)) with L the 3x3 matrix campus metres -> raster pixels
    (column = east, row = south).
    """
    w = int(np.ceil((x_max - x_min) / res))
    h = int(np.ceil((y_max - y_min) / res))
    L = np.array([[1.0 / res, 0.0, -x_min / res],
                  [0.0, -1.0 / res, y_max / res],
                  [0.0, 0.0, 1.0]])
    return L, (w, h)
