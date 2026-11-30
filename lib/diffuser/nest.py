"""Approximate nesting of flat parts onto sheets of material.

The parts are laid flat in the XY plane (as Model.unwrap returns them). Each is
reduced to its outer outline, rasterized into a grid of cells, and placed greedily,
largest first: at every allowed angle, every position where it fits on a sheet is
found at once by correlating its cells with the cells already taken, and the
candidate that scores lowest wins, then the leftmost one: by default the one whose
top edge lies lowest, with score="centroid" the one whose center of area does, like
parts settling under gravity. A part that fits on no sheet yet starts a new one.
On a roll, nest_on_roll_beam also searches for the order to place the parts in,
by a beam search instead of largest first.

    from diffuser.nest import nest, every
    placed, unplaced = nest([("vane1", flat, every(90)), ...], 1000, 700)
    for p in placed:
        Part.show(p.shape.translate(vec(p.sheet*1100)), p.name)
"""

import math, time
from dataclasses import dataclass

import numpy as np

from diffuser.util import vec, Z, O

def every(step):
    """Angles from 0 up to 360 every step degrees."""
    return [i*step for i in range(int(round(360/step)))]

@dataclass
class Placement:
    name: str
    shape: object       # the part moved onto its sheet, the sheet's corner at the origin
    sheet: int          # index of the sheet
    angle: float
    flipped: bool

def outlines(shape, deflection=0.1):
    """Outlines of a flat part, or of several placed together, as closed polygons,
    N×2 arrays of XY points: the outer wires of its faces, or with no faces (a
    flattened mesh gives just boundary wires), all its closed wires. Holes come
    along then, but filled inside their outline they change nothing."""
    if shape.Faces:
        wires = [f.OuterWire for f in shape.Faces]
    else:
        wires = [w for w in shape.Wires if w.isClosed()]
    polys = []
    for wire in wires:
        pts = np.array([(p.x, p.y) for p in wire.discretize(Deflection=deflection)])
        if np.hypot(*(pts[0] - pts[-1])) > 1e-9:
            pts = np.vstack([pts, pts[:1]])
        polys.append(pts)
    return polys

def _fill(poly, h, w, cell):
    """Cells of an h×w grid whose centers lie inside the closed polygon, by scanlines:
    each row's center line is cut by the polygon's edges, and the cells between the
    1st and 2nd crossing, the 3rd and 4th and so on are inside."""
    grid = np.zeros((h, w), bool)
    x0, y0, x1, y1 = poly[:-1, 0], poly[:-1, 1], poly[1:, 0], poly[1:, 1]
    ys = ((np.arange(h) + 0.5)*cell)[:, None]
    crosses = ((y0 <= ys) & (ys < y1)) | ((y1 <= ys) & (ys < y0))
    with np.errstate(divide="ignore", invalid="ignore"):
        xs = x0 + (ys - y0)*(x1 - x0)/(y1 - y0)
    for j in range(h):
        xc = np.sort(xs[j][crosses[j]])
        for a, b in zip(xc[0::2], xc[1::2]):
            i0 = max(int(math.ceil(a/cell - 0.5)), 0)
            i1 = min(int(math.floor(b/cell - 0.5)), w - 1)
            if i0 <= i1:
                grid[j, i0:i1 + 1] = True
    return grid

def _mark_edges(grid, poly, cell):
    """Mark every cell the polygon's edges pass through, walking them in half cells,
    so cells the part only partly covers count as taken too."""
    h, w = grid.shape
    for p, q in zip(poly[:-1], poly[1:]):
        n = max(int(math.ceil(np.hypot(*(q - p))/(cell/2))), 1)
        t = np.linspace(0, 1, n + 1)[:, None]
        ij = np.floor((p + (q - p)*t)/cell).astype(int)
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < w) & (ij[:, 1] >= 0) & (ij[:, 1] < h)
        grid[ij[ok, 1], ij[ok, 0]] = True

def _dilate(grid, g):
    """Grid grown by g cells in every direction, within a circle. The grid must have
    g empty cells all round, so np.roll wrapping around brings in nothing."""
    out = grid.copy()
    for dy in range(-g, g + 1):
        for dx in range(-g, g + 1):
            if (dx or dy) and dx*dx + dy*dy <= g*g:
                out |= np.roll(np.roll(grid, dy, 0), dx, 1)
    return out

@dataclass
class _Mask:
    angle: float
    flipped: bool
    cells: np.ndarray       # cells the part covers, with g empty cells all round
    grown: np.ndarray       # the same grown by the gap, to test against the sheet
    top: int                # row just above the part's top cells
    centroid: float         # height of the center of its cells, in rows
    shift: tuple            # what moves the turned outline's corner to the grid's origin

    def height(self, score):
        """What a placement of the part is scored by, relative to its grid's bottom row."""
        return self.top if score == "top" else self.centroid

_mask_cache = {}

def _masks(shape, angles, flip, cell, g):
    """Rasterized part at each allowed angle, also mirrored if flip. Remembered
    for the shape, so nesting the same parts again, say scored differently, skips
    this slow part."""
    key = (id(shape), tuple(angles), flip, cell, g)
    if key not in _mask_cache:
        _mask_cache[key] = (shape, _rasterize(outlines(shape), angles, flip, cell, g))
    return _mask_cache[key][1]      # the shape is kept so its id isn't reused

def _rasterize(polys, angles, flip, cell, g):
    masks = []
    for flipped in ((False, True) if flip else (False,)):
        srcs = [p*(-1, 1) for p in polys] if flipped else polys
        for angle in angles:
            a = math.radians(angle)
            rot = [p @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]) for p in srcs]
            lo = np.vstack(rot).min(axis=0)
            local = [p - lo + g*cell for p in rot]      # g empty cells all round
            w, h = (np.ceil(np.vstack(local).max(axis=0)/cell)).astype(int) + g + 1
            cells = np.zeros((h, w), bool)
            for p in local:
                cells |= _fill(p, h, w, cell)
                _mark_edges(cells, p, cell)
            rows = np.nonzero(cells)[0]
            masks.append(_Mask(angle, flipped, cells, _dilate(cells, g), rows.max() + 1,
                               rows.mean() + 0.5, tuple(g*cell - lo)))
    return masks

def _free(taken, spectrum, mask):
    """Where the mask fits among the taken cells: true at each cell offset of its
    corner, for the offsets keeping it within the grid. The overlap at every offset
    at once is a cross-correlation, through the FFT of the taken cells, spectrum;
    wrapped offsets are never used."""
    H, W = taken.shape
    h, w = mask.shape
    pad = np.zeros(taken.shape)
    pad[:h, :w] = mask
    overlap = np.fft.irfft2(spectrum*np.conj(np.fft.rfft2(pad)), s=taken.shape)
    return overlap[:H - h + 1, :W - w + 1] < 0.5

class _Sheet:
    def __init__(self, w, h):
        self.taken = np.zeros((h, w), bool)
        self._spectrum = None   # of the taken cells, until more are taken

    def best(self, mask, score):
        """Lowest then leftmost cell offset where the grown mask fits on the sheet,
        with its score, or None. At one angle the lowest offset also scores lowest,
        whatever the score."""
        S = self.taken
        if mask.grown.shape[0] > S.shape[0] or mask.grown.shape[1] > S.shape[1]:
            return None
        if self._spectrum is None:
            self._spectrum = np.fft.rfft2(S)
        free = _free(S, self._spectrum, mask.grown)
        rows = np.nonzero(free.any(axis=1))[0]
        if not len(rows):
            return None
        oy = rows[0]
        ox = int(np.argmax(free[oy]))
        return (oy + mask.height(score), ox), (oy, ox)

    def take(self, mask, oy, ox):
        h, w = mask.cells.shape
        self.taken[oy:oy + h, ox:ox + w] |= mask.cells
        self._spectrum = None

    def copy(self):
        s = _Sheet(0, 0)
        s.taken = self.taken.copy()
        return s

    def place(self, masks, score):
        """The best place among all the part's masks, as (score, (oy, ox)) and the
        mask, or None where it fits nowhere."""
        found = [(fit, m) for m in masks if (fit := self.best(m, score))]
        return min(found, key=lambda f: f[0][0]) if found else None

# what the parts are placed in order of, the most first; each from the part's masks
ORDERS = {
    # area
    "area": lambda masks: masks[0].cells.sum(),
    # longest extent, the longer side of its widest bounding box
    "length": lambda masks: max(max(m.cells.shape) for m in masks),
    # width across the sheet when turned narrowest
    "width": lambda masks: min(m.cells.shape[1] for m in masks),
    # how much of its smallest bounding box it leaves empty
    "awkward": lambda masks: 1 - masks[0].cells.sum()/min(m.cells.size for m in masks),
}

def nest(items, sheet_width, sheet_height, cell=2.0, gap=2.0, flip=False, score="top", order="area"):
    """Place flat parts on sheet_width × sheet_height sheets, as many sheets as needed.

    items: (name, shape, angles) for each part, the shape flat in the XY plane and
    angles the turns, in degrees, it may be placed at. cell is the grid's
    resolution, gap the least distance between parts, and flip allows parts to be
    placed mirrored, that is turned over, for material with no distinct faces.
    score is what decides between the places a part fits: "top", how high its top
    edge reaches, or "centroid", how high its center of area lies. order is the
    rule, one of ORDERS, the parts are placed in order of, the most first.

    Returns the placements, and the names of parts too big for an empty sheet."""
    if score not in ("top", "centroid"):
        raise ValueError(f"unknown score: {score}")
    g = max(int(math.ceil(gap/cell)), 0)
    W, H = int(sheet_width/cell), int(sheet_height/cell)
    parts = []
    for name, shape, angles, *_ in items:
        masks = _masks(shape, angles, flip, cell, g)
        parts.append((ORDERS[order](masks), name, shape, masks))
    parts.sort(key=lambda p: -p[0])     # stable: alike parts stay together

    sheets, placed, unplaced = [], [], []
    for _, name, shape, masks in parts:
        for k in range(len(sheets) + 1):
            if k == len(sheets):
                sheets.append(_Sheet(W, H))
            found = sheets[k].place(masks, score)
            if found:
                (_, (oy, ox)), m = found
                sheets[k].take(m, oy, ox)
                placed.append(Placement(name, _moved(shape, m, ox, oy, cell), k, m.angle, m.flipped))
                break
            if not sheets[k].taken.any():   # too big even for an empty sheet
                sheets.pop()
                unplaced.append(name)
                break
    return placed, unplaced

def nest_on_roll(items, roll_width, cell=2.0, gap=2.0, flip=False, score="top", order="area"):
    """Place flat parts on a roll of material roll_width wide, across X, using as
    little of its length, along Y, as the greedy placement manages; see nest.

    Returns the placements and the length of roll used."""
    placed, unplaced = nest(items, roll_width, _roll_length(items, cell, gap), cell, gap, flip,
                            score, order)
    if unplaced:
        raise ValueError(f"wider than the roll: {', '.join(unplaced)}")
    return placed, max(p.shape.BoundBox.YMax for p in placed)

def _roll_length(items, cell, gap):
    """Long enough for all the parts one after another, whichever way they're turned."""
    return sum(max(s.BoundBox.XLength, s.BoundBox.YLength) + 2*gap + 2*cell for _, s, *_ in items)


@dataclass
class _State:
    """A partial layout in the beam search."""
    sheet: object
    placed: list        # (name, shape, mask, oy, ox) of the parts placed so far
    used: dict          # how many parts of each kind are placed
    top: int            # row just above the highest placed cell
    guide: bool         # placed so far in the order the rule gives, as nest would

def nest_on_roll_beam(items, roll_width, beam=3, cell=2.0, gap=2.0, flip=False, score="top",
                      order="area", timeout=None):
    """Like nest_on_roll, but the order the parts are placed in is searched for.

    The layout is built a part at a time. At each step every partial layout kept
    is extended by each kind of part still left, placed as nest would, and each
    extension is judged by completing it: the parts still left placed in the
    order the rule order gives, as nest would, and the length that takes. The
    beam extensions completing shortest go on, and the one following the rule's
    order all along always does too. The shortest complete layout met on the way
    is the result, so it's never longer than nest_on_roll's with the same order,
    which is laid first.

    timeout: seconds after which the search stops, with the shortest layout met
    so far; None searches to the end.

    items: (name, shape, angles, kind), kind naming identical parts, which are
    interchangeable in the order; without it each part is its own kind.

    Returns the placements and the length of roll used."""
    if score not in ("top", "centroid"):
        raise ValueError(f"unknown score: {score}")
    deadline = None if timeout is None else time.monotonic() + timeout
    def out_of_time(): return deadline is not None and time.monotonic() > deadline

    g = max(int(math.ceil(gap/cell)), 0)
    W, H = int(roll_width/cell), int(_roll_length(items, cell, gap)/cell)
    kinds = {}      # kind: its parts as (name, shape, masks)
    for name, shape, angles, *kind in items:
        kinds.setdefault(kind[0] if kind else name, []).append(
            (name, shape, _masks(shape, angles, flip, cell, g)))
    # the kinds in the order the rule places them, the most first
    ranked = sorted(kinds, key=lambda k: -ORDERS[order](kinds[k][0][2]))

    def extend(st, kind):
        """The partial layout with the next part of kind placed, or None."""
        name, shape, masks = kinds[kind][st.used[kind]]
        found = st.sheet.place(masks, score)
        if not found:
            return None
        (_, (oy, ox)), m = found
        sheet = st.sheet.copy()
        sheet.take(m, oy, ox)
        nxt = next(k for k in ranked if st.used[k] < len(kinds[k]))
        return _State(sheet, st.placed + [(name, shape, m, oy, ox)],
                      {**st.used, kind: st.used[kind] + 1}, max(st.top, oy + m.top),
                      st.guide and kind == nxt)

    best = [math.inf, None]     # shortest complete layout met: its top row and placements

    def complete(st, timed=True):
        """Top row of the partial layout completed in the rule's order; gives up,
        with inf, once it's no shorter than the best met, or out of time."""
        while len(st.placed) < len(items):
            if st.top >= best[0] or (timed and out_of_time()):
                return math.inf
            st = extend(st, next(k for k in ranked if st.used[k] < len(kinds[k])))
            if st is None:
                return math.inf
        if st.top < best[0]:
            best[:] = st.top, st.placed
        return st.top

    start = _State(_Sheet(W, H), [], {k: 0 for k in kinds}, 0, True)
    complete(start, timed=False)     # the rule's own layout, whatever the time
    if best[1] is None:
        left = [p[0] for ps in kinds.values() for p in ps]
        raise ValueError(f"wider than the roll: one of {', '.join(left)}")

    states = [start]
    for _ in range(len(items)):
        if out_of_time():
            break
        grown = []      # (completed top, own top, state)
        for st in states:
            for kind in kinds:
                if out_of_time():
                    break
                if st.used[kind] < len(kinds[kind]) and (new := extend(st, kind)):
                    grown.append((complete(new), new.top, new))
        grown.sort(key=lambda c: c[:2])

        states, kept = [], {}
        for _, _, st in grown:
            layout = hash(st.sheet.taken.tobytes())
            if layout in kept:      # reached by placing the same parts in another order
                kept[layout].guide |= st.guide
            elif len(states) < beam or st.guide:
                kept[layout] = st
                states.append(st)
        if not states:
            break

    placed = [Placement(name, _moved(shape, m, ox, oy, cell), 0, m.angle, m.flipped)
              for name, shape, m, oy, ox in best[1]]
    return placed, max(p.shape.BoundBox.YMax for p in placed)

def _moved(shape, mask, ox, oy, cell):
    """The part moved to where its mask was placed on the sheet."""
    s = shape.copy()
    if mask.flipped:
        s = s.mirror(O, vec(1))
    s.rotate(O, Z, mask.angle)
    sx, sy = mask.shift
    return s.translate(vec(ox*cell + sx, oy*cell + sy, -s.BoundBox.ZMin))
