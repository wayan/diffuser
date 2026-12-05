from dataclasses import dataclass


@dataclass
class BaffleParams:
    """A laser-cut graded flash baffle's parameters, see diffuser.baffle; in mm and
    degrees."""
    winW: float = 60.0          # the flash window's width
    winH: float = 30.0          # and height
    dist: float = 25.0          # the baffle's distance from the flash window
    coreAngle: float = 20.0     # half-angle of the direct beam's core the baffle must cover
    n: float = 4.0              # the outline's superellipse exponent: 2 an ellipse, big a rectangle
    pitch: float = 3.0          # the holes' hex grid pitch
    web: float = 1.0            # the least material between holes, about 1.5-2 times the sheet's thickness: 0.6 mm polypropylene
    minHole: float = 1.0        # the smallest hole the laser should cut: in polypropylene smaller ones melt shut
    f0: float = 0.15            # the open fraction in the middle
    gamma: float = 2.0          # the open fraction's profile exponent, over 1 a denser middle plateau
    toothPitch: float = 5.0     # the sunburst teeth's spacing along the edge
    toothDepth: float = 6.0     # and depth, 0 a plain edge
    offsetX: float = 0.0        # the density's middle, the beam's axis, shifted in x
    offsetY: float = 0.0        # and in y
    hexHoles: bool = False      # hexagonal holes: an even web, a higher open fraction at most
    margin: float = 2.0         # the drawing's margin round the baffle
