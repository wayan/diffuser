from dataclasses import dataclass


@dataclass
class Params:
    """Data-only class to hold chaffer trap parameters."""
    diameter: float = 120         # of the cylinder
    height: float = 250           # of the cylinder, between the discs
    thickness: float = 0.7        # sheet thickness
    slotClearance: float = 0.0    # extra slit width so the tabs slide in
    discOverlap: float = 10       # the discs reach this far past the cylinder
    tabWidth: float = 40          # along the circumference; also the overlap of the side parts
    tabHeight: float = 15         # out past the cylinder's edge, through the disc
    tabCornerRadius: float = 1.5  # rounding of the tabs' outer corners
    tabHoleDia: float = 3         # hole in each tab, just past the disc
    tabHoleGap: float = 1         # between the disc and the hole's edge
    windowWidth: float = 60       # elliptical window in each side part, along the circumference
    windowHeight: float = 40
    windowFromTop: float = 60     # its center below the top of the cylinder
    drainHoleDia: float = 2       # 7 holes in the bottom disc, one in the center, six in a hexagon around it
    drainHoleSpacing: float = 30  # radius of the hexagon
    topHoleDia: float = 2         # hole in the center of the top disc
