import typing
from dataclasses import dataclass, field


class BibData(typing.NamedTuple):
    face: typing.Any
    bib: typing.Any
    snap_holes: typing.Any

class Cone(typing.NamedTuple):
    """A cone made by revolving a line about its axis through its apex, tip."""
    shape: typing.Any
    tip: typing.Any
    axis: typing.Any

@dataclass
class StitchParams:
    """Tabs joining two parts along a seam, see diffuser.stitch."""
    numTabs: int = 3
    tabIndent: float = 20
    shift: float = 8
    tabHeight: float = 10
    margin: float = 10      # the seam's other side moved this far from it

@dataclass(frozen=True)
class Flash:
    """A flash on the camera: the top of its head above the camera's base, and the
    head's height."""
    topHeight: float
    headHeight: float

GODOX = Flash(topHeight=195, headHeight=33)
MEIKE = Flash(topHeight=155, headHeight=36)

@dataclass
class Params:
    """Data-only class to hold diffuser parameters."""
    diffuserConeAngle: float = 32
    diffuserConeTipShift: float = 290

    flash: Flash = GODOX
    lensCenterHeight: float = 46.5  # above the camera's base
    lensDia: float = 70.5
    lensLength: float = 86.9      # from its mount to its front, M.Zuiko 12-40mm at 12 mm

    # the lens's view, the frustum the diffuser must stay out of, see diffuser.frustum;
    # best measured: what the camera sees at two distances in front of the lens's
    # front, ((distance, width, height), (distance, width, height)), focused at
    # infinity; else from the chip and the focal length, its tip at viewTipBehindFront
    viewMeasured: tuple = None
    sensorWidth: float = 17.3     # the camera's chip, Micro Four Thirds
    sensorHeight: float = 13.0
    lensFocal: float = 12.25      # the widest lens it's for, M.Zuiko 12-40mm f/2.8 at its short end, really 12.25 mm; the view after distortion correction
    viewTipBehindFront: float = 22.49 # the lens's entrance pupil, the view's tip, behind its front, at y = 0
    viewTipShift: float = 0       # mm, the view moved forward by hand, for trying
    viewMarginAngle: float = 1.5  # degrees, the view's sides turned outward, for framing tolerance
    viewMarginOffset: float = 2   # mm, and moved outward, for an uncertain tip
    viewRounding: float = 1       # degrees, the view's rectangle rounded outward for cutting the diffuser; deepens the side cuts, the edge's smoothed anyway
    flashHeadWidth: float = 64
    flashHeadDepth: float = 40    # its bottom edge, front to back
    flashHeadSpaceLeft: float = 3     # the cover's back edge out from the head's sides
    flashHeadSpaceUp: float = 8
    coverBackShape: str = "ellipse"   # the cover's back edge around the head: "ellipse", short sides and an arc over it, or "spline", the original
    coverBackSide: float = 20         # its straight sides, up from the head's bottom
    coverBackTopSpace: float = 15     # the arc's top above the head's top
    thickness: float = 0.7        # sheet thickness
    coverFrontMargin: float = 8
    coverFoldWidth: float = 14
    mountOffset: float = 5        # mount plane and cover folds in from the back plate
    coverFoldHoleInset: float = 12    # the cover folds' snapper holes in from the folds' ends
    cornerMarkDia: float = 1      # small holes marking the cover folds' corners
    coverMountHoleBack: float = 20    # the cover's mount hole behind the flash point
    coverMountHoleUp: float = 12      # and above it

    backPlateAtAxis: float = -10  # where the back plate crosses the lens's axis, in front of the lens's front; negative: behind it
    backPlateTopBehindFlash: float = 20  # its top, under the flash head, this far behind the head's front bottom edge
    backPlateSideExtension: float = 8 # the back plate's sides on past the cover's corners
    backPlateDrop: float = 15     # and then down

    diffuserBottomOverhang: float = 45  # the diffuser's bottom corners out past the lens's edge
    diffuserBottomDrop: float = 0.2     # and below the lens center, as a fraction of lensDia
    diffuserFloorTilt: float = 0        # degrees, the floor through those corners rising toward the front; what the diffuser's cut by below
    diffuserReach: float = None         # y the diffuser's top ends at, a plane across the front; None: where its top line reaches frontHeight
    diffuserEdgeBend: float = 30        # mm along the cone's lines the front edge may bend over 10° around it; a notch becomes a dip as wide as its depth needs
    diffuserEdgeSmoothing: float = 3    # degrees around the cone the bent edge is then smoothed over
    sideCurve: str = "conic"            # the diffuser's side curve: "conic", or "spline", the original, with its dent
    sideCurveRho: float = 0.5           # the conic's fullness: < 0.5 an ellipse, gentler, 0.5 a parabola, > 0.5 a hyperbola, fuller
    sideCurveTopLean: float = 0         # degrees from vertical it arrives at the top front in, leaning forward

    snapHoleDia: float = 1

    backPlateTabWidth: float = 25
    backPlateTabStart: float = 59
    tabCutWidth: float = 2.5
    slotEndLength: float = 8      # the back plate's slots' ends curving away, along the slot
    slotEndRadius: float = 5      # and the radius they curve by
    coverSplitGap: float = 3      # the cover's cut past the end of the middle front tab
    reliefHoleDia: float = 0.6    # round holes against tearing, between the front tabs

    # tabs
    frontTabDepth: float = 16
    frontTabLayout: str = "regular"   # the front tabs along the front edge: "regular", evenly spread, or "original"
    frontTabCount: int = 5            # regular: how many
    frontTabWidth: float = 20         # each one's length along the edge
    backPlateTabDepth: float = 20
    innerTabDepth: float = 15

    coverConnectedByTabs: bool = False

    # flaps holding the flash head, with slots for a strap
    flashFlapDepth: float = 35
    flashFlapInset: float = 4     # in from the head's bottom and top
    strapWidth: float = 20
    strapThickness: float = 2
    strapMargin: float = 5

    # calculated fields
    flashHeadHeight: float = field(init=False)
    topHeight: float = field(init=False)
    frontHeight: float = field(init=False)
    flashBehindLens: float = field(init=False)  # the flash head's front behind the lens's front

    coverStitch: StitchParams = field(default_factory=StitchParams)
    backPlateStitch: StitchParams = field(default_factory=StitchParams)

    withBib: bool = False         # the bib, left out for now
    bibBackShape: str = "plate"   # the new bib, a separate piece: its back edge "plate", in the back plate's plane, on from the cover's side lines, or "xz"
    bibBackRho: float = 0.5       # plate: its halves' fullness, as sideCurveRho
    bibSideRise: float = 60       # plate: its back edge on up the cover's side lines, along the back plate, above the diffuser's corners: where it's joined, its sides
    bibBackY: float = 0           # xz: its back edge in the XZ plane at this y, by default the lens's front
    bibBackDrop: float = 18       # its lowest point, under the lens, this far below its ends
    bibDepth: float = 150         # its rulings on past its back edge to its front edge, from the apex where the diffuser's front edge points at its corners
    bibAngle: float = 30          # degrees its middle ruling, its section in the YZ plane, falls below the Y axis toward the front
    bibConeAngle: float = 25
    bibConeTipShift: float = 60
    bibReach: float = 121         # how far forward the bib's outline reaches, from its back edge's middle
    bibSpread: float = 50         # and how far out past its back corners
    bibFlapWidth: float = 18      # shoulder flaps of the bib's mount, along its edge
    bibFlapHeight: float = 18     # and in from it
    bibFlapHoleInset: float = 10  # their snapper holes in from the edge
    bibSnapFirst: float = 10      # the bib's wings' snaps on the cover, up its side edge from the diffuser's bottom corner
    bibSnapSpacing: float = 22    # the second one this much further up
    bibSnapInset: float = 10      # both this far in from the edge, where the cover's fold lies behind it

    # bib2, a cone from an arc round the lens on the back plate, tabbed into it
    bib2PlateMargin: float = 20   # its back edge's ends this far out from the back plate's inner side, its lens opening, at the lens's radius: room round the tabs and slits
    bib2ArcTop: float = 0         # and this high above its axis, heading straight down
    bib2ArcDepth: float = 28      # its bottom this far below them; less than the lens's radius, it cuts into the lens
    bib2Angle: float = 30         # degrees its middle falls
    bib2Spread: float = 25        # degrees its sides open outward, seen from above
    bib2Depth: float = 180        # its rulings past its back edge
    bib2LensClearance: float = 5  # the lens cut out of it this much wider round

    # bib3, a sheet bent by two closed darts: a flat band, falling, with a cone at each end
    bib3Below: float = 12         # its back dart's apex this far under the lens
    bib3ApexFront: float = 5      # and this far in front of the back plate
    bib3Angle: float = 30         # degrees its band falls toward the front
    bib3Length: float = 130       # from the back dart's apex to the front one's
    bib3BackSweep: float = 115    # degrees its back cone sweeps to each side of straight back
    bib3BackLift: float = 12      # degrees it rises in its middle, round the lens, from the band, which rises 30° backward itself
    bib3FrontSweep: float = 115   # the front cone's the same, of straight ahead
    bib3FrontLift: float = 25     # its lip
    bib3HalfWidth: float = 70     # its sides, vertical planes, this far out beside the back apex
    bib3Spread: float = 20        # degrees they open toward the front
    bib3FrontReach: float = 40    # its front, a plane square to the band, this far past the front apex
    bib3LensClearance: float = 5  # the lens cut out of it this much wider round

    # bib4, ruled between the bib's back edge and a front edge going on from a cover ruling
    bib4RulingFromPlate: float = 120  # the cover ruling, chosen by how far its front end, on the diffuser's front edge, is in front of the back plate; the end ruling lies on it
    bib4RulingAt: float = 0.2     # or, that None, where it meets the diffuser's front edge, as a fraction of its length from the left
    bib4Angle: float = 30         # degrees the line from its back edge's bottom to its front edge's falls below the Y axis: its depth
    bib4Rho: float = 0.4          # its front edge's halves' fullness; under 0.5 elliptic arcs
    bib4LensClearance: float = 5  # the lens cut out of it this much wider round

    # the bib limiter, a closed curve in the YZ plane to cut bib4 by
    bibLimiterMargin: float = 5   # below its bottom line, behind its back, above its top
    bibLimiterFollow: float = 0.5 # it follows the bottom line this much of the way to its nose, in y
    bibLimiterReach: float = 0.75 # its nose, the front's middle, at this much of the diffuser's depth along Y, from the lens's front
    bibRoundHalfWidth: float = 80 # its front, seen from above, half an ellipse this wide each side
    bibRoundDepth: float = 60     # and coming this far back at its sides
    bibHandleWidth: float = 25    # above its nose only a strip this wide along the back plate stays, the handle
    bibHandleDrop: float = 0.6    # its front line, parallel to the back plate, down this much of the way from the top to the nose's height: the dip's depth
    bibLimiterTop: float = 20     # its top, this high above the lens's axis, crossing bib4's back edge where it rises higher
    bib2TabAt: tuple = (0.15, 0.85)   # its tabs into the back plate, as fractions along its back edge
    bib2TabLength: float = 10     # along it
    bib2TabDepth: float = 8       # through the plate
    skipMiddleTab: bool = False

    def __post_init__(self):
        # the flash head's back lies straight above the lens's mount, at -lensLength
        self.flashBehindLens = self.lensLength - self.flashHeadDepth
        self.flashHeadHeight = self.flash.headHeight
        self.topHeight = self.flash.topHeight - self.lensCenterHeight

        # top is flat: the diffuser's top front as high as the cover's back edge's top
        self.frontHeight = self.topHeight + (self.coverBackTopSpace if self.coverBackShape == "ellipse"
                                             else self.flashHeadSpaceUp)
