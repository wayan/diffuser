from dataclasses import dataclass


@dataclass
class Params:
    """Data-only class to hold three vane trap parameters."""
    width: float = 330            # diameter over the vanes' outer edges
    straightHeight: float = 280   # vane outer edge from the funnel rim up to the top edge
    innerWidth: float = 65        # funnel's lower opening
    thickness: float = 0.7        # sheet thickness
    slotClearance: float = 0.0    # extra slot width so the parts slide together
    triangleSide: float = 30      # side of the central triangle the vanes' planes enclose
    vaneInnerGap: float = 0       # extra gap between a vane's inner end and the face of the vane it meets
    vaneCornerRadius: float = 5   # how far each edge is cut back at the vanes' rounded corners
    joinTabCount: int = 2         # tabs on a vane's inner edge, through slits in the vane it butts against
    joinTabWidth: float = 60      # along the edge
    joinTabHeight: float = 15     # out from the vane's inner edge, through the vane it butts against
    joinTabCutLength: float = 8   # cuts along the vane's edge into both ends of each tab
    joinSlitCurveOffset: float = 3    # the slit's ends bend this far to the vane's outer side
    joinSlitEndClearance: float = 0.5 # and reach this far past the tab's ends
    reliefHoleDia: float = 1.5    # round holes at the closed ends of the cuts, slits and slots, against tearing
    joinTabCornerCutTip: float = 16  # tip corners: how far the rounding starts back along the tip; along the sides it takes all of joinTabHeight
    funnelAngle: float = 50       # from the vertical
    funnelOverlap: float = 20     # neighboring funnel segments overlap by a strip this wide along the seam
    funnelCornerRadius: float = 4     # rounding of the funnel segments' corners
    funnelTongueRimDist: float = 28   # tongue joining the segments: its middle up the slope from the inner rim
    funnelTongueWidth: float = 25     # along the slope, as wide as the top tabs
    funnelTongueLength: float = 15    # out past the segment's edge; a dart like the top tabs
    funnelTongueCutSheets: float = 1.5    # its stem, out from the segment's edge, in sheet thicknesses; the slit for it ends there
    funnelTongueCutLength: float = 6  # cuts into both sides of the tongue at its base, along the slope: its stem
    funnelSlitCurveOffset: float = 3  # the slit's ends, past the stem, bend this far away from that edge
    funnelSlitEndClearance: float = 0.5   # and reach this far past the tongue's sides
    funnelTabLength: float = 40   # along the funnel, also the funnel slot length
    funnelTabInset: float = 20    # along the vane in from its outer edge to where the tab starts
    topOverlap: float = 7         # top disc past the vanes' outer edges
    topCenterDia: float = 136    # central disc of the top, lying on the pie slices' inner edges
    topDiscOverlap: float = 12    # a strip this wide
    topVaneOverlap: float = 8     # each pie slice lies on two vanes, its sides this far past their planes
    topSliceCornerRadius: float = 4   # rounding of the pie slices' corners
    topSliceTabGap: float = 3     # tab through the central disc: its outer end in from the pie slices' inner edge
    topCenterTabLength: float = 25   # along the vane, toward the center
    hangHoleDia: float = 4        # hole in that tab, for the cord hanging the trap
    hangHoleGap: float = 3        # its bottom edge above the tab's base cuts, centered along the tab
    topTabWidth: float = 25
    topTabHeight: float = 15      # top tabs, outer and central alike
    topTabInset: float = 10       # outer tabs: their outer end in from the vanes' outer edge
    topTabCornerCutSide: float = 10 # top tabs' corners cut back this far down the sides, and half the width along the top: a dart
    topTabCutLength: float = 6    # cuts at the top tabs' base, outer and central tab alike, into both their ends
    topTabCutSheets: int = 2      # their height at the outer tabs, in sheet thicknesses: two pie slices
    topCenterTabCutSheets: int = 1    # and at the central ones: the disc
    topSlitCurveOffset: float = 3     # the hooking slits' ends in the top parts bend this far away from the axis
    topSlitEndClearance: float = 0.5  # and reach this far past the tab's ends
