# Fixes of upstream flow5 bugs in the Axis fork

These fixes are always on: they change results of existing analyses compared with upstream flow5. They are bug
fixes, not optional physics, so there is no setting to get the old behaviour back. Each is logged in
`docs/upstream_issues.md` for reporting upstream.

## U1: virtual twist of the second and later wings (2026-12-10)

**Affects:** T6 viscous polars with the viscous loop on (virtual twist; T6 is the only analysis type that runs it), when the 2D lookup is alpha-driven
(*viscous from Cl* off), on planes with more than one wing (wing + elevator, fin). Also affects decambering
(`decamber=1`) and the stall diagnostics (`diag=1`) on those wings.

**Bug:** in the viscous drag loop over the wings (`PlaneTask`, `flow5-lib/analysis3d/planetask.cpp`), the plane station
counter was never advanced per wing. The lookups of the elevator and fin read the virtual twist of the main wing's first
stations instead of their own.

**Fix:** the counter is advanced by the wing's number of stations after each wing, as in the other loops of `PlaneTask`.

**Effect:** the profile drag and viscous moments of the second and later wings change. Polars of single-wing planes,
Cl-driven lookups and polars without the viscous loop are unchanged.

## U2: zero-lift angle of a foil polar (2026-12-10)

**Affects:** everything that uses `Polar::getZeroLiftAngle`. This is the alpha-driven viscous lookup
(alpha_eff = alpha_0 + Cl/(2 pi) - virtual twist), the stall angles of a foil polar, and the span distribution
alpha_0 of the strips.

**Bug:** the function returned the first point with Cl >= 0 counted from the lowest alpha, extrapolated with the next
point. XFoil polars can contain a spurious branch with Cl > 0 in the negative stall region. In the EvisMk2 NACA 4412
polars at Re 160k to 500k, Cl jumps from -0.48 at -17.5 deg to above zero between -13.5 and -9.5 deg, then back to
-0.27 at -8.5 deg. The function then returned -13.5 deg instead of about -4 deg. The function has not changed since
it was imported from XFLR5; it is the polar data that triggers the bug.

**Fix:** the zero-lift angle is the upward crossing (Cl < 0, then Cl >= 0, alpha increasing) nearest to alpha = 0,
interpolated between the two points that bracket it. A polar without such a crossing still gives 0.

**Effect:** for clean polars the value changes only by the difference between interpolation and extrapolation (very small
in the linear range). For polars with a spurious branch it changes from the stall-region crossing to the attached one.
The spurious points stay in the polar: the fix doesn't edit user data. Recompute such polars, or delete the points in the
GUI, because the Cl-driven lookups and graphs still see them.
