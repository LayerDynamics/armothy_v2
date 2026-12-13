**Historical machined holder study.** OH3 uses two commercial CLA021-LCP mounts. Exclude this one-piece carrier from the active assembly.


# Overhead OV9281 stereo carrier

**Machined design candidate, engineering hold.** [Open the one-piece carrier](OV9281_stereo_carrier.step). It takes two independently focused M12 lenses on a single machined datum. The two bare sensors solder to the PCB. No flex, plug, separate camera bracket or printed part is needed in this design. The file contains only the carrier. Lenses, locking hardware, gaskets, shoulder screws, backer and PCB are separate assembly items pending selection and fit checks.

## Placement in the overhead assembly

All coordinates are in mm. Place the origin at PCB (136, 92.3), Z at the front mounting surface. Local X points right, local Y toward H1 and H2 and Z outward toward the scene. Do not mirror. The STEP already has the required orientation. The outer envelope is 70.4 × 18.8 × 9.6 and its modeled volume is 2,391.38 mm³ before thread cutting.

| Feature | Carrier X, Y | PCB X, Y |
|---|---|---|
| Left optical center | −21, 0 | 115, 92.3 |
| Right optical center | +21, 0 | 157, 92.3 |
| Left locating foot, round | −31.7, 7.3 | 104.3, 85 |
| Right locating foot, X slot | +31.7, 7.3 | 167.7, 85 |

The nominal OV09281-H64A package centers for A1 at the upper left in top view are (114.7525, 92.264) and (156.7525, 92.264). This accounts for the imaging array offset from the package center. Reverse the offset if the PCB rotates the IC 180°. [OMNIVISION OV9281](https://www.ovt.com/products/ov9281/) and [preliminary specification v1.1, May 2016](https://w2.electrodragon.com/Chip-dat/OmniVision-dat/OV9281-dat/OV9281-DataSheet.pdf) table 9-1 and figure 10-1 support the sensor selection, maximum 5.267 × 4.493 × 0.800 body envelope and nominal array offset. The preliminary drawing still needs a supplier release check.

Keep components outside a 5.0 radius from both optical centers except the sensors, and outside both 3.5 radius feet. Limit other parts under the web to 3.0 high for a nominal 0.4 gap. The carrier has a 0.35 gap beneath the two light wells. Reserve an opaque, compliant, electrically insulating annulus between radii 4.05 and 5.0 if needed. Verify compression and shading on the assembled board. Maintain copper, mask and insulation clearances to conductive metal feet, including the board reverse and backing surface. The rear backing plate must bear directly below each clamp footprint. No load should transfer through sensor glass.

## Machining and registration

Proposed fabrication targets below require shop approval. Machine the locators and both bores in one setup from a stress-relieved aluminum blank. Deburr, clean and use a matte dark finish suitable for optics. Inspect dimensions after finishing.

- Datum A uses the two coplanar PCB-facing feet. Target ≤0.02 coplanarity. Datum B is the Ø4.24 round hole at H1. Datum C is the 4.24 × 4.84 longitudinal slot at H2. Use a matched pair of nominal Ø4.20 locating shoulders with M4 threaded ends through the existing Ø4.30 PCB holes. The slot permits expansion along the baseline. Specify shoulder grip against the measured stack, with the thread transition off the PCB bearing surface and sufficient clamp travel. Verify source and tolerance of the shoulders and finished holes before machining. Ordinary clearance screws cannot guarantee optical centering.
- Specify **2 × M12 × 0.5 internal right-hand**, finished gauge fit to the actual S-mount lens. [S-mount reference](https://commonlands.com/blogs/technical/lens-mount-guide-m12-vs-cmount-vs-csmount). STEP represents a smooth Ø11.50 pilot. Thread mill from the top chamfer down to the Ø12.20 relief. The full pilot land runs from Z 4.60 to 9.10. The Ø8.10 clear aperture below ends at Z 3.80. Target 42.000 ±0.025 center separation and each axis perpendicular to A within 0.05°. Check using precision threaded mandrels with the actual seating preload. These are proposed manufacturing targets, with no supplier qualification.
- The 0.02 nominal radial play at the round locator plus 0.05 radial play at the PCB already permits 0.07 relative movement before hole registration, pitch, finish and package tolerances. Use active optical alignment while tightening in a fixture. The one-piece carrier constrains the relative barrel axes. It cannot ensure coincident sensor and lens axes by itself.

## Lens and installation gates

The M12 thread sets no universal focal distance. Use the installed overhead height and required common workspace to choose focal length, focus, distortion, sensor coverage, chief-ray-angle compatibility and IR filtering. The original hand target of 200 mm does not define the overhead lens. Check rear glass, rear barrel, filter and thread start dimensions from the exact lens drawing. Under the example assumption that full thread extends to the mechanical rear face, the 0.30 clearance and 3.0 engagement design targets imply a rear face from Z 4.10 through 6.10. Across the preliminary 0.190–0.340 image-plane height range this corresponds to a common mechanical rear-face distance of 3.91–5.76 from the active array. Recalculate with actual mounted height, lens drawing and focus travel. Optical BFL alone cannot establish mechanical fit.

1. After reflow, inspect the sensor glass and verify measured positions. Dry-fit the insulating seals, carrier and shoulders on a supported board. Check tilt, rear clearance and flatness while clamped. No tightening torque has been qualified.
2. Align both lens barrels to an optical target, focus separately, and lock after verifying both fields and focus with the proposed filter stack. Verify no contact under thermal cycling and vibration. Characterize edge shading and stray light.
3. Record serialized intrinsics, distortion, relative pose and baseline after locking. Repeat the calibration and depth check after thermal cycling and representative motion. Use measured parameters in reconstruction. Nominal barrel spacing alone cannot qualify stereo operation.

## Reproduction

Run `build.py /path/to/external/output` in FreeCAD 26.3 Python with its lib directory on PYTHONPATH. The script builds the solid, exports and reopens it, verifies axes, optical-body gaps, fastener and bore clearance envelopes, then replaces the adjacent STEP. Run `python3 -B corners.py` for the proposed tolerance and focus sensitivity cases. The geometric checks do not qualify the lens, actual optical axis, final populated PCB, shop process or mounting accuracy.
