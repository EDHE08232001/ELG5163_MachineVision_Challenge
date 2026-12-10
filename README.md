# ELG 5163 Machine Vision Challenge: parts inspection

This is a MATLAB function, `obj_inspect(image, descriptorFilename)`, that looks at one photo of coloured plastic parts on a dark belt and writes a `.dat` file. The file lists how many parts are fully visible, and for each one its shape label (I, L, Q, S or T), the position of its origin in cm and its angle in degrees, all measured from the white X/Y lines drawn on the surface.

The whole solution is in [`src/obj_inspect.m`](src/obj_inspect.m). It only needs the Image Processing Toolbox.

```matlab
image = imread('im01.png');
obj_descriptor = obj_inspect(image, 'im01.dat');
```

## How I approached it

The camera is not calibrated, so the first job is to turn pixels into centimetres. The scene gives us two things to work with. The four yellow/white scale markers sit at known positions (±50 cm in X, ±25 cm in Y), and the white reference lines cross at the origin. I use the markers to fit a homography, which maps any pixel to the table plane in cm. That one transform handles scale, perspective and a slight rotation of the whole frame. The white lines are then found in the mapped image: I vote over angle and offset to find each stripe, then refine it with a least-squares line fit. Where they cross is (0,0), and the X stripe gives the 0° direction.

Parts are then found by colour. I work in HSV and use the chroma (saturation times value) to separate coloured surfaces from the grey belt and shadows. A hysteresis step keeps the dim edges of a part only when they touch a clearly coloured pixel. Each hue window (red, green, yellow) gives one mask, and closing, hole filling and opening tidy each mask into one blob per part. Anything touching the image border is dropped, since the brief only asks for fully visible parts.

Every part is hollow, so each 1.5 cm square shows up as a hole. When two parts of the same colour touch and form one big blob, I use those holes. I look for groups of four that sit on a 1.5 cm grid and form a shape allowed for that colour, and I pick the split that cuts through the thickest walls. This is an exhaustive search, but the blobs are small, so it is fast enough.

For orientation I skip the outline and use the image gradients inside the part. Every edge of these shapes lies along one of two perpendicular directions, so I take a four-fold circular mean of the edge directions, mapped into the reference frame. That gives the grid angle modulo 90°. If the gradients are too weak to trust, I fall back to the minimum-area rectangle.

With the grid angle known, each blob is matched against the five templates (in all four rotations) on a cell-occupancy grid. The cost combines cell mismatch, a size mismatch and a penalty when the template colour doesn't match the blob colour. The best match gives the label and the rotation. The origin is the centre of the part's bounding box, shifted to the template's origin corner from Fig. 3 of the brief. Using the centre makes the origin less sensitive to the mask being a little too big or too small. For shapes with symmetry (I, S, Q) I keep the equivalent angle with the smallest absolute value, as the brief asks.

Parts are about 1 cm tall, so their tops appear slightly magnified away from the image centre. I correct for this with a small first-order shrink about the centre. The factor comes from measuring the sample images, not from a camera model.

## Repository layout

```
src/obj_inspect.m          the solution (the file to submit)
scripts/                   helpers: run every image, draw overlays
tests/                     regression tests on the sample images
outputs/dat/               the .dat descriptor for each sample image
outputs/all_descriptors.txt  all 12 descriptors in one file (report appendix)
outputs/figures/           overlays and intermediate masks (for the report)
```

The sample images are not in this repository. To run the helpers, put them in `data/images/`, which is ignored by git.

## Running it

Run everything from the repository root.

```matlab
addpath src
image = imread('im01.png');
obj_descriptor = obj_inspect(image, 'im01.dat')
```

To process every sample image into `outputs/dat/`:

```matlab
addpath scripts
run_all
```

To regenerate the figures in `outputs/figures/`:

```matlab
addpath scripts
visualize_results({'im01'}, [], true)
```

To run the tests:

```matlab
addpath tests
test_obj_inspect
```

The helpers also run in GNU Octave with the `image` package. The file `tests/octave_compat/writecell.m` is only needed there, because Octave does not have `writecell`.

## Results

All 12 sample images give the expected number of parts and labels, 64 parts in total. I checked these by eye, since there is no annotated ground truth. Against the reference pose printed in the brief for `im01`, the largest position error is 0.4 cm and the angles are within 0.8°. The designed layout of `im07` (parts placed on the axes) is matched to within 0.3 cm and 2.1°. `im09`, `im10` and `im11` show the same scene with the camera moved, and their poses agree within 0.1 cm and 1°.

## Limitations

- The parallax correction assumes the image centre is the principal point and that all parts have the same height. The residual error is probably around 0.2–0.3 cm at the image edges.
- The colour thresholds were tuned on these images. Different lighting or new colours would need the hue windows retuned.
- Touching parts are only split when their hollow cells are visible. Overlapping parts or hidden cells get one label.
- A part flipped over (an L seen as a J, for example) would still get the closest label, with a wrong angle.
- Marker detection assumes the four markers are the brightest round blobs nearest the corners.
- The code was developed and tested in GNU Octave 8. It should run unchanged in MATLAB R2019a or newer, but that still needs a check.
