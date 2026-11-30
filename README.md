# ELG 5163 Machine Vision Challenge 2026

**Inspecting parts with classification and pose estimation.** This is a MATLAB "black box" that takes one RGB image of coloured plastic parts on a dark surface and writes a `.dat` scene descriptor. The descriptor gives the part count and, for each part, its label (`I`, `L`, `Q`, `S`, `T`), the position of its origin in cm and its orientation in degrees. Both are measured against the white X/Y reference axes visible in the image.

The deliverable is a single self-contained file, **[`src/obj_inspect.m`](src/obj_inspect.m)**. It is the course template with the solution filled in, and it has no external dependencies beyond the Image Processing Toolbox.

```matlab
image = imread('im01.png');                      % preload the image
obj_descriptor = obj_inspect(image, 'im01.dat'); % writes im01.dat
```

---

## Repository layout

```
.
├── src/
│   └── obj_inspect.m          <- THE deliverable (submit this file)
├── data/
│   └── images/                the 12 sample images (im00.png ... im11.png)
├── outputs/                   everything the code produces, already generated
│   ├── dat/                   im00.dat ... im11.dat, one descriptor per sample image
│   ├── all_descriptors.txt    all 12 descriptors in one file (report appendix)
│   ├── figures/               annotated overlays + intermediate steps for im01
│   ├── run_log.txt            console output of run_all (counts, poses, timing)
│   └── test_log.txt           output of the regression tests
├── scripts/                   helpers for development and the report (not submitted)
│   ├── setup_paths.m          adds src/ to the path; Octave compatibility
│   ├── get_image_dir.m        location of the sample images
│   ├── run_all.m              runs obj_inspect on every sample image -> outputs/
│   └── visualize_results.m    overlays and intermediate masks -> outputs/figures
└── tests/
    ├── test_obj_inspect.m     regression tests on the 12 sample images
    └── octave_compat/
        └── writecell.m        minimal writecell() for GNU Octave only
```

---

## Generated outputs (no need to run anything)

All the results are already committed in [`outputs/`](outputs), so you can browse them on GitHub without MATLAB:

| File | What it is |
|---|---|
| [`outputs/dat/imXX.dat`](outputs/dat) | the required descriptor for each sample image |
| [`outputs/all_descriptors.txt`](outputs/all_descriptors.txt) | all 12 descriptors together, ready to paste into the report appendix |
| [`outputs/figures/imXX_overlay.png`](outputs/figures) | each image with the detections drawn on it (see the legend below) |
| `outputs/figures/im01_step_*.png` | intermediate masks for im01: (b) scale markers, (c) white axis stripes, (d) raw colour masks, (e) filled part blobs |
| [`outputs/run_log.txt`](outputs/run_log.txt) | per-image part list with poses and runtime |
| [`outputs/test_log.txt`](outputs/test_log.txt) | regression test results (all pass) |

On the overlays:

- **Cyan circles:** the scale markers.
- **Magenta lines:** the fitted axes. The white dot is the origin.
- **Coloured squares:** the fitted part cells.
- **Black dots:** the part origins.
- **Blue lines:** the part orientations.
- **Labels:** `label (X, Y, angle)`.

These outputs were produced with GNU Octave 8 and its image package. MATLAB should give the same numbers, but run it once there before submitting.

---

## Requirements

| Environment | Needs |
|---|---|
| **MATLAB** (graded target) | R2019a or newer (for `writecell`) and the Image Processing Toolbox |
| **GNU Octave** (optional, used during development) | Octave ≥ 6 and the `image` package (`pkg install -forge image`) |

From the toolbox, the solution uses only `bwlabel`, `regionprops`, `imfill`, `imclose`, `imopen`, `imerode`/`imdilate`, `imreconstruct`, `bwareaopen` and `strel`. The homography, the axis detection, the orientation estimator and the classifier are all written out in the file itself.

---

## How to run

All commands below are typed at the MATLAB (or Octave) prompt from the **repository root**.

### 1. Grading-style call on one image

```matlab
addpath src
image = imread('data/images/im01.png');
obj_descriptor = obj_inspect(image, 'im01.dat')
```

The `.dat` file is written to the current folder, or to whatever path you pass as the second argument.

### 2. All sample images

```matlab
addpath scripts
run_all                  % -> outputs/dat/*.dat and outputs/all_descriptors.txt
```

You can also run on your own folder with `run_all('path/to/pngs', 'path/to/out/dat')`.

### 3. Regression tests

```matlab
addpath tests
test_obj_inspect
```

The tests check five things:

1. **im01** matches the reference descriptor printed in the template.
2. Every sample image gives the expected part count and labels. These were checked by eye.
3. **im07** matches its designed layout: parts placed exactly on the axes.
4. **im09, im10 and im11** show the same parts with the camera moved, and must give the same poses.
5. The `.dat` file has the required format.

### 4. Figures for the report

```matlab
addpath scripts
visualize_results                      % overlays for all images
visualize_results({'im01'}, [], true)  % overlay and the masks of each intermediate step
```

The images are saved in `outputs/figures/` (legend in the "Generated outputs" section above).

### Octave

The helper scripts detect Octave themselves: they load the `image` package and add the `writecell` shim. The same commands work as-is.

```bash
octave --no-gui --eval "addpath('tests'); test_obj_inspect"
```

```bash
octave --no-gui --eval "addpath('scripts'); run_all"
```

---

## How it works (summary)

Each step is a local function in `src/obj_inspect.m`, in this order:

| # | Step | Method | Purpose |
|---|---|---|---|
| 1 | `preprocess` | uint8 → double, `rgb2hsv` | normalised colour planes |
| 2 | `detect_markers` | brightness threshold + hole filling. Keeps blobs whose area fits a range and that are round (area / π·r²max). Takes the blob closest to each image corner. Thresholds are relaxed if fewer than 4 are found. | four scale markers (TL, TR, BR, BL) |
| 3 | `fit_homography` | normalised DLT (SVD) from the four markers to their nominal positions (±50, ±25) cm | maps pixels to the metric plane. Corrects scale, perspective and in-plane rotation. |
| 4 | `detect_axes` | White pixels (bright, low saturation) are mapped to cm. Each stripe is found by voting over angle × offset (a small Hough transform), then refined with total least squares on its inliers. The origin is where the two centre lines cross. If the stripes cannot be found, the marker frame is used instead. | reference frame: origin and the 0° direction |
| – | `parallax_fix` | The parts are about 1 cm tall, so their tops look magnified about the image centre and their centre-facing side walls are visible. Blob points are shrunk by (1 + α/2) about the principal point. α ≈ 2.7 % was measured on the samples and scales with the pixels-per-cm of each image. | position bias removed (up to ≈ 0.5 cm at the image edges) |
| 5 | `segment_parts` | chroma (S·V) hysteresis: weak pixels are kept only if connected to strong ones. Hue windows give one red, one green and one yellow mask. Then closing, hole filling and opening. Blobs touching the image border are dropped, because the spec asks only for fully visible parts. | one blob per part |
| – | `split_by_cells` | used only for oversized blobs. Each hollow cell shows as a hole, and the holes are split into groups of 4 that lie on a 1.5 cm grid and form a tetromino allowed for that colour (exhaustive search). Ties go to the split whose cut runs through the thickest walls. | separates same-colour parts that touch |
| 6a | `edge_orientation` | Sobel gradients of the saturation image inside the part, mapped to the reference frame. 4-fold circular mean: arg Σ w·e^{4iφ} / 4. Falls back to a minimum-area rectangle. | grid direction θ, modulo 90° |
| 6b | `fit_part` | rotates by −θ, then builds a cell-occupancy grid for each template and each of its 4 rotations. The cost combines cell mismatch, bounding-box size mismatch and a colour-consistency penalty. | label and rotation k·90° |
| 6c | `fit_part` | angle = θ + k·90°. For symmetric shapes (I, S: 180°; Q: 90°) the equivalent angle with the smallest absolute value is kept. Origin = bounding-box centre + the rotated offset of the template's bottom-left corner. Using the centre makes the origin insensitive to the mask being slightly too big or too small. | X, Y (cm) and angle (°) |
| 7 | `build_descriptor` | sorted alphabetically by label, then by X and Y. Values rounded to 0.1. Written with `writecell`. | `.dat` file |

### Conventions

- **Axes:** X points right along the visible X stripe. Y is X rotated by +90°. Angles are counter-clockwise from +X, in (−180°, 180°].
- **Origins and 0° orientation** follow Fig. 3 of the statement. In cell units (row 1 = bottom), the templates are:
  - `I` = `[1 1 1 1]`
  - `L` = `[1 1 1; 1 0 0]`
  - `Q` = `[1 1; 1 1]`
  - `S` = `[1 1 0; 0 1 1]`
  - `T` = `[1 1 1; 0 1 0]`
- **Symmetric parts:** "minimum angular value" is read as the smallest |angle|. This gives I and S in (−90°, 90°] and Q in (−45°, 45°]. A Q rotated by exactly 45° can therefore come out as either +45° or −45°.

### Tuning

Every threshold is in `default_params()` at the top of the solution. You can override any of them without editing the file by passing a struct as an optional third argument:

```matlab
obj_inspect(image, 'out.dat', struct('posDecimals', 2, 'parallaxGain', 0))
```

The optional second output `[D, dbg] = obj_inspect(image, '')` returns every intermediate result: masks, markers, homography, axes and per-part fits. An empty filename skips writing the file.

---

## Results on the 12 sample images

The descriptors are in [`outputs/dat/`](outputs/dat). Runtime is about 1 s per image.

| Check | Result |
|---|---|
| Part counts and labels (12 images, 64 parts) | all correct |
| im01 vs. template reference | max position error 0.40 cm, angles within 0.8° |
| im07 vs. designed layout (parts on the axes) | max position error 0.27 cm, angles within 2.1° |
| im09 / im10 / im11 (same parts, rotated or moved camera) | positions agree within 0.10 cm, angles within 1.0° |
| Same-colour parts in contact (synthetic test) | separated correctly |
| Part cut by the image border (synthetic test) | ignored, as specified |

### Known limitations

These are worth discussing in the report:

- **Parallax:** the correction assumes the principal point is at the image centre and the part height is the same everywhere. What remains is estimated at about 0.2–0.3 cm.
- **Lighting:** the hue windows are tuned to the given lighting. Under very different lighting, or with new colours, `hueRed`, `hueYellow` and `hueGreen` need re-tuning.
- **Splitting touching parts** relies on the hollow cells being visible. If parts overlap or a cell is hidden, the merged blob gets a single label.
- **Mirrored parts:** a part flipped upside down (an L shown as a J, an S as a Z) would still get its colour's best-matching label, with an orientation that may be off.
- **Markers:** marker detection assumes the four markers are the brightest round blobs nearest the image corners.
