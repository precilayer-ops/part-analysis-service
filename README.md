# feature-recognition

Our own CNC feature recognizer for STEP files, built on Open CASCADE (OCP).
It replaces the licensed Quaoar SDK image used by `8xp_ndcs_quaoar_app` and
writes the same JSON structure that app reads
(`parts[].bodies[].summary / features / semanticCodes / dfm`).

## Run

```powershell
py -3.11 -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python -m featrec input.stp output.json -image -gltf -gltfWithColors
.venv\Scripts\python -m pytest -q tests
```

The DFM thickness and clearance use a small C ray caster
(`featrec/raycast.c`), which the Docker image compiles. Without it (as on
Windows with no C compiler) bodies get no `dfm` block and its tests are
skipped. To build it locally with gcc (Windows: `featrec\_raycast.dll`):

```powershell
gcc -O3 -shared -fPIC -o featrec/_raycast.so featrec/raycast.c -lm
```

Options are those of the SDK's `asiCncExe` (unknown ones are ignored).
Next to `output.json` they write, named as the SDK names them:

| Option | File |
|---|---|
| `-image` | `output.png`: 600x600 isometric gray snapshot |
| `-gltf` | `output_<part id>_<body>.glb` (one primitive per face) and `..._dfm.glb` (empty: DFM does not run) |
| `-gltfWithColors` | `output_<part id>_<body>_colored.glb`, faces colored by feature |

## Service (what `8xp_ndcs_quaoar_app` calls)

Worker processes load OCCT once (~3 s) and stay up, so a request costs only
its processing time. One worker handles one file at a time.

```powershell
docker build -t featrec:0.1.0 .
docker run -d --name featrec --restart unless-stopped -p 8080:8080 -e WORKERS=2 featrec:0.1.0
```

| Setting | Default | |
|---|---|---|
| `WORKERS` | CPU count | parallel files; each idle worker uses ~110 MB |
| `JOB_TIMEOUT` | 300 | seconds; a timed-out worker is killed and replaced |
| `PORT` | 8080 | |

Memory: a worker needs about 300 MB for typical parts (median upload 32 KB;
99% are under 1.3 MB). Very large files need about 30x their size while
OCCT translates the STEP file: the 75 MB part 085DAP1326 (24k faces) peaks
at 2.1 GB. Give the container `WORKERS` x that for the largest files you
expect, or those workers are killed (the request gets a 500 and the worker
is replaced).

- `POST /process?name=<name>&ext=stp|step`, body = the STEP file →
  `200 {"processingTime": s, "files": {"<name>.json": base64, ...}}` with the
  files the SDK writes for `-image -gltf -gltfWithColors`. Errors: 400 bad
  name/extension, 413 over 512 MB, 422 file could not be processed, 504 timeout.
- `GET /health` → 200 (the server listens only once every worker is warm).

The app sets `FEATREC_URL` (e.g. `http://127.0.0.1:8080`) instead of
`SDK_IMAGE_NAME`, and `QUEUE_CONCURRENCY` to `WORKERS`.

Measured on 40 random parts (median 34 KB), container with 2 CPUs:
0.34 s median per file (p90 1.1 s), 3 files/s with 2 workers; the licensed
image logs 8.3 s median of processing per file plus its start-up per run.

## Compare with the licensed Quaoar image

1. Put STEP file names (one per line) in `<out dir>\list.txt` and copy
   `tools\run_reference.sh` there.
2. Run the image (the command is in the script header). It writes
   `<out dir>\<name>\<name>.json` plus png/glb, with the app's exact flags.
3. `.venv\Scripts\python tools\compare.py <out dir> "D:\Testing 3D Files"`

Features are matched by exact face-id sets: our face ids use the same
numbering as the SDK (1-based, `TopExp::MapShapes` order).

## Status vs the `cnc-2025.2` image

"Tuned" = 40 random parts the rules were developed on; "unseen" = 40 other
random parts checked afterwards (both from `D:\Testing 3D Files`).

| Output field | Tuned | Unseen |
|---|---|---|
| file, units, part id/name | yes | yes |
| `summary` counts, edge length, face area | 43/43 | 40/40 |
| `summary` volume / bbox (worst axis) | 43/43 / 41/43 | 39/40 / 39/40 |
| body `type` (`CNC_MILLING` / `CNC_LATHE` / `CNC_LATHE_MILLING`) | 43/43 | 40/40 |
| `features.holes` (same faces / same dimensions) | 326, 319 of 329 | 141, 140 of 142 |
| `turnDiameters` / `turnTapers` / `turnContours` | 27/27, 17/17 (+3), 1/1 | 35/35, 23/23, 10/10 |
| `turnFaces` | 37/37 | 41/41 (+2) |
| lathe `bores` (faces, maxDiameter, length) | 10/11, 9 same values | 5/7, 5 same values |
| `maximumTurnedState` (maxDiameter, length) | 11/11 | 11/11 |
| `features.filletChains` | 55/59 (+4) | 4/4 (+12) |
| `features.chamferChains` (same faces) | 179 of 244 (+65) | 96 of 97 (+19) |
| milling: bodies with same area total as the app computes it (pockets / free flat / side / end / shoulders) | 30, 39, 42, 39, 42 of 43 | 28, 36, 37, 39, 37 of 40 |
| `prismaticMilling` pockets with exact face sets | 87/131 (+79 extra) | 51/69 (+25) |

Milling: faces joined by concave edges form pockets; a step of two planes
is a shoulder when the tool reaches both faces, end milling when only the
floor is reachable (rays cast along each face normal). Remaining gaps:
through-profiles joined by convex edges, small outer rounds at notch ends,
and `milledFaces3Axes` (not read by the app) is not produced.

Output files on the tuned set: snapshots overlap the reference silhouette
by 99.7% (median) with 98% of part pixels within 3 gray levels; GLB meshes
have the same vertex count (median ratio 1.00); 90% of faces get the same
color in the colored GLB (the rest follow feature differences).

DFM (`dfm.thicknessAnalysis` / `clearanceAnalysis`): the body's GLB mesh is
sampled about every 1/100 of its bounding-box diagonal; from each sample a
ray goes inward (thickness) and outward (clearance). On the 81 reference
parts, within 2% or 0.05 mm of the image: max thickness 78, min thickness
58, thickness area below 0.5 mm 64, min clearance 76, max clearance 64,
clearance area below 1 mm 77. The image meshes with its own (licensed)
faceter, so values on thin or tightly curved spots differ. It adds about
0.07 s per part (median; 3 s on the largest). The accessibility keys are not
written (the app reads them as 0, as the image reports on these parts).

Written but empty: `nvFeatures` (on turned bodies, as the SDK does; its
segments/steps/bores/grooves are not built) and `unrecognized` (the SDK's rule
for it is internal; empty matches it on 74 of 81 reference parts).

Todo: `dfm` edge accessibility; `semanticCodes.warnings`;
lathe `shafts`; `nvFeatures` contents and `_turning.glb` (the SDK's turning
profile for lathe bodies); bore `threads`; `maximumTurnedState` volume/contour;
`milledFaces3Axes`.
