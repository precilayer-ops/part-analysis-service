# part-analysis-service

Our service for analysing parts from their CAD files, built on Open CASCADE
(OCP). Today it recognizes CNC features and checks DFM in STEP and IGES files (the
`featrec` package) and serves them to the frontend (the `service` package).
It replaces the licensed Quaoar SDK image used by `8xp_ndcs_quaoar_app` and
writes the same JSON structure that app reads
(`parts[].bodies[].summary / features / semanticCodes / dfm`).
As the SDK does, an assembly gives one part per distinct component (in its
own frame; `numOccurrences` counts its uses, and the snapshot shows every use
in place), so the app sees more than one part and flags the file as an
assembly. The SDK lists the parts of a file (components, or solids side by
side) in an order of its own (1, 2, 3, 4, 5 come out as 2, 3, 1, 4, 5),
which we do not reproduce: ours follow the file.
As the SDK does, a file is read as STEP or else IGES whatever its extension
(the admin Cost Calculator accepts IGES). An IGES file gives one part
`0:1:1:1` named `SOLID`, with no unit string (`unitScaleFactor` 1), its loose
surfaces sewn into a solid. Geometry, volume and face areas come out as from
STEP, but IGES stores cylinders and cones as general surfaces of revolution,
so holes and turned diameters are not recognized: the SDK has the same gap,
and the unrecognized faces send such parts for review.
A file with no solid body (only surfaces or edges, or an empty part, as
085DAP1232, 1351 and 1352 are) fails like an unreadable file, with
`details` "ValueError: The file contains no solid body (nothing to machine)":
the SDK gives it a part with no bodies, which the app would price from zero
volume without review.

## Run

```powershell
py -3.11 -m venv .venv
.venv\Scripts\pip install -r requirements-dev.txt
.venv\Scripts\python -m featrec input.stp output.json -image -gltf -gltfWithColors
.venv\Scripts\python -m pytest -q tests   # MongoDB tests use MONGO_TEST_URL (default mongodb://127.0.0.1:27018)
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
| `-gltf` | `output_<part id>_<body>.glb` (one primitive per face) and `..._dfm.glb` (thickness and clearance issues in red) |
| `-gltfWithColors` | `output_<part id>_<body>_colored.glb`, faces colored by feature |

## Service (replaces `8xp_ndcs_quaoar_app`)

`python -m service.app` answers the old app's API exactly (same requests,
answers, S3 keys and MongoDB records; see `docs/ARCHITECTURE.md`), so the
frontend needs no change. One container per deployment, with the same
env file the old app's pm2 process used, which the service reads itself
(`ENV_FILE`; Docker's `--env-file` would keep the quotes those files put
around values):

```bash
docker build -t featrec:0.4.0 .   # the tag is service.VERSION
docker run -d --name featrec-dev-ndcs --restart unless-stopped --network host -e PORT=3003 \
  -e ENV_FILE=/run/featrec.env -v /etc/featrec/dev-ndcs.env:/run/featrec.env:ro \
  -e SLOTS_DIR=/slots -v /var/lib/featrec/slots:/slots featrec:0.4.0
```

Besides the old app's records it saves what else the JSON holds of the part in
four tables of its own (`service/details.py`): `feature_pockets_tables`,
`feature_fillets_tables`, `feature_chamfers_tables` and
`part_analysis_details_tables` (one row: the JSON's link, unrecognized faces,
blocked edges, thinnest wall and smallest gap). Like the old app's tables they
cover the first body of the first part, and rows link to the staging document
by `stagingPartsDataId`. A part is answered even when they cannot be saved.

Deployments do this through `deploy/deploy.sh`, from the CI workflow: see
[docs/DEPLOY.md](docs/DEPLOY.md). `tools/sidebyside/` runs the old app (with
the SDK image) and the service side by side on one machine and compares
their answers, records and files (see its `compose.yml`).

- `POST /api/v1/process` (multipart `file`, max 250 MB) and
  `GET /api/v1/check-status/<jobId>`: as the old app. A status check waits
  up to `STATUS_WAIT` seconds for the job to finish, so the frontend usually
  gets the result on its first check.
- `GET /hello` as the old app; `GET /health` → 200 when MongoDB answers.
- Jobs live in MongoDB (`file_processing_jobs`, kept 90 days); Redis is not
  used. A job interrupted by a restart is run again once, then failed.
- A file that cannot be processed (unreadable, over the time or memory limit,
  a crash, a storage error) fails its job (status `failed`), and the web page
  says "Failed to analyze file"; the reason is in the answer's
  `result.details` and the job's `error`. The old app completed every job, and
  for one that completes with an error the page shows a blank part.

| Setting | Default | |
|---|---|---|
| `DB_URL`, `AWS_REGION`, `AWS_S3_QUOTATION_FILES_BUCKET_NAME`, `AWS_S3_QUAOAR_BUCKET_NAME` | required | as the old app; `ENV_FILE` may name a file to read them from |
| `PORT` | 3000 | |
| `WORKERS` | 1 | files this container processes at once |
| `MIN_WORKERS` | 0 | CAD worker processes kept loaded (~110 MB each) |
| `IDLE_SECONDS` | 600 | an idle worker above `MIN_WORKERS` exits after this |
| `RECYCLE_AFTER` | 200 | a worker is replaced after this many files |
| `JOB_TIMEOUT` | 300 | seconds; the worker is killed and the file fails |
| `WORKER_MEMORY_MB` | 3000 | a worker above this is killed and the file fails |
| `HOST_SLOTS` | 0 (off) | files at once across all containers sharing `SLOTS_DIR` |
| `LARGE_FILE_MB` | 30 | a larger file takes every slot |
| `STATUS_WAIT` | 20 | seconds a status check waits |

A worker loads OCCT once (~3 s) and then costs only each file's processing
time. Memory: about 300 MB for typical parts (median upload 32 KB; 99% are
under 1.3 MB); very large files need about 30x their size while OCCT reads
them (the 75 MB part 085DAP1326 peaks at 2.1 GB), hence the slots. That
part also takes about 5 minutes (24,524 faces), above the default
`JOB_TIMEOUT`: raise it where such files are expected. On a host, each
container also has hard memory, CPU and process limits, so a file can fail
but the host stays up ([docs/DEPLOY.md](docs/DEPLOY.md), "Keeping the host up").

Openings cost more than faces: a cooling plate with 1,374 holes (3,779 faces,
9 MB) took 21 minutes and 1.4 GB until its hole axes were compared at once,
its edges were looked up instead of searched for, and planes with more than
300 openings were meshed in tiles (no reference part has more than 136, so
none is meshed differently). It now takes 2 to 3 minutes and under 500 MB on one CPU.

Measured on 40 random parts (median 34 KB), 2 CPUs: 0.34 s median of
processing per file (p90 1.1 s); the licensed image logs 8.3 s median plus
its start-up per run.

## Check a change against the reference parts

Before every push, check that the change leaves the MongoDB records of the
reference parts as they were (they hold what the app prices from):

    tools/check_reference.sh "D:/Testing 3D Files" D:/8xParts_NDCS_Files/Projects/featrec-reference

It builds the service image from this checkout, runs each part in
`<ref dir>/list.txt` through it and compares the records (staging and the
five feature tables, without ids, times and paths) with
`<ref dir>/baseline.json`. It lists what changed, most serious first: the
app's auto-price decision (processed, nothing unrecognized, one part, holes
from 2 mm), then the price inputs (`type`, `no_of_features`, the volumes,
`faceAreas`, the bounding box, the lathe sizes), then any other stored
field, and exits 1 if anything changed. A change that should move results
is accepted with `--accept`, which writes the new baseline: say in the
commit what moved and why. The 420 parts take about 8 minutes on 2 CPUs
(085DAP1365, 7 minutes alone, is left out). The parts and the baseline are
customer data and stay off the repository.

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
| all 121 parts: `maximumTurnedState` volume, contour length and centre / the same for lathe bores | 22/27 / 18-19 of 22 | |
| `features.filletChains` | 55/59 (+4) | 4/4 (+12) |
| `features.chamferChains` (same faces) | 197 of 244 (+30) | 97 of 97 (+3) |
| chamfer count / `no_of_features` as the app stores them | 37/41 / 40/41 | 37/40 / 36/40 |
| milling: bodies with same area total as the app computes it (pockets / free flat / side / end / shoulders) | 38, 42, 43, 40, 43 of 43 | 31, 38, 37, 38, 39 of 40 |
| `prismaticMilling` pockets with exact face sets | 128/131 (+3 extra) | 61/69 (+13) |
| pocket count as the app stores it (feeds `no_of_features`) | 43/43 | 37/40 |
| `nvFeatures`, all 81 parts: groove count as the app stores it / bodies with a `_turning.glb` | 77/81 / 22 of 22 | |
| `nvFeatures` on the 22 lathe bodies: same cells and positions / total cell volume within 1% | 11/22 / 17/22 | |

Lathe bodies: a body is turned when its outer turned faces go all the way
round and reach at least 0.565 of its radius, however thin it is. On the
parts checked the image turns bodies from 0.60 up and mills those to 0.53;
the exceptions are 1018 (a slotted ring) and 1380, which it mills. A rim
broken into pieces of under 60 degrees is a toothed wheel, and milled.

Chamfers: a plane or partial cone whose two longest sides meet their
neighbours at sharp convex angles, or a plane bevelling a square corner
unevenly (say 80 and 10 degrees) along two parallel edges. In a run of faces
all at chamfer angles (a chamfered outline, an octagon) only the narrow ones
are chamfers: taken narrowest first, a face one chamfer bevels is not a
chamfer itself (corner patches where chamfers meet bevel nothing). Checked
afterwards on 40 new random parts: chamfer count 34/40 (28 with the earlier
rule), `no_of_features` 33/40 (27), body type 40/40. Also from the image's
outputs: a narrow bevel between bevels it runs smoothly into is sized by its
other two sides; a plane stepping down between two parallel planes at one
chamfer angle (a ramp, met by no smooth edge) is a chamfer, and the plane at
its foot is end milled; an even convex bevel shorter than 1.5 times its width
is a free flat only; a bevel cone round a bore whose rim slots cut up (more
than four neighbours) is reported as nothing; a chamfer bevelling unevenly
in a chain is no free flat. The 45-degree bevel of a square inside corner,
and the small corner where three chamfers end, are chamfers without a size
(235, 236). Chamfers are listed as the image lists them:
touching ones together, each group by its lowest face id (46 of 46 bodies).
Left: drafted walls (10 and 80 degrees) the image takes as chamfers on 1020
and as pocket walls on 1103 and 1110, with nothing to tell them apart, and
slot walls on 1156 listed as unsized chamfers.

Milling: faces joined by concave edges form pockets; a step of two planes
is a shoulder when the tool reaches both faces and neither has another
concave edge (else it is a pocket), end milling when only the floor is
reachable (rays cast along each face normal). A cut through the part is
machined along its through direction, plus a floor's normal only when the
floor has walls on both sides (a channel, not an open step). Pocket axes
are always principal (the image has no tilted one in 232): a tilted floor is
end milled instead, and so is any face left in no configuration. A floor in
a through cut counts when the cut's walls stand on it. A profile cut takes
in the chamfer strips, 45-degree flats too short for chamfers (beside a flat
or a round wall: 348, 769) and outer rounds along its rim; pockets that run into
each other smoothly are one; nearly flat edges (under 3 degrees) grow a
pocket as smooth ones do. A shoulder side may be several coplanar planes,
sized along its inner edge; a step faced by turning (its floor square to the
turning axis) is not end milled. `unrecognized` lists the faces in no
feature (`milledFaces3Axes` and `nvFeatures` not counted, turned faces
excluded), as the image does on every milling body.

Free flats: planes with no concave edge outside pockets, holes and turning.
Two exceptions follow the image: a chamfer round an opening in a plane (a
pocket's rim) is not one, and neither is a plane no tool reaches along its
normal (the facing walls of a narrow slit's mouth): such a plane joins the
pocket next to it, with the chamfers on its rim. Every free flat in the
image's outputs is reachable. On the 81 reference parts this removed the
extra free flats of 383 and 812 and 30 of 32 on 229 (`no_of_features` 65/81
to 67/81); the rest come from chamfers (229, 949, 1156).

Pocket grouping, also read from the image's outputs: a concave edge of about
45 degrees (30 to 60) does not join a pocket, since walls meet floors and
each other square, but two planes whose square inside corner a bevel cuts
off are one pocket (235, 236); a bevel cut off that way (planes and cones at 45 degrees
round a slot's edge) is no pocket, and its flat sides are end milled. A lone
piece of a bore that a slot or slit runs into joins the pockets it meets
whose faces run along the bore's axis (the bore and the slot are one cut);
a bore half that took a slit's blocked wall stays apart, as in a clamp with
a relief slot. A cut open at one end only is machined from that end. On the
81 reference parts pockets with exact face sets went from 166 to 180 of 200;
229 and 1156 now have the image's pocket count (11 and 46, all 46 exact on
1156). On the 40 check parts nothing changed but two shoulder lists, which
now match the image (45-degree steps are no shoulders).

Lathe bores: outward-facing turned faces that meet nothing but bore walls
(a dovetail groove inside a bore) count with the bore (513). An end face
with a milled outline (a hexagon's) that meets a bore only at its rim is a
free flat, not a bore face (366, 683, 1350).

Tapered holes: cones going all the way round are a hole even with no
cylinder (997, 1309), and cones that touch are one countersink, given by the
widest (2,457 of the image's 2,462 holes with their cones grouped this way).

Flares: a drafted wall turning out at least 5 degrees where a cut opens
(rails at 10 and 80 degrees, a concave edge to the cut) is an unsized
chamfer outside the pocket, or a wall of the pocket when a round at the
cut's floor runs into it; a flare met inside only by chamfers is end milled
(1020, 1103, and 11 test parts built and run through the image). Facets: a
strip turning less than 3 degrees at both rails is part of a faceted curve,
not a chamfer (none of 449 such strips is a chamfer in the image; 140, 512).
Rounds at a pocket's rim, smooth all round and along one of its axes, are
cut with the pocket (242, 1411, 1395). Planes meeting nearly flat (under 3
degrees, the facets of a faceted wall) always join one pocket (140's eight
100-facet cuts). A pocket that would be one arc wall with no floor (a half
hole through the side) is side milling (985, 1153, 554, and a test part run
through the image). Outer rounds are never pocket faces when they lie across
every axis the pocket is cut along (a groove floor rounding off into the
part's end, 127: 36 of 36 such rounds are fillets in the image), nor when
they are corner blends (tori: 49 of 52 are fillets in the image); without
them, pockets they joined fall apart. A bar's round end (half a turn or more
between two planes) is a fillet as well as side milling (all 13 in the image).

`unrecognized` decides whether the app prices a part or sends it for review
(any face listed means review). A pocket with a freeform face still counts,
but its faces are listed too: such pockets are beyond 2.5-axis recognition,
and the image gives up on them (1235). So is a side-milled wall no tool can
come along from any direction, such as a channel buried in the part: the image
lists all 31 such walls seen (1377, 1380 and a cooling plate). Of the 419 reference parts, 373 get
the same review decision as from the image's output; on 19 the image lists
faces we recognize (mostly single planes in plain pockets, and 474's 120-face
pocket) and on 27 we list faces it recognizes.

On 299 parts the rules were never tuned on (300 random parts, two timed out
in the image), `no_of_features` matches on 213 (71%) and the pocket count on
250 (one assembly of 1000+ pockets left out); on the 121 tuned parts on 114
and 117.

Where pockets still differ, the image builds one pocket per group of floors:
a wall can belong to two pockets (1258). Ours is one pocket per connected
group of faces, except that a recess with walls all round stays apart when it
only runs smoothly into the pocket above it (1378). The image is also not
consistent on faceted walls: it recognizes 140's, but leaves 474's and a
faceted test part unrecognized.

Figures for the earlier rules, all 121 parts against the commit before them:
`no_of_features` 101 to 113, pockets with exact face sets 205 to 216 of 232.
The 7 left now: 1156 (slot walls as chamfers), 1211 (one floor end milled), 335
(one outline across convex edges), 433 (sculpted freeform pockets on a lathe
body), 842 (a bore in both a hole and a pocket), 277 (a
tilted face the image keeps free; 55 like it are pocket walls) and 53 (a
groove the image joins to one of two identical pockets).

`milledFaces3Axes` (not read by the app): every plane, cylinder and cone
face outside holes, with its 3-axis milling axes, whether the tool reaches
it along each (rays from points on the face) and whether it is machined
along it. On the 121 reference parts: same face sets on 119; area, type,
curvature and edge length on 2092 of 2092 faces; axis directions on 2091;
accessible flags 8697 of 9497 and machinable flags 8754 of 9497; clearance
on 1806 of 2092 faces. Its point lists follow our own mesh, so their
lengths differ from the image's on curved faces.

Output files on the tuned set: snapshots overlap the reference silhouette
by 99.7% (median) with 98% of part pixels within 3 gray levels; GLB meshes
have the same vertex count (median ratio 1.00); 90% of faces get the same
color in the colored GLB (the rest follow feature differences).

DFM (`dfm.thicknessAnalysis` / `clearanceAnalysis`): the body's GLB mesh is
cut into pieces about 1/100 of its bounding-box diagonal across, with one
sample in each; from each sample a ray goes inward (thickness) and outward
(clearance). On the 121 reference parts, within 2% or 0.05 mm of the image:
max thickness 114, min thickness 87, thickness area below 0.5 mm 98, min
clearance 116, max clearance 100, clearance area below 1 mm 117. The image
meshes with its own (licensed) faceter, so values on thin or tightly curved
spots differ. It adds about 0.07 s per part (median; 3 s on the largest).
The pieces below 0.5 mm thickness or 1 mm clearance are the `_dfm.glb`'s
"Thickness issues" and "Clearance issues", drawn red, as the image draws
them (same nodes; the area drawn is the area reported).

The minimum thickness is often a sharp edge or corner, not a wall: of 30 parts
below 0.5 mm, 18 had no such wall between faces apart. So our JSON adds
`dfm.thinnestWall` and `dfm.smallestGap` (`value` and the two `faceIds`), the
shortest distances between faces that share no vertex, left out when there are
none. The image has neither; its values and the warnings stay as they are.

Accessibility (`dfm` face, edge and vertex keys, warnings 2201, 2202 and
2203, and the `_dfm.glb`'s "Face issues", "Edge issues" and "Vertex issues"):

- a concave edge is inaccessible when its faces close in past square (an
  undercut, counted once), or when at some spot on it no tool comes straight
  in, square onto either face or along the round hole it goes around (counted
  once for each of its two faces, as the image counts it). On 645 parts: the
  same edges as the image on 630, and all 49 parts it flags. Only we flag 1365
  (96 edges the image leaves out, unexplained), 1400 and one lathe part we
  take for a milled one;
- a face is inaccessible when no straight tool sees it along any of the part's
  axes, from more than an eighth of 16 spots on it (this needs the compiled
  ray caster). Of the 8 of those parts the image flags, 6 are found. The
  misses: 1367 (modelled threads the image does not know for threads) and 1403
  (19 faces in the open, unexplained). Only we flag five parts, each with a
  sliver no tool gets into (819, 820, 951, 1205, 1238). In a bore's groove the
  image flags the walls, the floor or all; we flag all;
- a corner is impossible when every edge at it is concave.

Turned faces and modelled threads (freeform faces that meet in a concave
spiral) need no mill, so they are left out of the face and edge checks.

`semanticCodes.warnings`: the image warns of a thickness issue (2204) when
some area is thinner than 0.5 mm and of a clearance issue (2205) when some is
closer than 1 mm (exact on its own DFM values for all 81 parts); we apply the
same rule to our DFM values. Same warnings on 117 of 121 parts. Misses:
1045 and 1046 (we find 16 mm² at 0.12 mm where the image's minimum is
1.03 mm), 1130 (a wall at the 0.5 mm limit itself: the image warns, we
measure 0.513 mm) and 513 (thin and tight areas under 0.1 mm² that our
sampling misses).
Impossible corners (2201), inaccessible faces (2202) and edges (2203): see
Accessibility above.

Turning profile (`nvFeatures` and `_turning.glb`, on turned bodies): the
body is cut by a half-plane through the axis; the cut that crosses no milled
face is used, else the one with the most material. Every cut crosses a
modelled thread and takes long on one, so a part with threads is cut once,
where the fewest other milled faces are in the way. Where milled faces only detour from one line (a hole
across the axis, a hole in a wall) the line is continued past them, and a
cavity on the axis that reaches neither end is filled (as the SDK leaves
both out). The removed material (stock cylinder
minus the section) is split by lines of constant radius from the section's
corners into cells: steps (touching an end), bores (touching the axis) and
grooves. Segments are typed by their face (plane, cylinder, cone, torus).
The GLB draws the section and its cells in the real section plane. The
image cuts a tessellated model, so its radii and lengths are off by up to
1% on some parts (for example 8.438 for an 8.5 mm radius), it fits arcs to
straight cones and it splits some cells; our values are the exact ones.
Segment numbering differs from the image's. The misses: the three small
bodies of 1275 (axis direction and grooves on 2-3 mm milled pins), 433
(dense part), 334 (the image reports no outer steps).

`extras.latheObstructions` (turned bodies): each cylinder or cone about the
turning axis that a face that is not turned meets smoothly or in a concave
corner (a milled feature cutting into it), with the length along the axis
of the edges where they meet. As the image on all 123 reference bodies (one,
433, has any: 9 faces, lengths exact).
