# LiDAR–Camera Fusion and Graph SLAM for a Formula Student Driverless Car

A system-design write-up of the perception and mapping pipeline I built and integrated for
Aristurtle's driverless car (ROS 2, C++). Four packages turn a spinning LiDAR, a stereo camera
and wheel/IMU odometry into a globally consistent map of track cones and a drift-corrected car
pose. This document is about the design: what each stage does, the theory behind it, and how the
stages are wired together in topics, coordinate frames and time.

![Pipeline overview](figures/pipeline_overview.png)

https://github.com/user-attachments/assets/ffa6a780-1a22-498c-a8fd-28a8f5bdb916

**▶ [Watch the live run: `media/fusion.mp4`](media/fusion.mp4)**

*Live replay of a real run. Top left: the SLAM map (blue/yellow track cones, car trajectory in
green). Right, top to bottom: the raw LiDAR sweep, the clustered cone candidates, and the camera
boxes being matched to projected LiDAR clusters. Bottom left: the rectified camera image.*

---

## 1. The problem in one paragraph

The car has to drive between blue cones on the left and yellow cones on the right, through a
start/finish gate marked by big orange cones. The LiDAR is excellent at *where* things are but
colour-blind. The camera knows *what colour* things are but is a poor range sensor. Odometry is
smooth but drifts. The pipeline therefore splits the job in four:

| Package | Input | Output | One line |
|---|---|---|---|
| **LiDAR processing** | raw point cloud, odometry twist | cone-shaped point clusters | geometry only: "a compact blob, on the ground, shaped like a cone" |
| **Camera** | ZED 2i left image | 2D bounding boxes with a colour class | semantics only: "a yellow cone is at these pixels" |
| **Fusion** | clusters + boxes | coloured 3D cone observations with uncertainty | position from LiDAR, colour from camera |
| **SLAM** | cone observations + odometry | cone map + corrected pose | a g2o pose-landmark graph with loop closure |

This is a **late (decision-level) fusion** design. Each sensor pipeline runs independently and
they meet once, in the association stage. If the camera drops out, cones still exist as
colour-unknown geometry. If the LiDAR drops out, nothing is silently invented from the camera.

---

## 2. System wiring

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 60, "rankSpacing": 110, "padding": 15, "diagramPadding": 20}}}%%
flowchart LR
    classDef sensor fill:#eeeeee,stroke:#666,color:#111
    classDef lidar fill:#2f7fd6,stroke:#1d5aa0,color:#fff
    classDef cam fill:#e8632b,stroke:#b04617,color:#fff
    classDef fus fill:#1ea97c,stroke:#157a5a,color:#fff
    classDef slam fill:#4b2fb3,stroke:#352180,color:#fff
    classDef ext fill:#333,stroke:#111,color:#fff

    OUSTER["Ouster OS1-128<br/>10 Hz sweep"]:::sensor
    ZED["ZED 2i<br/>1920x1080 @ 30 fps"]:::sensor
    EST["Estimation (EKF)<br/>/odom @ 100 Hz"]:::ext

    LP["LiDAR processing<br/>deskew · ground model · clustering · validation"]:::lidar
    CAM["Camera<br/>rectified left eye · YOLO11n (TensorRT)"]:::cam
    FUS["Fusion<br/>time match · project · Hungarian · covariance"]:::fus
    SLAM["SLAM<br/>g2o pose-landmark graph · loop closure"]:::slam
    CTRL["Planning & control"]:::ext

    OUSTER -- "/ouster/points<br/>PointCloud2, ~131k slots" --> LP
    EST -- "twist only<br/>(deskew)" --> LP
    ZED -- "USB, raw frames" --> CAM
    LP -- "ouster/clustered_pointcloud<br/>frame lidar_link, 10 Hz" --> FUS
    CAM -- "bounding_boxes<br/>pixels + colour, ~25 Hz" --> FUS
    FUS -- "fusion/center_cone_distances<br/>x y z rgb var_r var_t, lidar_link" --> SLAM
    EST -- "/odom<br/>odom → base_link" --> SLAM
    SLAM -- "map (PointCloud2)<br/>odom_map (Odometry)<br/>TF map → odom @ 20 Hz" --> CTRL
```

### 2.1 The topic contract

There is deliberately **no custom cone message**. Cone observations and the map travel as plain
`sensor_msgs/PointCloud2` with agreed field layouts, so any tool that reads point clouds can
inspect every hop. The only custom perception message is the camera's `BoundingBoxes`.

| Topic | From → To | Rate | Frame | Payload |
|---|---|---|---|---|
| `/ouster/points` | driver → LiDAR processing | 10 Hz | `os_lidar` | organized 128 × 1024/2048 sweep, one stamp per revolution |
| `/odom` | estimation → LiDAR processing, SLAM | 100 Hz | `odom` → `base_link` | pose + twist; LiDAR uses only the twist |
| `ouster/clustered_pointcloud` | LiDAR processing → fusion | 10 Hz | `lidar_link` | member points of each accepted cone, `x y z label` |
| `bounding_boxes` | camera → fusion | ~25 Hz | pixels (rectified left image) | parallel arrays `x y w h color`, colour as a float constant |
| `fusion/center_cone_distances` | fusion → SLAM | ~25 Hz | `lidar_link` | one point per cone: `x y z rgb var_r var_t` |
| `map` | SLAM → control | ~6 Hz | `map` | one point per committed landmark, `x y z rgb` |
| `odom_map` + TF `map → odom` | SLAM → control | 20 Hz | `map` | optimised pose; the drift correction |

**Colour is a float value, not a string and not packed bits.** The whole stack shares five
constants (yellow `30277140`, blue `9765071`, small orange `33473536`, big orange `29381120`,
unknown `33554430`). The camera maps YOLO class indices to them, fusion copies them onto 3D cones,
SLAM decodes them into class probabilities. The big-orange constant doubles as the pipeline-wide
signal for "start/finish gate cone".

### 2.2 Coordinate frames

```mermaid
flowchart TB
    classDef urdf fill:#dfe9f7,stroke:#2f7fd6,color:#111
    classDef dyn fill:#f3f3f3,stroke:#888,color:#111,stroke-dasharray: 4 3

    map["map"]:::dyn --> odom["odom"]:::dyn --> base["base_link<br/>(rear axle, ground projection)"]:::urdf
    base --> lhp["lidar_horizontal_proj<br/>(translation)"]:::urdf --> lidar["lidar_link<br/>(mounting pitch)"]:::urdf
    base --> zhp["zed_horizontal_proj"]:::urdf --> zed["zed_link"]:::urdf
    lidar --> opt["zed_camera_optical_frame<br/>(calibrated LiDAR→camera joint)"]:::urdf
    lidar -. "identity (launch)" .-> oss["os_sensor"]:::dyn --> osl["os_lidar<br/>(driver, x points backwards)"]:::dyn
```

- **Solid boxes come from the URDF** (`robot_state_publisher`). Every static extrinsic in the
  pipeline originates in one YAML of car geometry, baked into the URDF at build time.
- **Each sensor uses a two-joint pattern**: a `*_horizontal_proj` frame carries the translation,
  the child carries the mounting pitch, so pitch can be recalibrated without touching the lever arm.
- `map → odom` is published by **SLAM** (the correction). `odom → base_link` is published by
  **estimation** at 100 Hz. Control composes the two to get the car in the map.
- The **LiDAR→camera extrinsic** is a URDF joint, `lidar_link → zed_camera_optical_frame`
  (ROS optical convention: x right, y down, z forward). Fusion looks it up from TF once per frame.
  It was obtained by a PnP fit on hand-picked cluster↔box correspondences from recorded data.
- The Ouster driver's own frame has its x axis pointing backwards. The 180° flip into
  `lidar_link` is applied in code during deskew, so the TF between them is identity.

### 2.3 Time: one clock rules

Three free-running sources at three rates (LiDAR 10 Hz, camera ~25 Hz, odometry 100 Hz) and no
hardware trigger. The design rule is: **the LiDAR capture time is the master timestamp of every
cone observation**, because the geometry comes from the LiDAR.

| Hop | Mechanism | Tolerance |
|---|---|---|
| odometry → LiDAR processing | ring buffer of twist samples (~0.5 s); twist interpolated at every column time of the sweep | continuous |
| LiDAR → fusion | fusion keeps a 200-deep ring buffer of clustered clouds; each camera message grabs the **nearest-in-time** cloud | worst case ½ sweep = 50 ms |
| fusion → SLAM | output cloud is stamped with the **matched LiDAR** stamp, not the camera stamp and not "now" | — |
| cones → odometry (SLAM) | true nearest odometry sample to the cloud stamp | 60 ms gate, else the frame is dropped |

Because fusion runs at camera rate, SLAM receives about 2–3 observation sets per LiDAR sweep that
reuse the same cloud. SLAM's keyframe gate (below) collapses them.

Measured per-frame compute on a workstation replay of a real run (p50):

| Stage | Time per frame | Budget it lives in |
|---|---|---|
| LiDAR processing (deskew → validation) | 7–13 ms | 100 ms sweep |
| Camera (grab → YOLO → publish) | sustains ~25 Hz output on the GPU | 33 ms frame period |
| Fusion (match → project → assign) | 1–5 ms | 40 ms camera period |
| SLAM per keyframe (associate + optimise) | ~3 ms | keyframe spacing |

Everything downstream of the sensors runs on the CPU except the detector, which is the only GPU
consumer.

---

## 3. Stage 1 — LiDAR processing: from a sweep to cone candidates

Input: ~131k point slots per sweep, most of them empty returns. Output: a few dozen small clusters
that are very likely cones, plus one summary point per cone. The node never decides colour and
never assigns identity.

```
/ouster/points ─► deskew ─► crop ─► polar ground model ─► clustering ─► base restoration + validation ─► clusters
                    ▲                                                        ▲
              /odom twist                                        raw cloud (all returns)
```

**Deskew (motion compensation).** A revolution takes 100 ms. At 10 m/s the first and last
column were measured a metre apart, but arrive under one stamp, so cones smear into arcs,
especially while turning. The node reconstructs each column's firing time from its index, forward
integrates the interpolated odometry twist over the sweep with the exact SE(2) arc formula, folds
in the LiDAR lever arm relative to `base_link`, and moves every point back to the sweep start.
Planar model: z passes through. The correction is gated on speed and yaw rate so a parked car is
not "corrected" with noise.

**Ground model (polar grid, not a single plane).** The track is not flat: it rises 1–5° with
range and differently left and right, and a global RANSAC plane leaks residue at 15–25 m while
cutting the bottom of every cone. Instead the scan is binned in 4° azimuth segments and radial
bins sized so each bin contains at least one ground ring of the sensor. Walking each segment
outwards, the lowest credible returns give a ground height per cell, accepted only if slope
consistent with the inner neighbour (so an object's base never becomes "ground"). A robust plane
absorbs chassis pitch and roll; per-cell deviations from it (crown, banking) are smoothed over
frames with an EMA. A point is ground if its height above the local model is under
`0.05 m + 0.005 m per metre of range`.

**Clustering (range-adaptive 2D connected components).** Cones are vertical, so non-ground points
are projected to XY, where all rings of one cone stack on the same footprint and a missing ring
can never split it. Occupied 0.10 m grid cells are linked when closer than
`ε(r) = clamp(2.5 · Δθ_h · r, 0.15, 0.50)` m, a multiple of the horizontal beam spacing at that
range and always far below the ≥ 2 m cone spacing. Union-find makes this O(N). The minimum
cluster size is 1: a single return is a valid *proposal*; deciding is the validator's job.

**Base restoration and validation.** Ground removal takes the bottom of every cone. For each
cluster, every raw return within a 0.25 m cylinder (0.15 m inside the ground band) between the
ground and the cone top is pulled back in. Then a chain of pure rejections, each from the physics
of a cone seen by this sensor:

- footprint wider than 0.50 m (walls, cars, merged pairs) or top higher than a cone (people, poles);
- point count outside the band expected at that range,
  `E(r) = ½ H W / (r² Δθ_v Δθ_h)` ≈ 1030/r² for a small cone, 2000/r² for a big one;
- lowest point not attached to the ground, highest point too high;
- not enough vertical extent for its point count (flatness);
- PCA principal axis not vertical, or no taper from bottom to top.

Survivors get a big/small estimate from their restored height (a hard class inside 8 m, a soft
confidence beyond, because the 0.18 m height difference needs two beams to resolve), are ordered by
range then bearing, and published with their member points.

---

## 4. Stage 2 — Camera: colour classes from the left eye

The ZED 2i is a stereo camera, but this pipeline uses it as a **monocular detector**: depth is
disabled in the SDK, the right eye is never used, and the camera never estimates range. The whole
decision "where is it in 3D" is left to the LiDAR, which is better at it.

```
ZED 2i ─► SDK grab (depth off) ─► rectified left image ─► letterbox 1920×1088 ─► TensorRT YOLO11n (FP16) ─► weighted NMS ─► boxes + colour
```

- **Acquisition.** HD1080 at 30 fps through the ZED SDK with `DEPTH_MODE::NONE`, retrieving the
  rectified left view. After rectification a plain pinhole model with the factory intrinsics is
  valid, which is exactly the contract fusion relies on.
- **Detector.** YOLO11n (2.6 M parameters) trained on our own cone images at the native 16:9
  aspect, exported to ONNX and built into a TensorRT FP16 engine on the target GPU. The input is a
  letterboxed 1920×1088 image, so cones keep their real scale and aspect ratio instead of being
  squeezed into a square.
- **Post-processing.** Weighted non-maximum suppression: a surviving box is replaced by the
  confidence-weighted mean of the boxes it suppressed, which stabilises box edges frame to frame.
  Boxes are un-letterboxed into original pixel coordinates.
- **Classes are colours.** There is no separate classifier: the class index *is* the cone colour
  (yellow, blue, small orange, big orange), mapped to the shared float constants.
- **Output.** `bounding_boxes` with parallel arrays `x y w h color` in rectified left-image
  pixels, plus a cone count and a camera-health flag required by the competition rules.

The camera publishes no TF and transforms nothing. Its entire geometric contract with the rest of
the system is: rectified pixels, known intrinsics `K`, and the static extrinsic in the URDF.

---

## 5. Stage 3 — Fusion: where the two frames meet

This is the only place where LiDAR geometry and camera semantics touch. **The arrival of a
camera message drives one fusion cycle**; the LiDAR callback only fills a ring buffer.

```
bounding_boxes ──┐
                 ├─► 1. nearest-in-time cloud ─► 2. cluster + size filter ─► 3. project clusters into the image
clustered cloud ─┘                                                                    │
         6. FOV/range filter ◄── 5. per-cone covariance ◄── 4. Hungarian assignment ◄─┘
                 │
                 └─► fusion/center_cone_distances
```

### 5.1 Projecting a LiDAR cluster into the image

For every point `p` of a cluster, in `lidar_link`:

1. **Extrinsics.** `p_cam = R · p + t`, with `(R, t)` the static
   `lidar_link → zed_camera_optical_frame` transform from TF. After this the point is in the
   optical frame: x right, y down, z forward.
2. **Intrinsics.** `h = K · p_cam`, then `u = h_x / h_z`, `v = h_y / h_z`. The intrinsics are the
   factory rectified pinhole values (`f ≈ 1079 px`, principal point ≈ (975, 566) for HD1080); the
   distortion vector is zero because the image is already rectified.

Each cluster now exists in both worlds: a 3D centroid in `lidar_link` and a 2D centroid in pixels.

### 5.2 Matching clusters to boxes

Matching is a **global one-to-one assignment**, not greedy nearest neighbour: no cluster is used
twice, no box gets two clusters, and "leave this box unmatched" is an explicit, priced option.

- Cost = Euclidean pixel distance between box centre and projected cluster centroid.
- Pairs farther than **200 px** are forbidden. This gate is the single most important knob; it
  was set where our own detection-range study says boxes stop being reliable.
- The matrix is padded with dummy columns priced just above the gate, so a bad match is always
  more expensive than no match.
- Solved with a Jonker–Volgenant style Hungarian solver (O(n³), trivial at ~20 × 20).

**Big-orange handling.** The start/finish gate cones are 0.505 m tall against 0.325 m for the
rest, and losing them kills loop closure. The LiDAR-measured height of a cluster is the
discriminator, but it shrinks with range as beams thin out, so the threshold *slides down with
range* with an ambiguity band around it. A clearly small cluster can never be matched to a
big-orange box and vice versa; ambiguous ones only pay a soft penalty. After assignment, a rescue
pass lets any still-unmatched big-orange box claim the nearest in-gate cluster that is not clearly
small.

### 5.3 What a fused cone carries

Each match becomes one point: **position = LiDAR centroid, colour = camera class**, plus a
per-cone uncertainty expressed in the **ray frame** (radial along the LiDAR ray, tangential
across it):

```
σ_r = 0.03 m + 0.003 · range + inflation          (depth error is nearly constant)
σ_t = 0.75° · range + inflation                   (bearing error grows with range)
inflation = c_N / √N + c_z · max(0, z_extent − 0.35 m)
```

A 0.75° bearing error is 13 cm at 10 m but 26 cm at 20 m, so the tangential axis is the weak one
and it must stay that way after rotation. An axis-aligned `var_x / var_y` would throw away the
cross-covariance and turn a 9 × 26 cm ellipse at 45° into an isotropic blob. Ray-frame variances
are rotation-invariant, and SLAM rebuilds the full 2 × 2 ellipse from them plus the cone bearing.

Cones beyond 25 m or outside a 130° field of view are dropped, and the survivors go out on
`fusion/center_cone_distances` stamped with the LiDAR time, in `lidar_link`.

---

## 6. Stage 4 — SLAM: cones as landmarks in a g2o graph

Odometry drifts: after one lap, dead reckoning puts the car somewhere it is not. A filter can only
correct the present. A **pose graph keeps every keyframe and every cone observation as soft
constraints**, so when the loop closes ("this finish-line cone *is* that start-line cone") the
optimiser redistributes the accumulated error over the whole lap and the map snaps into
consistency retroactively.

```mermaid
flowchart TB
    classDef io fill:#eeeeee,stroke:#666,color:#111
    classDef fe fill:#e9e3f7,stroke:#4b2fb3,color:#111
    classDef be fill:#4b2fb3,stroke:#352180,color:#fff

    C["fusion/center_cone_distances"]:::io
    O["/odom"]:::io
    F["Frontend<br/>nearest odometry (≤ 60 ms) · keyframe gate · cones → base_link"]:::fe
    B["Backend thread<br/>pose vertex + odometry edge · associate cones · observation edges / new landmarks<br/>start-finish line logic · optimise (LM) · merge duplicates"]:::be
    OUT["map · odom_map · TF map → odom"]:::io
    C --> F
    O --> F
    F -- "queue + condition variable" --> B
    B --> OUT
```

### 6.1 The graph vocabulary

| Element | DOF | Meaning |
|---|---|---|
| `VertexPose` | 3 | an SE(2) keyframe pose (x, y, θ); updates compose on the manifold |
| `VertexCone` | 2 | a landmark (x, y); colour rides along but is not optimised |
| `EdgeOdomAbs` | prior | used once, on the first pose, as the gauge fix |
| `EdgeOdomDiff` | pose–pose | relative odometry between consecutive keyframes, `e = m⁻¹ (v₁⁻¹ v₂)`; also the loop-closure pose edge |
| `EdgePoseConeXY` | pose–cone | the workhorse observation edge, `e = (pose⁻¹ · cone) − m`, Huber-robustified |
| `EdgeConeConeXY` | cone–cone | "these two landmarks are the same cone", measurement (0, 0) |

Odometry trust shrinks with motion: `Σ_xx = 1e-4 + k_trans · d`, `Σ_yy = 1e-4 + k_lat · d`,
`Σ_θθ = 1e-4 + k_rot · |Δθ|`. The further the car moves between keyframes, the less the odometry
edge is trusted. That is drift, in one line. The lateral term is largest because of slip angle.

### 6.2 Frontend: keyframes

A cloud becomes a keyframe when the car has travelled 0.3 m or turned 0.05 rad since the last one.
The nearest odometry sample within 60 ms gives the pose; cones are transformed from `lidar_link`
into `base_link` through TF at the cloud stamp. Ray-frame variances pass through untouched because
they are rotation-invariant. The keyframe is queued for the backend thread.

### 6.3 Backend: association

Per keyframe a KD-tree is rebuilt over all landmark estimates. For each observation, projected
into the map through the current pose:

1. **Gate** with a 2-DOF Mahalanobis test, `d² = νᵀ S⁻¹ ν`, where `S = C_obs + C_landmark`. The
   gate is deliberately loose (χ² = 30, far beyond textbook 95 %) because the covariances are honest
   about sensor noise but pose drift is not modelled in them.
2. **Soft colour gate.** A colour disagreement adds a penalty to the distance instead of
   forbidding the match: one blue↔yellow flip from the detector should re-associate to the existing
   landmark, not spawn a duplicate.
3. **Associated** → add an observation edge, optionally blend the landmark toward the new
   observation with inverse-variance weights. **Unassociated** → birth a new `VertexCone`, unless
   the node is in localization mode, where the map is frozen.

### 6.4 Colour as a belief, not a label

Each landmark holds a 4-class probability vector, updated per observation with a recursive
Bayesian log-odds step through a fixed detector confusion matrix. Each frame's contribution is
clamped so one bad detection can never flip a colour, far detections are down-weighted
(`min(6 / range, 1)`), and committing a colour needs a clear margin over the runner-up while
overturning a committed colour needs a much larger one (hysteresis). Uncommitted "gray" cones stay
in the graph, where they still constrain geometry, but are withheld from the published map because
the planner uses colour for left/right.

### 6.5 Loop closure

Three cooperating layers, all anchored on the big orange cones of the start/finish line:

- **Collect the start line.** While the car is still near the origin, the first two big-orange
  observations become **fixed** landmark anchors (left / right), and every cone seen inside the
  start box is frozen into a reference start cloud.
- **Arm the trigger.** Integrate the signed, wrapped heading change between keyframes; over one lap
  it nets to ±2π regardless of corner count. Arm when the net heading exceeds ~270° *and* the car is
  back within 15 m of the start. (A raw heading difference cannot do this: it shrinks back toward
  zero exactly as the lap completes.)
- **Detect the crossing and constrain.** The crossing is a sign flip of the signed distance to the
  line through the two big oranges, passing between them. The finish-line cloud is aligned to the
  stored start cloud with ICP, the start-line anchors are reused as the finish anchors (new
  pose→fixed-cone edges structurally close the loop), cone–cone "same cone" edges are added between
  the orange pairs, and one Cauchy-robustified pose–pose edge connects the finish-crossing pose to
  the start-crossing pose with the ICP correction folded into its measurement.

### 6.6 Optimisation and outputs

Levenberg–Marquardt over a sparse Cholesky (CSparse) block solver. In normal mapping a sliding
window keeps only the last 15 poses free; **on a loop-closure event the window is released** so
the correction propagates all the way around the lap, with three times the usual iterations.
After each optimisation, same-colour duplicates within a merge radius are fused, the map is
republished, and the correction transform is recomputed from the last keyframe:

```
T_map→odom = T_map^opt · (T_odom^raw)⁻¹
```

using the *raw* odometry stored per vertex. Broadcasting this one transform is how the whole
stack, which otherwise lives in the drifting `odom` frame, is pulled into the map.

Missions reuse the same node: autocross and lap 1 of trackdrive map with loop closure; trackdrive
switches to pure localization from lap 2; skidpad and acceleration localize against pre-stored
track graphs with every landmark fixed.

---

## 7. Design decisions and why

| Decision | Alternative | Why this one |
|---|---|---|
| Late fusion at the association stage | early fusion (paint LiDAR points with camera colour, classify) | degrades gracefully when a sensor drops; the two pipelines can be developed and tested independently |
| Camera as a monocular detector, depth off | stereo depth per cone | stereo depth error grows exponentially with range and competes with the LiDAR's job; disabling depth removes the SDK's depth compute and its stalls from the hot path |
| Global Hungarian assignment in pixel space | greedy nearest box | one-to-one by construction; no cascade of mis-matches when cones are dense in the image |
| Polar-grid ground model on the raw cloud | one RANSAC plane after voxelising | the track is not a plane; keeps the bottom of each cone instead of cutting it |
| Ray-frame per-cone covariance | isotropic or axis-aligned variance | keeps the weak tangential axis weak after any rotation; SLAM's information matrices stay honest |
| Mahalanobis gate + soft colour penalty | hard same-colour gate + Euclidean radius | one detector flip must not spawn a duplicate landmark |
| Pose graph (g2o) | EKF-SLAM | retroactive correction at loop closure; cost is sub-millisecond at Formula Student map sizes |
| LiDAR stamp as master clock | camera stamp or `now()` | geometry comes from the LiDAR; odometry sync in SLAM then has one consistent clock |
| `PointCloud2` everywhere | custom cone-array messages | every hop is inspectable with standard tools; no interface package churn |

---

## 8. How it was built

![All four stages running together on a real run](figures/fusion_frame_0m07s.png)

*One frame of the full chain running live: the SLAM map with the car's trajectory (top left),
the raw and clustered LiDAR clouds (right), the rectified camera image (bottom left) and the
camera boxes matched to projected LiDAR clusters (bottom right).*

The four packages existed as separate efforts of the team before this work. The integration
work, in the order it happened:

1. **Camera as pure detector**: stripped the SDK depth and VIO paths, kept rectified-left grab,
   TensorRT YOLO11n, weighted NMS, colour-constant output.
2. **LiDAR front-end rewrite**: deskew with the odometry twist and lever arm, PCL filters
   replaced by in-tree Eigen code, then the raw pipeline (polar ground model, range-adaptive
   clustering, base restoration, physical validation).
3. **Fusion rework**: nearest-in-time matching, hoisted TF lookup, globally optimal assignment,
   range-aware big-orange gate and rescue, ray-frame covariance on the wire, a calibration mode
   that dumps annotated frames for the PnP extrinsic fit.
4. **SLAM integration**: decoding of fused covariance into information matrices, Mahalanobis
   association with soft colour, log-odds colour fusion, the cumulative-heading loop-closure
   trigger, start/finish anchoring and the merge-net guards that keep fixed anchors alive.
5. **Wiring**: one URDF as the single source of extrinsics, the LiDAR-stamp policy end to end,
   and launch files whose comments carry the tuning rationale.

Everything was developed against recorded sensor bags replayed deterministically (raw LiDAR,
camera boxes and odometry are all recorded, so every stage can be re-run offline), then on the car.

### Stack

ROS 2 · C++17 · Eigen · g2o · TensorRT / CUDA · ZED SDK · OpenCV · nanoflann · tf2 ·
Foxglove for inspection.

---

## License

© 2026 marioce27. This write-up, its figures and the demo video are licensed under
[Creative Commons Attribution 4.0 International (CC BY 4.0)](LICENSE): you are free to share
and adapt them for any purpose, as long as you give appropriate credit and link back to this
repository.
