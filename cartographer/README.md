# cartographer

Consumes sweeps from a [guetteur](../guetteur) and builds an occupancy map,
working out as it goes where each sweep was taken from.

It maps and it localizes; it does not drive. Between sweeps it reads how far
the [loader](../loader)'s wheels have turned, and matches each sweep against the
map built so far starting from there. Without the wheels it starts from constant
velocity instead, and refuses to map where the view alone cannot place it.

## Services

| service | form | what it is |
|---|---|---|
| `map` | `MapA_v1a` | the occupancy grid built so far |
| `pose` | `PoseA_v1a` | where in the map the sensor is believed to be |
| `coverage` | `SignalA_v1a` | the share of the grid that has been observed at all |

**Each run is its own map.** The origin is wherever the first sweep was taken,
so after a restart the same coordinates name another place. The `map` and `pose`
forms carry the run in their frame — `map@2026-09-27T06:13:50Z`, the start time —
and anything planned in one run, like a [navigator](../navigator/) route, must be
refused in another.

**The map grows with the drive.** It starts `widthMetres` × `heightMetres`
(30 × 30 m) round the first sweep. When the vehicle comes within
`growMarginMetres` (5 m) of an edge it is driving toward, that edge moves out
by `growStepMetres` (10 m); edges it drives away from or along stay put. So the
`map` form's width, height and origin change during a run, and a consumer must
read them from every form, not once. It also grows, in the same steps,
until every return within `growFitMetres` (12 m) of the sensor lands inside
it, whichever way the vehicle is going: the margin alone grows the map round
the vehicle, not round what it sees. A beam whose return is still past the
edge clears the cells it crosses out to the edge, and only the return is left
out. A loop-closure redraw keeps the grown size, and fits the keyframes'
returns where the closure has put them. A negative `growStepMetres` keeps the
map at its starting size; a negative `growFitMetres` grows it by the margin
alone.

On 20 November, with growth by the margin alone, a beam whose return was past
the edge was dropped whole, free cells and all. Driving toward an edge left a
grey wedge ahead of the vehicle; a room seen through a door from a corridor
7.5 m inside the edge, beyond the margin, was cut in half by it, with a grey
triangle where the beams that reached past it should have cleared; and after
the loop closed at the start, the redraw moved some of the room's returns past
the edge and more of it went grey. The loop closer's submaps still drop such
beams, on purpose (`grid.dropPastEdge`).

A `map.pgm` is also written to disk every ten seconds. That is the artefact a
person looks at; the `map` service is what a system consumes.

## One sweep, start to finish

```mermaid
sequenceDiagram
    autonumber
    participant G as Guetteur
    participant L as Loader, front axle wheels
    participant C as Cartographer
    participant D as map.pgm

    loop every pollMs, 200 ms
        C->>G: GET scan
        alt the guetteur is blind or stale
            G-->>C: 503, nothing to map this time
        else
            G-->>C: the sweep: angles, distances, valid
            C->>C: too few returns to be evidence? skip it
            C->>L: GET distance (left wheel)
            C->>L: GET distance (right wheel)
            L-->>C: meters rolled, stamped when the frame arrived
            C->>C: the two wheels give the axle's motion,<br/>moved to where the scanner sits
            C->>C: prior = the last map pose, moved by that
            C->>C: match the sweep against the map from the prior,<br/>then probe the answer
            alt the peak is sharp
                C->>C: take the match
            else the view cannot say (a plain corridor)
                C->>C: with the wheels, keep the prior.<br/>Without them, refuse to map and say so
            end
            C->>C: integrate, if the vehicle has moved 0.1 m or turned 5°<br/>since the last sweep integrated
        end
    end

    loop every ten seconds
        C->>D: write the picture a person looks at
    end
```

## What it is, and what it is not

By default this is a SLAM **front end**, with no pose graph and no loop
closure. A long circuit of a building will not snap shut when it returns to
where it started: the drift collected on the way round simply stays. For a
hallway driven up and back, which is the experiment the students are being
given, that is the right amount of machinery.

With `loop.enabled` set, a back end is added: keyframes, a pose graph, and a
map redrawn when the vehicle comes back to where it has been. See *Loop
closure* below.

## Three things that are not obvious, and were each found by a failing test

**1. Walls must be recorded as surfaces, not points.** A sweep samples a wall at
intervals that grow with range, so recording only beam endpoints leaves a wall
as a row of dots. A later sweep then scores best by dropping its endpoints back
into those same dots — which is the pose the vehicle has already left. The
matcher fits the sampling pattern instead of the geometry and reports that
nothing has moved. `integrate` therefore joins adjacent returns that are within
30 cm of each other, and the range jump at a doorway is what stops it drawing a
wall across the opening.

**2. Matching scores against a distance transform, not the occupancy grid.**
A Euclidean distance field makes a wall uniformly attractive along its length,
so the along-wall direction carries no false evidence.

**3. A straight corridor cannot say how far along it you are.** Two parallel
walls look identical from everywhere between them. This is the aperture problem
and it is a property of the geometry, not a defect to be tuned away.

So the matcher probes its own answer: it nudges the winning pose and asks
whether the score actually falls. A flat peak is reported as flat, and then:

- **with odometry**, the odometry's position is taken along the direction the
  map is indifferent to, and the matcher is not allowed to slide it there.
  Across it the walls decide: the matcher probes the peak in 36 directions,
  finds the one the score does not fall in — the corridor's axis — and keeps
  its own position across that axis. Taken from the wheels, that position
  drifted with every degree of heading error, and a corridor driven three
  times came out three times, up to 0.4 m apart. `"crossTrackFromWalls":
  false` turns this off. The **heading** is a separate question: parallel
  walls fix it even when they cannot fix the position, so where the turning
  probes show a clear peak the walls set the heading too. The wheels are
  worst at heading — a few millimetres of tyre or a moment of slip is a turn
  that never happened — and left to them it bends every wall drawn after it.
  `"headingFromWalls": false` turns this off, to compare maps;
- **without odometry**, the sweep is *not* integrated at all, and the system
  says so. A corridor mapped from a pose that cannot be known comes out the
  wrong length and looks entirely convincing.

## Odometry

**The consumed services are the loader's wheel `distance`** — meters rolled by
the two wheels of the scanner's own axle, found by definition `distance`, the
wheel's `NodeID` and the vehicle's `Model`. Between two sweeps the change in
each says how far each side moved. The wheel's size is the loader's business:
it converts revolutions to meters with the circumference in its own
configuration, so calibrating the wheel size means changing one number, there.

**One axle is enough, and the articulation angle is not needed.** An
articulated loader bends in the middle, so its two halves point in different
directions; but each half is a rigid body on two wheels that do not slide
sideways, which is exactly a differential-drive robot. Its axle moves at the
mean of the two wheel speeds and turns at their difference over the track. So
the cartographer tracks the half the scanner is mounted on, from that half's
wheels, and does not need the waist sensor.
The motion is integrated as an arc, and moved from the axle's center to where
the scanner sits (`scannerMount`).

**The motion is applied to the map, not the odometry's position.** The wheel
counters start from wherever the loader was switched on; the map starts from
the first sweep. The prior for each sweep is the previous map pose moved by the
wheels' change. (The first version used an odometry pose directly as the map
pose, and would also have discovered its *own* `pose` service as the odometry
source. Neither ever ran, because nothing provided a pose.)

**Where the view cannot place the vehicle, the wheels do.** Down a plain
corridor the matcher's peak is flat, and the wheel-derived pose is taken as it
is. `odometry_test.go` drives a simulated corridor: with the wheels the estimate
follows the vehicle to the centimeter; without them every sweep is refused.

**What the wheels get wrong, and what guards against it:**

- *Slip.* The loader drives each wheel at the speed the geometry asks for, but
  tires still creep and scrub, most in tight turns, so the heading from the
  encoders drifts. That is why the matcher still corrects wherever the view
  allows.
- *Counter wrap.* The encoder's own counter wraps every 204.8 revolutions; the
  loader unwraps it, so `distance` does not.
- *A loader restart* starts the distances again from zero. A jump larger than
  `maxWheelSpeedMetresPerSecond` allows in the time between readings is taken
  as a restart, not motion, and logged.
- *A dead encoder.* The loader re-sends its latest reading once a second even
  when nothing changes, stamped with when it arrived. A reading older than
  `maxAgeMs` (1.5 s) is not used. The loader and the cartographer must
  therefore agree on the time to within that — run NTP if they are on different
  hosts.
- *Timing.* The wheels are read when a sweep is processed, not when it was
  taken, and a sweep is not de-skewed for motion during it. At walking pace
  that is a few centimeters.
- *A wheel that reads short or long.* Down a corridor nothing near by says
  how far along it the vehicle is, so the map's corridors are as long as the
  wheels say. On 1 December two corridors measured at 43.2 m wall to wall came
  out 37.9 m and 40.1 m: the left front wheel read 6 to 12 % short, by more on
  one floor than the other. Now the wheels' distance is scaled by what the
  lidar measures: a ray along the vehicle's heading meets a fixed wall exactly
  as much nearer or further as the vehicle went, whatever the wall's angle, so
  while the vehicle goes straight the walls ahead and behind, within
  `alongRangeMetres` (35 m) and 0.6 m of the line it drives on, say how far it
  went. Every 2 m of wheels the ratio of the two updates the scale, the first
  outright and then a third at a time, so that it follows the floor; a step
  the wheels do not predict (someone in the lane, a door swinging open) is
  left out. Down a simulated 40 m corridor with wheels 10 % short, the scale
  comes out 1.111 and the vehicle 5 cm from the truth after 30 m, against
  2.81 m short with the wheels alone (`TestTheEndWallsSetTheWheelsScale`).
  The log says the scale every 20 stretches.

  Going straight is judged by the odometry's own turn, the gyro's, at most a
  degree a sweep, and a stretch keeps the direction it began with until the
  heading strays 3° from it. The first version judged it by the front end's
  heading, which down a corridor is the walls', found in half-degree steps:
  it flips by a step between sweeps as often as not, and every flip ended
  the stretch. On the afternoon of 1 December the first stretch was measured
  two minutes into the drive, after the first two corridors; the lower block,
  driven after it, came out 40.5 m between its sides' centrelines against
  41.15 m measured, the upper block, driven mostly before, 37.2 m against
  40.8 m. Down the simulated corridor with a third of a degree of wobble the
  first version measured no stretch in 30 m; now it measures 13
  (`TestAWobbleDoesNotStopTheScaleBeingMeasured`).

  Matching the far returns against the map was tried first, and does not
  work: the end walls in the map are drawn from the same short-reading poses,
  smeared over a metre, and the match follows the drift. It took the same
  test from 2.81 m to 2.08 m and no further.
- *An encoder that cannot be trusted.* With `distanceFrom` `"left"` or
  `"right"`, that wheel alone says how far the axle went, and the gyro how
  far it turned: the axle's centre travels the wheel's distance plus (left)
  or minus (right) half the track times the gyro's turn, which is exactly what
  the two wheels together give when both are right. The other wheel is used
  only for an interval the gyro is missing from. It needs gyrodometry on, in
  mode `gyrodometry` or `gyro`; otherwise both wheels are used, and the log
  says so.

  On 20 November the front right encoder, its coupling to the motor broken and
  mended, read 0.906 of the left's distance over the 281 m the gyro said were
  straight: 9° a metre of turn that never happened, so gyrodometry took the
  gyro's turn for 95 % of the intervals driven, and the distance, the mean of
  the two, came out short. Over the run the two wheels said 1071.6 m; the left
  wheel and the gyro say 1123.5 m, and the pose graph, after 280 loops, had
  the path at 1122.4 m.

| `odometry` field | default | |
|---|---|---|
| `enabled` | true | absent means true |
| `vehicle` | `{"Model": ["artitrax"]}` | picks the loader |
| `leftNodeID` / `rightNodeID` | 1 / 2 | the **front** axle; 3 / 4 for the back |
| `trackMetres` | 0.6275 | measured |
| `scannerMount` | 0, 0, 0° | forward, left, and yaw of the scanner from that axle's center |
| `maxAgeMs` | 1500 | longer than the loader's one-second heartbeat |
| `maxWheelSpeedMetresPerSecond` | 3 | bounds plausible motion between readings |
| `distanceFrom` | `"both"` | `"left"` or `"right"`: that wheel for the distance, the gyro for the turn |

`alongRangeMetres` (35, in the main traits; negative for off) is how far out
the walls ahead and behind may be to measure the wheels' scale.

**Check the defaults against the vehicle:** they assume the SF45/B is on the
**front** half, over the axle, facing forward. If it is mounted elsewhere, say
so in `scannerMount`, and pick the axle it is on.

## Gyrodometry

**Off unless `gyro.enabled` is true**, and off the cartographer reads the
wheels exactly as described above. On, the heading between sweeps comes from
the wheels except where the [vigie](../vigie)'s gyro says they are wrong —
Borenstein and Feng's *gyrodometry* (ICRA 1996). The reasoning, and how the
gyro was characterized, are in `gyrodometry_proposal_2026-10-20.md`.

Wheels and a gyro fail in opposite ways. The wheels do not drift, once
UMBmark has calibrated the track and the wheel sizes, but a spinning wheel or
a scrubbing tyre is a turn that never happened. The gyro is right over a
fraction of a second, but its bias adds up. So the turn is taken from the
wheels, and from the gyro only over the short intervals in which the two
disagree by more than `thresholdDegreesPerSecond`. The distance is always the
wheels'.

```mermaid
sequenceDiagram
    autonumber
    participant L as Loader, the front wheels
    participant V as Vigie, the Mid-360's gyro
    participant C as Cartographer

    loop every pollMs (50 ms)
        C->>L: GET distance, left and right
        C->>V: GET heading
        C->>C: keep each with its own timestamp
        C->>C: for every 100 ms interval that has closed:<br/>the turn from the wheels and from the heading,<br/>both at the same two instants
        alt they differ by more than the threshold, or did within holdMs
            C->>C: the gyro's turn
        else
            C->>C: the wheels' turn
        end
    end
    C->>C: each sweep: the motion gathered since the last is the prior
```

- **The heading, not the rate.** The vigie integrates its gyro at 200 Hz and
  serves the angle, so two readings give the turn between their timestamps
  exactly, however seldom they are read.
- **Per interval, not per sweep.** A tenth of a second, as in the paper, so a
  short slip is isolated rather than spoiling a whole sweep.
- **A hold.** A wheel spinning in a pile disagrees for seconds, wandering
  above and below the threshold; the gyro keeps the turn for `holdMs` after
  the last disagreement. `holdMs: 0` is the paper's rule.
- **Holes fall back to the wheels.** No vigie, a stale heading, or the 503 the
  vigie gives just after a gap in its own stream: the intervals across it take
  the wheels' turn, as without gyrodometry. If the wheels fail and the gyro
  does not, the sweep starts from constant velocity with the gyro's turn.
- **The matcher still has the last word.** Gyrodometry improves the prior;
  where the walls fix the pose, the walls win.

The tests drive a scripted vehicle (`gyrodometry_test.go`). A wheel slipping
20 % for a second while driving straight turns the wheels' heading 18°, and
gyrodometry's 0.65° — the gyro's bias over the event. A biased gyro changes
nothing while the two agree, and the joint swinging at standstill is taken
from the gyro.

| `gyro` field | default | |
|---|---|---|
| `enabled` | false | absent means off |
| `sensor` | `{"Model": ["Livox Mid-360"]}` | picks the vigie |
| `pollMs` | 50 | how often the wheels and the heading are read |
| `intervalMs` | 100 | the paper's T |
| `lagMs` | 100 | how far behind the present the intervals end, so readings from both sides have arrived |
| `maxAgeMs` | 200 | the longest hole in the heading an interval may span |
| `thresholdDegreesPerSecond` | 1.25 | the paper's 0.125° per 0.1 s; to be checked on the vehicle |
| `holdMs` | 300 | 0 is the paper's rule |
| `mode` | `gyrodometry` | `odometry` or `gyro` take the turn from one source always, to compare maps |
| `logPath` | | one CSV line per interval: `t,T,dL,dR,turnWheelsDeg,turnGyroDeg,source` |

Every thirty seconds the log says how often the gyro was believed:

```
cartographer: gyrodometry — 2.1 % of 300 intervals from the gyro, longest 0.6 s, gyro unavailable in 0.0 %
```

**Before trusting it on the vehicle:** set the vigie's mount from gravity (its
README, *Check the mount*), calibrate the wheels with UMBmark
(`umbmark_guide_2026-10-21.md`), and set the threshold from the CSV of a
normal drive: above the 99.5th percentile of |turnGyro − turnWheels| / T.

## Loop closure

**Off unless `loop.enabled` is true**, and off the cartographer maps exactly
as described above. On, it adds a back end: it remembers where each part of
the map was seen from, notices when the vehicle is back somewhere it has
been, and takes the drift collected in between back out of the map. The
reasoning, the maths and the measurements are in
`loop_closure_proposal_2026-11-05.md`.

```mermaid
sequenceDiagram
    autonumber
    participant F as Front end (consume)
    participant M as Memory
    participant L as Loop closer (its own goroutine)

    F->>M: every sweep drawn: kept, hanging off a keyframe;<br/>every 0.5 m or 15°, a new keyframe, with the<br/>wheels' uncertainty since the last
    loop every 500 ms
        L->>M: a snapshot, if there are new keyframes
        L->>L: for each: the older keyframes 10 m or more back<br/>along the path and near by the map; match against<br/>a submap drawn from them
        alt scores well, fixes two directions, and twice in a row
            L->>L: into the pose graph; optimise; its χ² must agree<br/>with the rest of the graph
            L->>L: draw the map again from the keyframes, outside the lock
            L->>F: swap the map in, and move the vehicle with it
        end
    end
```

- **Keyframes.** Every sweep the front end draws is kept, as float32, hanging
  off a keyframe by its offset. Every `keyframeTravelMetres` or
  `keyframeTurnDegrees` one of them becomes a keyframe: a node of the pose
  graph. Between keyframes the uncertainty of the motion is grown step by
  step; that is the weight of the edge between them.
- **Weighed by what placed each sweep.** Where the wheels alone placed a
  sweep, its step grows with `noise`. Where the walls placed it, its heading
  grows only by `matchedHeadingDegreesPerMeter` and `matchedTurnFraction` of
  any turn. Down a straight corridor the walls hold the heading sweep after
  sweep, so the drift a loop finds goes to the corners, where a new corridor
  is drawn from a turn. Where the walls held only the heading, the position
  along the corridor grows by `corridorAlongFraction` of each step.
- **Finding a loop.** A keyframe is matched against the older keyframes at
  least `minGapMetres` back along the path, and near enough by the map that the
  drift could explain the rest. The match is against a submap drawn from the
  older keyframe and its neighbours, not against the whole map: the whole map
  already holds the doubled wall the loop is meant to remove. The window is
  `searchSigmas` (3) standard deviations of where the keyframe is relative
  to the older one, as the pose graph has it with every edge and every loop
  accepted so far: the block of H⁻¹ the two span, three solves of the graph
  per candidate. It is at least `search`'s ±1.2 m and at most
  `maxSearchMetres` (4 m). Where it is wider than `search`'s range, a wide,
  coarse pass finds the best three places in it, and the usual search is run
  round each. With `searchSigmas` negative the window is the rule from before
  19 November: `driftFraction` of the path since the last loop accepted.
- **Believing it.** Corridors repeat, and a convincing match in the wrong place
  folds the map. So a match must score at least `minScore` per return, and a
  corridor match `minCorridorScore`: a corridor has an alias a corridor's
  width to the side, the sweep's left wall on the old pass's right wall. A
  closure that would move some keyframe `bigCorrectionMetres` or turn one
  `bigCorrectionDegrees` needs `bigCorrectionMatches` matches in a row,
  whatever they fix (see the drive of 18 November, below). It must
  fix at least two directions. One that fixes only two, as in a corridor,
  keeps its heading and its position across the corridor, and takes the
  position along it from the estimate: the match's own position along a
  corridor is anywhere in the search window. The corridor's axis comes from
  the submap, as the front end finds it, to within a degree. With
  `"corridorCrossTrack": false` such a match keeps only its heading, as it
  did before 7 November. It must be found again from the next keyframe with
  the same correction. And once in the graph, it must agree with the rest,
  within `maxChi2`.
- **Optimising.** Levenberg–Marquardt on the graph, each step solved by a
  sparse factorisation of the system, one keyframe's 3 × 3 block at a time in
  minimum-degree order (`cholesky.go`); conjugate gradients preconditioned by
  the chain of keyframes only if a pivot will not invert. A new loop starts from the headings
  and then the positions solved alone, and is judged without a robust kernel;
  loops already accepted get a Cauchy kernel (`robustScale`), so that one
  later found to be wrong cannot fold the map.
- **Redrawing.** When some keyframe moves more than `redrawMetres`, or turns
  more than `redrawDegrees`, the grid is drawn again from every kept sweep,
  outside the lock, and swapped in. A closure too small for either stays in
  the graph, and the log says how much it moved and turned. The
  vehicle's pose moves with the newest keyframe, and a sweep matched against
  the old grid during the swap is moved too. The frame stays
  `map@<start time>`; the `pose` service jumps once, by the size of the
  correction.

The tests drive the ring corridor of `loops_test.go`, 20 × 10 m round a block,
with a twentieth of a degree of phantom turn every metre:
- the end keyframe goes from 0.25 m out to 4 mm;
- the share of drawn walls within 10 cm of a real one goes from 60 % to 96 %
  (97 % with `freeRangeMetres` off; see below).

A plain corridor driven up and back with wheels reading 3 % long accepts
22 loops, none of which moves a keyframe along the corridor by more than
4 mm of the 0.45 m the wheels added. A 1 km loop of
2000 keyframes with 100° of drift in it closes in one iteration and 8 ms
(`BenchmarkALongLoop`).

| `loop` field | default | |
|---|---|---|
| `enabled` | false | absent means off |
| `keyframeTravelMetres` / `keyframeTurnDegrees` | 0.5 / 15 | |
| `noise` | 3 % along, 2 % across, 1.5 °/m, 10 % of a turn | where the wheels alone placed a sweep; lower `headingDegreesPerMeter` with gyrodometry |
| `matchedHeadingDegreesPerMeter` / `matchedTurnFraction` | 0.1 / 0.02 | the heading's noise where the walls placed a sweep |
| `corridorAlongFraction` | 0.25 | the along-track noise where the walls held only the heading |
| `maxSweeps` | 20000 | past it the oldest are thinned; keyframes are kept |
| `minGapMetres` | 10 | how far back along the path a loop must reach |
| `searchRadiusMetres` / `driftFraction` | 2 / 0.05 | how near by the map, growing with the path between |
| `maxCandidates` | 3 | |
| `submapMetres` / `submapKeyframes` | 16 / 5 | |
| `search` | ±1.2 m, ±20°, 0.10 m / 2° → 0.0125 m / 0.5° | as the front end's `search` |
| `maxSearchMetres` | 4 | how far the window may grow |
| `searchSigmas` | 3 | the window, in standard deviations of the graph's uncertainty between the two keyframes; negative for the path rule |
| `minScore` | 0.55 | per return; 1 is every return on a wall |
| `minCorridorScore` | 0.65 | the same for a match that fixes only two directions |
| `bigCorrectionMetres` / `bigCorrectionDegrees` / `bigCorrectionMatches` | 2 / 5 / 4 | a closure that big waits for that many matches in a row |
| `consistentMatches` | 2 | keyframes in a row |
| `maxChi2` | 7.8 | χ² of three degrees of freedom at 95 % |
| `robustScale` | 3 | Cauchy, in standard deviations, on loops already accepted |
| `maxIterations` | 20 | |
| `redrawMetres` / `redrawDegrees` | 0.05 / 0.25 | how far a closure must move or turn a keyframe for the map to be drawn again |
| `corridorCrossTrack` | true | a corridor match keeps the position across the corridor as well as its heading |
| `logPath` | | one CSV line per match tried, and one more for each put to the graph: `t,i,j,score,seen,dx,dy,dthetaDeg,chi2,believed,accepted`. `chi2` is the one `maxChi2` judges, before the robust kernel; 0 on lines for matches not put to the graph |
| `graphPath` | | the pose graph in g2o format, after each closure |

**First tried on the vehicle on 5 November**, on a laptop, with a 250 m grid.
The first loop closed. Later in the run, closures found from one stale
snapshot stacked on each other and turned the map 20–30°. That is fixed:
see the proposal, section 3.6, and `TestALaggingCloserClosesTheLoopOnce`.
What else that run changed:
- **The size of the grid no longer costs anything.** The likelihood field is
  rebuilt only over the part of the grid anything has been drawn in, plus a
  margin. On a 250 m grid (25 million cells) a rebuild took 466 ms, after
  every sweep drawn and after every redraw. It now takes 2.5 ms
  (`BenchmarkRebuildFieldOn250Metres`).
- **Drawing allocates nothing.** Every beam used to build a list of cells.
  A redraw of the ring on a 250 m grid went from 327 ms to 122 ms
  (`BenchmarkRedrawOn250Metres`), and the front end draws each sweep faster
  too.
- **`maxCandidates`** is how many older keyframes each new keyframe is tried
  against, nearest first. Each try is a submap and a wide search. If the log
  says the loop closer fell behind and skipped keyframes, 1 is a third of the
  work.
- **The scanner:** the cartographer's `scan` cervice still takes any provider,
  guetteur or vigie, and it should be pinned to the vigie.

**Driven again on 6 November**, once round the block with a reverse and a
loop in a side room, with `logPath` and `graphPath` set. The loop closed
(60 loops), but the inner walls came out doubled, and white wedges crossed
them into the block. The g2o and the loop log said why:
- **The straights were curved.** The last closure, 1.14 m, went into the
  graph with 0.01 m of stretch and 1.5° of turn, spread along the straight
  corridors: the keyframes of the top corridor disagreed in heading by 0.78°,
  and a wall seen from both ends of it was drawn twice. The edges are now
  weighed by what placed each sweep (above).
- **Matches that drifted were believed.** Driving on past where it had turned
  round, the vehicle matched an old keyframe's long view of the corridor
  ahead: −0.5°, −1°, −1.5°, −2° in four keyframes. The rest of the graph
  disagrees with them by up to 2.1°, but the old weights let the chain bend
  to meet them. Against the new weights, `maxChi2` refuses the worst of them.
- **Long beams cleared walls.** A beam 20 m down a corridor from a keyframe
  half a degree out passes 17 cm to the side and, at a grazing angle, undoes
  the wall it runs along. Beyond `freeRangeMetres` (12 m, in the main traits;
  negative for no limit) a beam now counts a quarter as much, both the cells
  it clears and the one it ends in. The first version cleared nothing beyond
  12 m at all; see the next drive.
- The log line "the vehicle moved … m" after a redraw was the translation of
  the correction, a turn about the map's origin; it is now the vehicle's own
  displacement.
- The run's configuration still had `minOverlap`, `positionOverlap`,
  `matchedMetres` and `matchedDegrees` from the reverted commits. This
  version does not read them, and an unknown field is silently ignored.

The run's graph, solved again with the new weights and judged again by
`maxChi2` (`replay_test.go`, `-tags replay`): 3 of the 60 loops are refused,
among them 127 ↔ 77. The heading spread along each straight falls from
0.38–0.78° to 0.10–0.27°, and the closing loop still fits (χ² 1.5).

The drive was also replayed through the whole cartographer
(`simulate_test.go`, `-tags sim`), with the wheels' logged motion as the truth
and a sweep ray-cast from the run's map at each pose. The replay is chaotic:
which loops get in decides the result, so one run says little. Over four
wheel-size errors (0.99, 0.995, 1.005, 1.01):

| | end error | keyframe error, mean / worst | heading spread over 20 keyframes |
|---|---|---|---|
| before | 2.75 m | 1.16 / 2.71 m | 5.2° |
| the new weights | 2.73 m | 1.19 / 2.69 m | 3.8° |
| the new weights and `freeRangeMetres`, as shipped | 1.57 m | 0.77 / 1.92 m | 3.7° |

Three other changes were tried and taken out, because the replay was worse
with them (3.13 m, 1.35 / 3.26 m) and kept a third fewer loops:
- submaps drawn only out to `matchRangeMetres`;
- a 1° heading tolerance between matches, and a check against recently
  accepted loops;
- a floor under each match's uncertainty.

Drawing nothing at all beyond 12 m, rather than only clearing nothing beyond
it, was worse still (4.8 m at 0.99). With less map to match against, the front
end drifted.

**Driven again on 6 November, at 12:08**, with the changes above: once round
the block, on down the first corridor to 5 m short of its end, and back in
reverse — the same corridor three times. The walls of that corridor came out
doubled, and the end of it as a cloud of black dots.
- **Each pass was drawn beside the last.** Over the reverse pass the final
  graph put the keyframes 0.1–0.4 m to the side of where their own matches
  put them, against the first pass and the second alike. Nothing held the
  position across a corridor. The front end took the whole position from the
  wheels wherever the walls left it free along the corridor, and the loop
  closer kept only the heading of a corridor match. Both now keep the
  position across the corridor (`crossTrackFromWalls`, `corridorCrossTrack`).
- **Heading corrections stayed in the graph.** A closure was drawn only if it
  moved some keyframe 5 cm, and a heading correction hardly moves one; the
  matches went on finding the same +0.5° to +1° after the loops that said so
  had been accepted. A turn of `redrawDegrees` now redraws too, and a closure
  that is not drawn says by how much it moved and turned. That inference is
  for the next log to confirm.
- **The black dots** were the first `freeRangeMetres`, which cleared nothing
  beyond 12 m: every stray far return stayed. Beyond 12 m a beam now counts a
  quarter.

Replayed through the whole cartographer over four wheel-size errors, against
the version before these changes:

| drive | | keyframe error, mean / worst | worst heading | heading spread over 20 keyframes |
|---|---|---|---|---|
| 12:08, a corridor three times | before | 0.59 / 1.47 m | 6.5° | 7.9° |
| | now | 0.34 / 1.04 m | 3.8° | 4.6° |
| 10:15 | before | 0.77 / 1.92 m | 5.8° | 3.7° |
| | now | 1.17 / 2.37 m | 6.6° | 3.4° |

On the drive that goes down one corridor three times the error falls by
about two fifths. On the earlier drive the result is worse on average, but no
single change accounts for it: without the front end's position across the
corridor it is worse still (1.33 / 3.46 m); without the loop closer's, the
redraw on a turn, or the far weighting, it is much the same (1.08–1.19 m
mean). The four runs of that drive range from 0.36 to 1.14 m before and from
0.51 to 1.56 m now, so four runs do not tell the two apart. The replay casts
its sweeps from the run's own map, with no glass and no stray returns, so it
cannot show the black dots either way.

**Driven again on 6 November, at 15:04**: two laps of one block, a loop
through a side room, then up the long corridor that joins it to a second
block, round that one, and back down the long corridor to the start. The two
laps closed well, 368 loops. The long corridor did not: the way back down it
was drawn a corridor's width, 3 m, beside the way up.
- **The drift was out of reach.** After 190 m of new corridors round the
  second block the vehicle came back about 8° and 3.8 m to the side of where
  it had been. The loop search's ±1.2 m window could not reach the right
  place. The window now grows with the path since the last loop accepted, up
  to `maxSearchMetres`.
- **An alias got in.** The best place inside the window was the sweep's
  left wall on the old pass's right wall. It scored 0.58 and 0.56 on two
  keyframes in a row, just above `minScore`, and moved the map 5.4 m. A
  corridor match now needs `minCorridorScore`, and a closure that big on
  corridor matches alone needs `bigCorrectionMatches` of them in a row.
- **Then nothing could undo it.** Every later match agreed with the alias,
  scored 0.40–0.43, and was refused; the right place stayed out of the
  window.

The replay cannot drive this run: its world would be the run's own map, with
the corridor in it twice. On the two earlier drives, over four wheel-size
errors, against the version before:

| drive | | keyframe error, mean / worst | worst heading |
|---|---|---|---|
| 10:15 | before | 1.17 / 2.37 m | 6.6° |
| | now | 1.07 / 2.20 m | 5.5° |
| 12:08 | before | 0.34 / 1.04 m | 3.8° |
| | now | 0.29 / 0.81 m | 3.4° |

The big-correction rule never acted in these replays. `minCorridorScore` at
0.7 cost the 12:08 drive five right loops and 0.47 m of mean error; at 0.65
it costs nothing there and still refuses the alias.

**Driven on 18 November**, with the map growing from 30 m: along the top
corridor, down the long one on the right, round the block below and back
along its middle corridor, then up the long corridor again to the start. The
way up was drawn 5 m beside the way down, its doors level with the first
copy's.
- **A junction aliased.** Coming along the middle corridor toward the
  junction, keyframes 297 and 298 matched keyframe 73's submap with a side
  opening 4.4 m short of the junction on the junction itself: 0.67 and 0.68,
  all three directions fixed. A match that fixed all three was exempt from
  the big-correction rule, so two were enough, and the closure moved the
  vehicle 4.4 m along the corridor and turned it 6° (χ² 7.0). The vehicle
  then turned up into the long corridor 5 m east of where the graph had it.
- **Then nothing could undo it.** The keyframes after it saw the alias fade:
  300 to 304 wanted to go back west, against the window's edge, with scores
  falling from 0.63 to 0.31, and 300 was refused at χ² 9. The accepted loop
  had shrunk the window to ±1.2 m, and all the way up the long corridor the
  matches against the way down scored 0.2–0.4: the right place was 5 m off.
  The corner at the top closed (3.6–3.9 m) but only bent the end of the
  corridor onto it.
- **Every big correction now waits** for `bigCorrectionMatches` matches in a
  row, three-direction ones too (`TestAThreeDirectionAliasWaits`). At a real
  junction that is a metre more driving; here the streak would have broken at
  keyframe 300, three short of four.

Not yet confirmed by a replay: the drive was not exported.

**The window from the graph's uncertainty** (`searchSigmas`), 19 November.
The path rule (`driftFraction` of the path since the last loop accepted)
does not see where the uncertainty is: a stretch held by the walls drifts
less than one on the wheels alone, a heading error grows into position with
the distance from where it was made, and after any loop the rule shrinks the
window to ±1.2 m wherever the vehicle has got to since. The graph knows all
of that: the covariance of one keyframe seen from another is a block of H⁻¹,
the same system matrix the optimiser solves. On a plain chain it is the edges
compounded one after another, and a loop fuses with it as
(Σ⁻¹ + Ω)⁻¹ (`search_test.go`).

On the graph of 18 November, at the junction, with the false loop left out:

| keyframes | σ along / across, heading | window |
|---|---|---|
| 73 ↔ 297, the junction | 0.91 / 0.95 m, 1.2° | 3.0 m |
| 60 ↔ 325, up the long corridor | 1.06 / 1.04 m, 1.4° | 3.5 m |
| 30 ↔ 360 | 1.15 / 1.41 m, 1.4° | 4.0 m |

The path rule searched ±4 m at the junction; the alias that got in was
4.4 m along the corridor and 6° round, five standard deviations in both.
What the window cannot do is undo a false loop already accepted: with it in
the graph, the uncertainty up the long corridor is 0.3–0.6 m, the window
1.2–1.9 m, as small as the path rule made it. A false loop has to be kept out
(the big-correction rule above), not searched round.

Which older keyframes are tried stays by the path
(`searchRadiusMetres` + `driftFraction` × the path between). Taking them
within `searchRadiusMetres` plus the window was tried: round the ring of
`loops_test.go`, whose wheels' noise model is thirty times its drift, the
window sits at its 4 m cap, keyframes 5 m short of the start were tried, and
the loop closed early on partial overlap (scores 0.64 and 0.70, against
0.81); 86 % of the redrawn walls were within 10 cm of a real one, against
97 %. With the window alone the ring gives 97.0 % (96.7 % by the path).

It costs three solves of the graph per candidate, only for keyframes that
have one: 22 ms per keyframe on the 392 keyframes and 6 loops of 18 November,
37–40 conjugate-gradient iterations a solve. It grows with the graph and the
loops in it; a long run with hundreds of loops is worth timing.

**Driven on 30 November**, with the front right encoder left out
(`odometry.distanceFrom`): one right-hand corridor this time, both blocks
square. The start was a U-turn, and keyframes 4 to 8 came 1.0 to 2.5 m apart
where they should be 0.5 m; a loop at keyframe 225 later took out 5.2 m.
- **Slow driving drew nothing.** A sweep was drawn once the vehicle had moved
  `minTravelMetres` (0.1 m) or turned `minTurnDegrees` (5°) since the sweep
  before it, not since the last one drawn. At 5 Hz that is never below
  0.5 m/s and 25°/s: in the U-turn, at 0.25 m/s and 12°/s, no sweep was drawn
  for 10 s, so no keyframe was made either, and the matcher slid against a map
  that had stopped growing. Over the drive, at 0.39 m/s on average, 2741 of
  about 7250 sweeps were drawn. It is now measured from the last sweep drawn
  (`TestASlowDriveIsStillDrawn`, `TestASlowTurnIsStillDrawn`), which roughly
  doubles the sweeps kept, and with them the work of a redraw.
- **The loop closer fell behind** from keyframe 620, 149 keyframes skipped.
  On that graph a closure's two optimisations take 0.47 s and the window
  (`searchSigmas`) 0.27 s; at the end, 892 keyframes and 234 loops, 1.87 s
  and 0.88 s. Driving back over mapped corridors a closure comes every couple
  of keyframes.

**The optimiser factorises, 1 December.** Conjugate gradients, preconditioned
with the chain, needed a few more iterations for every loop: 65 a solve with
20 loops on 30 November, 750 with 234. Solved directly instead, by block
elimination in minimum-degree order, the cost follows the graph's shape and
hardly its loops:

| on the graph of 30 November | conjugate gradients | factorised |
|---|---|---|
| a closure's two optimisations, 234 loops | 4.4 s | 0.12 s |
| the window for 3 candidates (`searchSigmas`) | 0.88 s | 4 ms |
| the drive replayed, every loop optimised | 169 s | 12.6 s |
| the window on 20 November's graph, 1597 keyframes | 4.5 s | 13 ms |

The replay puts the keyframes exactly where the run's own graph had them, and
redraws the map the same 125 times. A shortcut was tried first: loops within
a χ² of the graph as it stood went in without optimising. On the same replay
at most 98 of the 234 loops were that close, and it saved at most a quarter
of the time; it was taken out.

