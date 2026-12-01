/*******************************************************************************
 * Copyright (c) 2026 Synecdoque
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, subject to the following conditions:
 *
 * The software is licensed under the MIT License. See the LICENSE file in this
 * repository for details.
 *
 * Contributors:
 *   Jan A. van Deventer, Luleå - initial implementation
 ***************************************************************************SDG*/

package main

import (
	"errors"
	"math"
	"testing"
	"time"

	"github.com/sdoque/mbaigo/forms"
)

func near(a, b float64) bool { return math.Abs(a-b) < 1e-6 }

func samePose(a, b pose) bool {
	return near(a.x, b.x) && near(a.y, b.y) && near(wrapAngle(a.theta-b.theta), 0)
}

var clock = time.Date(2026, 9, 16, 12, 0, 0, 0, time.UTC)

// drive feeds an odometer wheel readings every 200 ms and returns the summed
// motion, composed the way the cartographer composes it.
func drive(o *odometer, steps int, perStepL, perStepR float64) pose {
	total := pose{}
	l, r := 0.0, 0.0
	for i := 0; i <= steps; i++ {
		now := clock.Add(time.Duration(i) * 200 * time.Millisecond)
		d, ok, err := o.advance(wheelSample{l, now}, wheelSample{r, now}, now)
		if err != nil {
			panic(err)
		}
		if ok {
			total = compose(total, d)
		}
		l += perStepL
		r += perStepR
	}
	return total
}

func testOdometer() *odometer {
	c := defaultOdometry()
	c.Track = 0.5
	return newOdometer(c)
}

func TestFirstPairIsOnlyABaseline(t *testing.T) {
	o := testOdometer()
	_, ok, err := o.advance(wheelSample{3, clock}, wheelSample{7, clock}, clock)
	if ok || err != nil {
		t.Errorf("first pair: ok=%v err=%v, want a silent baseline", ok, err)
	}
}

func TestStraight(t *testing.T) {
	got := drive(testOdometer(), 10, 0.1, 0.1) // ten steps of 10 cm
	if !samePose(got, pose{x: 1}) {
		t.Errorf("1 m straight gave %+v", got)
	}
}

func TestReverse(t *testing.T) {
	got := drive(testOdometer(), 10, -0.1, -0.1)
	if !samePose(got, pose{x: -1}) {
		t.Errorf("1 m backwards gave %+v", got)
	}
}

// Wheels turning in opposite directions spin the axle on the spot: the right
// wheel forward turns it to the left, counter-clockwise, positive.
func TestSpinOnTheSpot(t *testing.T) {
	// A quarter turn: each wheel travels a quarter of the circle whose
	// diameter is the track, pi*0.5/4 metres.
	quarter := math.Pi * 0.5 / 4
	got := drive(testOdometer(), 10, -quarter/10, quarter/10)
	if !samePose(got, pose{theta: math.Pi / 2}) {
		t.Errorf("a quarter turn on the spot gave %+v", got)
	}
}

// A half circle of radius 1 m: the axle ends 2 m to the left, facing back.
func TestHalfCircle(t *testing.T) {
	// Radius 1 m, track 0.5 m: inner wheel on radius 0.75, outer on 1.25.
	steps := 50
	inner := math.Pi * 0.75 / float64(steps)
	outer := math.Pi * 1.25 / float64(steps)
	got := drive(testOdometer(), steps, inner, outer)
	if !samePose(got, pose{x: 0, y: 2, theta: math.Pi}) {
		t.Errorf("a half circle of radius 1 m gave %+v, want (0, 2, pi)", got)
	}
}

// A loader restart presets the counters to zero. That is a jump of however far
// the wheels had turned, and it is not motion.
func TestALoaderRestartIsNotMotion(t *testing.T) {
	o := testOdometer()
	t1 := clock
	t2 := clock.Add(200 * time.Millisecond)
	o.advance(wheelSample{57.3, t1}, wheelSample{57.2, t1}, t1)
	_, ok, err := o.advance(wheelSample{0, t2}, wheelSample{0, t2}, t2)
	var jump *discontinuity
	if ok || !errors.As(err, &jump) {
		t.Fatalf("a jump of 57 m in 0.2 s: ok=%v err=%v, want a discontinuity", ok, err)
	}
	// And the next pair carries on from the new counters.
	t3 := t2.Add(200 * time.Millisecond)
	d, ok, err := o.advance(wheelSample{0.1, t3}, wheelSample{0.1, t3}, t3)
	if !ok || err != nil || !near(d.x, 0.1) {
		t.Errorf("after the restart: ok=%v err=%v x=%v, want 0.1", ok, err, d.x)
	}
}

// Full speed for the time between readings is plausible, and not refused.
func TestFullSpeedIsNotADiscontinuity(t *testing.T) {
	o := testOdometer()
	t1 := clock
	t2 := clock.Add(200 * time.Millisecond)
	o.advance(wheelSample{0, t1}, wheelSample{0, t1}, t1)
	metres := 120.0 / 60 * 1.335 * 0.2 // the Artitrax's full 120 RPM for 200 ms
	if _, ok, err := o.advance(wheelSample{metres, t2}, wheelSample{metres, t2}, t2); !ok || err != nil {
		t.Errorf("full speed: ok=%v err=%v", ok, err)
	}
}

func TestStaleReadingsAreNotOdometry(t *testing.T) {
	o := testOdometer()
	now := clock
	old := now.Add(-2 * time.Second)
	_, ok, err := o.advance(wheelSample{0, old}, wheelSample{0, now}, now)
	if ok || err == nil {
		t.Errorf("a two-second-old left wheel: ok=%v err=%v", ok, err)
	}
	// A wheel at rest is heard from once a heartbeat, and must still count.
	atRest := now.Add(-time.Second)
	if _, _, err := o.advance(wheelSample{0, atRest}, wheelSample{0, atRest}, now); err != nil {
		t.Errorf("a reading one heartbeat old was refused: %v", err)
	}
}

// A scanner mounted ahead of the axle swings sideways when the axle turns on
// the spot. Tracking the axle's motion as if it were the scanner's would miss
// that entirely.
func TestMountOffset(t *testing.T) {
	c := defaultOdometry()
	c.Track = 0.5
	c.Mount = Mount{Forward: 1}
	o := newOdometer(c)
	quarter := math.Pi * 0.5 / 4
	got := drive(o, 10, -quarter/10, quarter/10)
	// The scanner was 1 m ahead facing +x; after a quarter turn left about the
	// axle it is 1 m to the axle's left, facing +y. In its own starting frame
	// that is 1 m back and 1 m to the left.
	if !samePose(got, pose{x: -1, y: 1, theta: math.Pi / 2}) {
		t.Errorf("scanner 1 m ahead of a spinning axle moved %+v, want (-1, 1, pi/2)", got)
	}
}

func TestComposeAndInverse(t *testing.T) {
	a := pose{x: 1, y: 2, theta: 0.7}
	b := pose{x: -0.3, y: 0.5, theta: -1.9}
	if !samePose(compose(a, inverse(a)), pose{}) {
		t.Error("a composed with its inverse is not the identity")
	}
	if !samePose(compose(inverse(a), compose(a, b)), b) {
		t.Error("inverse(a) . (a . b) is not b")
	}
}

// The fault this replaces: the odometry frame starts wherever the loader was
// switched on, and the map frame wherever the first sweep was taken. The prior
// must be the map pose moved by the odometry's delta, never the odometry's own
// pose.
func TestPriorIsTheMapPoseMovedByTheDelta(t *testing.T) {
	mapPose := pose{x: 10, y: -3, theta: math.Pi / 2} // facing +y in the map
	delta := pose{x: 0.5}                             // half a metre straight ahead
	got := compose(mapPose, delta)
	if !samePose(got, pose{x: 10, y: -2.5, theta: math.Pi / 2}) {
		t.Errorf("prior %+v, want (10, -2.5, pi/2)", got)
	}
}

func TestDefaultsArePhysical(t *testing.T) {
	c := OdometryConfig{}
	applyOdometryDefaults(&c)
	if !c.on() {
		t.Error("a configuration written before odometry existed has it off")
	}
	if c.Track != 0.6275 {
		t.Errorf("track %v m, want the measured 0.6275", c.Track)
	}
	if c.LeftNodeID != 1 || c.RightNodeID != 2 {
		t.Errorf("wheels %d and %d, want the front axle 1 and 2", c.LeftNodeID, c.RightNodeID)
	}
	if c.MaxAgeMs <= 1000 {
		t.Errorf("maxAgeMs %d is not longer than the loader's one-second heartbeat", c.MaxAgeMs)
	}
	off := false
	c = OdometryConfig{Enabled: &off}
	if c.on() {
		t.Error("enabled:false left odometry on")
	}
}

// mappingTraits is a cartographer with no network: the wheels are whatever the
// test says they are.
func mappingTraits(wheels func() (wheelSample, wheelSample, error)) *Traits {
	cfg := CartographerConfig{WidthMetres: 40, HeightMetres: 40, Resolution: 0.05,
		MatchRangeMetres: 10, MinTravelMetres: 0.05, MinTurnDegrees: 5}
	applyDefaults(&cfg)
	tr := &Traits{
		cfg:        cfg,
		g:          newGrid(cfg.WidthMetres, cfg.HeightMetres, cfg.Resolution),
		odo:        newOdometer(cfg.Odometry),
		readWheels: wheels,
	}
	tr.g.matchRange = cfg.MatchRangeMetres
	return tr
}

func scanAt(p pose, at time.Time) *forms.ScanA_v1a {
	a, d, v := sweepFrom(p, 200, 200)
	return &forms.ScanA_v1a{Angles: a, Distances: d, Valid: v, Timestamp: at}
}

// Down a straight stretch of corridor the view cannot say how far the vehicle
// has come. With the wheels it follows the vehicle; without them it refuses to
// map rather than guess. The wheel counters start at an arbitrary value, as
// they would on a loader that has been running: only their change may matter.
func TestTheWheelsCarryTheMapDownACorridor(t *testing.T) {
	const step = 0.07                    // metres per sweep
	var left, right float64 = 57.3, 57.3 // meters, from wherever the loader started
	wheels := func() (wheelSample, wheelSample, error) {
		now := time.Now()
		return wheelSample{left, now}, wheelSample{right, now}, nil
	}
	withWheels := mappingTraits(wheels)
	blind := mappingTraits(func() (wheelSample, wheelSample, error) {
		return wheelSample{}, wheelSample{}, errors.New("no loader")
	})

	truth := pose{x: 2}
	start := time.Now()
	for i := 0; i <= 30; i++ {
		at := start.Add(time.Duration(i) * 200 * time.Millisecond)
		withWheels.consume(scanAt(truth, at))
		blind.consume(scanAt(truth, at))

		truth.x += step
		left += step
		right += step
	}
	driven := 30 * step

	// The map's origin is where the first sweep was taken, so the estimate
	// should read the distance driven.
	got := withWheels.at
	if e := math.Abs(got.x - driven); e > 0.10 {
		t.Errorf("with wheels: at x=%.3f after driving %.2f m (error %.3f)", got.x, driven, e)
	}
	if math.Abs(got.y) > 0.10 || math.Abs(got.theta) > 3*math.Pi/180 {
		t.Errorf("with wheels: drifted to y=%.3f heading=%.1f°", got.y, got.theta*180/math.Pi)
	}
	if !withWheels.usingOdometry {
		t.Error("the odometry was never used")
	}

	if moved := blind.at.x; moved > 0.5*driven {
		t.Errorf("without wheels the estimate moved %.2f of %.2f m down a corridor that cannot show it", moved, driven)
	}
	if blind.degenerate == 0 {
		t.Error("without wheels no sweep was reported as unplaceable")
	}
	t.Logf("with wheels: x=%.3f (driven %.3f); without: x=%.3f, %d sweeps refused",
		got.x, driven, blind.at.x, blind.degenerate)
}

// A right wheel that reports a little short makes the wheels believe in a
// steady right turn: on the Artitrax five millimetres of tyre was a third of a
// degree every metre. Down a corridor the walls know better, and with
// headingFromWalls the map must keep its heading while the wheels drift.
func TestWallsHoldTheHeadingAgainstUnevenWheels(t *testing.T) {
	drive := func(fromWalls bool) float64 {
		const step = 0.07
		var left, right float64 = 57.3, 57.3
		tr := mappingTraits(func() (wheelSample, wheelSample, error) {
			now := time.Now()
			return wheelSample{left, now}, wheelSample{right, now}, nil
		})
		tr.cfg.HeadingFromWalls = &fromWalls
		truth := pose{x: 2}
		start := time.Now()
		for i := 0; i <= 30; i++ {
			tr.consume(scanAt(truth, start.Add(time.Duration(i)*200*time.Millisecond)))
			truth.x += step
			left += step
			right += step * 0.98 // the right wheel reports 2 % short
		}
		return math.Abs(wrapAngle(tr.at.theta)) * 180 / math.Pi
	}
	on, off := drive(true), drive(false)
	t.Logf("heading error after 2.1 m: %.2f° from the walls, %.2f° from the wheels alone", on, off)
	if on > 1 {
		t.Errorf("with the walls the heading drifted %.2f°, want <= 1", on)
	}
	if off < on+1 {
		t.Errorf("without the walls the heading drifted only %.2f°; the test does not exercise the fix", off)
	}
}
// Down a corridor the walls fix the position across it, though not along it.
// A vehicle that has drifted sideways — as a degree of heading error does
// over a few metres of wheels — is put back between the walls by the next
// sweep, with crossTrackFromWalls; without it the drift stays, and a corridor
// driven twice is drawn twice.
func TestTheWallsHoldThePositionAcrossTheCorridor(t *testing.T) {
	drive := func(fromWalls bool) (across, along float64) {
		const step = 0.07
		var left, right float64 = 57.3, 57.3
		tr := mappingTraits(func() (wheelSample, wheelSample, error) {
			now := time.Now()
			return wheelSample{left, now}, wheelSample{right, now}, nil
		})
		tr.cfg.CrossTrackFromWalls = &fromWalls
		truth := pose{x: 2}
		start := time.Now()
		for i := 0; i <= 15; i++ {
			if i == 10 {
				tr.at.y += 0.15 // drifted 15 cm to the left
			}
			tr.consume(scanAt(truth, start.Add(time.Duration(i)*200*time.Millisecond)))
			truth.x += step
			left += step
			right += step
		}
		// The map's origin is the first sweep's pose, (2, 0).
		driven := truth.x - step - 2
		return tr.at.y, tr.at.x - driven
	}
	onAcross, onAlong := drive(true)
	offAcross, offAlong := drive(false)
	t.Logf("15 cm of sideways drift, 5 sweeps later: %.3f m from the walls, %.3f m without; along, %.3f and %.3f m", onAcross, offAcross, onAlong, offAlong)
	if math.Abs(onAcross) > 0.03 {
		t.Errorf("with the walls the vehicle is still %.3f m to the side", onAcross)
	}
	// Along the corridor both are a step short: the first wheel reading is only
	// a baseline. Taking the position across it must not move it along it.
	if math.Abs(onAlong-offAlong) > 0.02 {
		t.Errorf("taking the position across the corridor moved it %.3f m along it", onAlong-offAlong)
	}
	if math.Abs(offAcross) < 0.1 {
		t.Errorf("without the walls the drift was only %.3f m; the test does not exercise the fix", offAcross)
	}
}

// The axis of the test corridor, which runs along x, is found to a degree and
// a half, at the match's peak, where only the side walls are in range.
func TestTheCorridorAxisIsFound(t *testing.T) {
	g := newGrid(50, 50, 0.05)
	g.matchRange = 4
	for x := 10.0; x <= 18; x += 0.1 {
		a, d, v := sweepFrom(pose{x: x}, 360, 359)
		g.integrate(pose{x: x}, a, d, v)
	}
	for _, theta := range []float64{0, 0.2, -0.3} {
		p := pose{15, 0.1, theta}
		a, d, v := sweepFrom(p, 360, 359)
		m := g.match(p, a, d, v, defaultSearch())
		axis, ok := g.corridorAxis(m.at, m.score, a, d, v)
		if !ok {
			t.Fatalf("heading %.1f: no axis found", theta)
		}
		if e := math.Abs(wrapAngle(2*axis)) / 2; e > 1.5*degree {
			t.Errorf("heading %.1f: axis %.2f°, want 0 ± 1.5°", theta, axis/degree)
		}
	}
}

// slowTraits is mappingTraits with the vehicle's thresholds: a sweep is drawn
// once the vehicle has moved 0.1 m or turned 5°.
func slowTraits(left, right *float64) *Traits {
	tr := mappingTraits(func() (wheelSample, wheelSample, error) {
		now := time.Now()
		return wheelSample{*left, now}, wheelSample{*right, now}, nil
	})
	tr.cfg.MinTravelMetres, tr.cfg.MinTurnDegrees = 0.1, 5
	return tr
}

// At a quarter of a metre a second a sweep at 5 Hz is 5 cm on from the last:
// never 0.1 m from the sweep before it, but 0.1 m from the last sweep drawn
// every other sweep. Measured from the sweep before, as until 30 November,
// only the first sweep of the drive was drawn.
func TestASlowDriveIsStillDrawn(t *testing.T) {
	const step = 0.05
	left, right := 57.3, 57.3
	tr := slowTraits(&left, &right)
	truth := pose{x: 2}
	start := time.Now()
	for i := 0; i <= 40; i++ {
		tr.consume(scanAt(truth, start.Add(time.Duration(i)*200*time.Millisecond)))
		truth.x += step
		left += step
		right += step
	}
	t.Logf("%d of 41 sweeps drawn over 2 m at 5 cm a sweep; the estimate at x=%.3f", tr.integrated, tr.at.x)
	// Two steps of 5 cm come to a hair under 0.1 m as often as not, and then
	// the third is drawn: every second or third sweep, 14 to 21 of them.
	if tr.integrated < 14 || tr.integrated > 21 {
		t.Errorf("%d sweeps drawn over 2 m; want one every 0.1 to 0.15 m, 14 to 21", tr.integrated)
	}
	if math.Abs(tr.at.x-2) > 0.1 {
		t.Errorf("the estimate is at x=%.3f after driving 2 m", tr.at.x)
	}
}

// Turning on the spot at 2.4° a sweep, a sweep is drawn every third, when the
// turn since the last drawn reaches 5°.
func TestASlowTurnIsStillDrawn(t *testing.T) {
	const turn = 2.4 * math.Pi / 180
	left, right := 57.3, 57.3
	tr := slowTraits(&left, &right)
	truth := pose{x: 2}
	start := time.Now()
	half := tr.cfg.Odometry.Track / 2 * turn
	for i := 0; i <= 40; i++ {
		tr.consume(scanAt(truth, start.Add(time.Duration(i)*200*time.Millisecond)))
		truth.theta += turn
		left -= half
		right += half
	}
	t.Logf("%d of 41 sweeps drawn turning 96° at 2.4° a sweep", tr.integrated)
	if tr.integrated < 12 || tr.integrated > 16 {
		t.Errorf("%d sweeps drawn turning 96°; want one every 5°, about 14", tr.integrated)
	}
}

// Standing still, nothing more is drawn after the first sweep, however long
// the vehicle stands: the reason for the thresholds at all.
func TestStandingStillDrawsOnce(t *testing.T) {
	left, right := 57.3, 57.3
	tr := slowTraits(&left, &right)
	start := time.Now()
	for i := 0; i < 50; i++ {
		tr.consume(scanAt(pose{x: 2}, start.Add(time.Duration(i)*200*time.Millisecond)))
	}
	if tr.integrated != 1 {
		t.Errorf("%d sweeps drawn standing still", tr.integrated)
	}
}

// closedCorridor replaces the test walls, for one test, with a corridor 3 m
// wide and 40 m long with a wall across each end.
func closedCorridor(t *testing.T) {
	t.Helper()
	saved := testWalls
	t.Cleanup(func() { testWalls = saved })
	testWalls = []wall{{0, -1.5, 40, -1.5}, {0, 1.5, 40, 1.5}, {0, -1.5, 0, 1.5}, {40, -1.5, 40, 1.5}}
}

// sweepTo40 is a full turn, a return a degree, out to the 40 m the vigie
// keeps.
func sweepTo40(p pose, at time.Time) *forms.ScanA_v1a {
	sw := sweep360(p, at)
	for i, d := range sw.Distances {
		if d > 40 {
			sw.Valid[i] = false
		}
	}
	return sw
}

// Down a corridor the walls near by cannot say how far along it the vehicle
// is, and with wheels that read 10 % short the map's corridor comes out short
// by as much, as two did on 1 December. Measured against the end walls in
// range, the wheels' scale comes out 1/0.9, and the distance is the lidar's.
func TestTheEndWallsSetTheWheelsScale(t *testing.T) {
	closedCorridor(t)
	drive := func(alongRange float64) (estimate, truth float64, fromFar int, scale float64) {
		const step = 0.07
		left, right := 57.3, 57.3
		tr := mappingTraits(func() (wheelSample, wheelSample, error) {
			now := time.Now()
			return wheelSample{left, now}, wheelSample{right, now}, nil
		})
		tr.cfg.AlongRangeMetres = alongRange
		p := pose{x: 2}
		start := time.Now()
		for i := 0; p.x < 32; i++ {
			tr.consume(sweepTo40(p, start.Add(time.Duration(i)*200*time.Millisecond)))
			p.x += step
			left += 0.9 * step // the wheels read 10 % short
			right += 0.9 * step
		}
		return tr.at.x + 2, p.x - step, tr.wheels.updates, tr.wheels.factor() // the map's origin is the first sweep, at x=2
	}
	wheelsAt, truth, _, _ := drive(-1)
	farAt, _, used, scale := drive(35)
	t.Logf("after %.1f m: the wheels alone put the vehicle at x=%.2f, %.2f m short; scaled against the end walls at x=%.2f, %.2f m out (%d stretches measured, scale %.3f)",
		truth-2, wheelsAt, truth-wheelsAt, farAt, farAt-truth, used, scale)
	if truth-wheelsAt < 1.5 {
		t.Fatalf("the wheels alone came only %.2f m short: the test does not exercise the fix", truth-wheelsAt)
	}
	if math.Abs(farAt-truth) > 0.4 {
		t.Errorf("with the wheels scaled the vehicle is %.2f m from where it is", farAt-truth)
	}
	if math.Abs(scale-1/0.9) > 0.02 {
		t.Errorf("the wheels' scale came out %.3f; they read 0.9 of the distance, so want %.3f", scale, 1/0.9)
	}
}

// Wheels that read true are left as they are: down the same corridor the scale
// stays at 1 and the position with the truth.
func TestTrueWheelsKeepTheirScale(t *testing.T) {
	closedCorridor(t)
	const step = 0.07
	left, right := 57.3, 57.3
	tr := mappingTraits(func() (wheelSample, wheelSample, error) {
		now := time.Now()
		return wheelSample{left, now}, wheelSample{right, now}, nil
	})
	p := pose{x: 2}
	start := time.Now()
	for i := 0; p.x < 20; i++ {
		tr.consume(sweepTo40(p, start.Add(time.Duration(i)*200*time.Millisecond)))
		p.x += step
		left += step
		right += step
	}
	if f := tr.wheels.factor(); math.Abs(f-1) > 0.01 || tr.wheels.updates == 0 {
		t.Errorf("true wheels were scaled by %.3f after %d stretches", f, tr.wheels.updates)
	}
	if e := tr.at.x + 2 - (p.x - step); math.Abs(e) > 0.1 {
		t.Errorf("true wheels, scaled, put the vehicle %.2f m out", e)
	}
}

// A step that is not what the wheels predict — someone walking into the
// lane, a door swinging open — is not measured: it ends the stretch, and
// the scale is what the steps either side of it say.
func TestAJumpInTheLaneIsNotMeasured(t *testing.T) {
	var w wheelScale
	ahead, behind := 30.0, 5.0
	w.observe(0, 0, ahead, behind)
	for k := 0; k < 60; k++ {
		ahead, behind = ahead-0.05, behind+0.05 // 5 cm a sweep, by the lidar
		a := ahead
		if k == 20 {
			a = 3 // someone in the lane
		}
		w.observe(0, 0.045, a, behind) // the wheels say 4.5 cm
	}
	if math.Abs(w.factor()-0.05/0.045) > 0.01 {
		t.Errorf("scale %.3f, want %.3f", w.factor(), 0.05/0.045)
	}
	// Turned round, the same corridor: the stretch carries on.
	if w.observe(math.Pi, -0.045, behind+0.05, ahead-0.05); w.axis != 0 {
		t.Errorf("the axis found the other way round started a new stretch at %.2f rad", w.axis)
	}
}

// The same corridor driven with the slight wobble a real vehicle has, a third
// of a degree either way: the walls' heading, found in half-degree steps,
// flips between sweeps. On 1 December the wheels' scale was measured only
// two minutes into the drive, after the first two corridors had been driven
// on the wheels alone, 3.5 m short; a stretch had ended at every flip.
func TestAWobbleDoesNotStopTheScaleBeingMeasured(t *testing.T) {
	closedCorridor(t)
	const step = 0.07
	left, right := 57.3, 57.3
	tr := mappingTraits(func() (wheelSample, wheelSample, error) {
		now := time.Now()
		return wheelSample{left, now}, wheelSample{right, now}, nil
	})
	p := pose{x: 2}
	start := time.Now()
	for i := 0; p.x < 32; i++ {
		p.theta = 0.35 * degree * math.Sin(0.9*float64(i))
		tr.consume(sweepTo40(p, start.Add(time.Duration(i)*200*time.Millisecond)))
		p.x += step
		left += 0.9 * step
		right += 0.9 * step
	}
	e := tr.at.x + 2 - (p.x - step)
	t.Logf("wobbling: %d stretches measured, scale %.3f, the vehicle %.2f m out after 30 m", tr.wheels.updates, tr.wheels.factor(), e)
	if tr.wheels.updates < 8 {
		t.Errorf("only %d stretches measured in 30 m of straight corridor", tr.wheels.updates)
	}
	if math.Abs(e) > 0.4 {
		t.Errorf("the vehicle is %.2f m from where it is", e)
	}
}
