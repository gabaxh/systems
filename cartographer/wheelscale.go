/*******************************************************************************
 * Copyright (c) 2026 Synecdoque
 *
 * The software is licensed under the MIT License. See the LICENSE file in this
 * repository for details.
 *
 * Contributors:
 *   Gabriel Axheim Gustafsson, Luleå - initial implementation
 ***************************************************************************SDG*/

package main

import (
	"math"
	"sort"
)

// The wheels' scale, measured with the lidar against the end walls of the
// corridors the vehicle drives down.
//
// Down a corridor the walls near by say nothing about how far along it the
// vehicle is, so that is the wheels', and the map's corridors are as long as
// the wheels say. On 1 December two corridors of 43.2 m, wall to wall, came
// out 37.9 m and 40.1 m: the left front wheel read 6 to 12 % short, by more on
// one floor than the other.
//
// Matching the far returns against the map does not mend it. The end walls
// in the map were drawn from the same short-reading poses, one after another,
// and smeared over a metre: the match follows the drift it should correct.
// Tried down a simulated 40 m corridor with wheels 10 % short, it took the
// error from 2.8 m to 2.1 m and no further.
//
// The range to a wall does mend it, without the map. A ray in one direction,
// from a sensor moved along that direction, meets a fixed wall exactly as
// much nearer or further as the sensor moved, whatever the wall's angle. A
// vehicle moves along its heading, so the returns along it, ahead and behind,
// say how far it went in the lidar's metres, down a corridor or anywhere a
// wall is in range. Set beside the wheels' distance for the same stretch,
// that is the wheels' scale, and it is applied to everything the wheels say.
// It is kept up to date, a stretch at a time, so that it follows the floor.
// Measured only down corridors, it began only where the matcher stopped
// fixing the position itself, 10 m from the start wall, by when the test's
// error was a metre already, and it never undoes what went before.

// laneWidth is how far off the axis line through the sensor a return may land
// and still be taken for the end wall: a corridor 2 m wide or more keeps its
// end wall's middle a metre clear of its side walls.
const laneWidth = 0.6

// Measuring the scale: how far the wheels must have gone in one stretch
// before it counts, how much of the new value each stretch takes, the range
// the scale may take, and how far a step may differ from what the wheels
// predict before the stretch is abandoned (something stepped into the lane,
// or it moved to another wall).
const (
	scaleStretchMetres = 2.0
	scaleBlend         = 0.3
	minWheelScale      = 0.7
	maxWheelScale      = 1.4
	stepSlackMetres    = 0.05
	stepSlackFraction  = 0.3
	// maxRangingTurn is how far the vehicle may turn between two sweeps, by
	// the odometry's own account, and still be going straight enough to
	// measure along: a degree at 5 Hz is 5°/s. maxStretchTurn is how far its
	// heading may stray from where the stretch began before a new one is
	// begun along the new heading.
	//
	// By the odometry's account, the gyro's or the wheels', and not the
	// front end's: down a corridor the front end's heading is the walls',
	// found in half-degree steps, and it flips by a step between sweeps as
	// often as not. Judged by it, on 1 December a stretch ended at every
	// flip, and the first was measured two minutes into the drive.
	maxRangingTurn = 1 * math.Pi / 180
	maxStretchTurn = 3 * math.Pi / 180
)

// wheelScale is what the wheels' distance is multiplied by, and the stretch of
// corridor it is being measured over.
type wheelScale struct {
	scale   float64
	updates int // stretches measured

	have          bool
	axis          float64 // the corridor's direction, which "ahead" is along
	ahead, behind float64 // the end walls' range at the last sweep, 0 if none
	lidar, wheels float64 // the stretch so far: how far each says
}

func newWheelScale() wheelScale { return wheelScale{scale: 1} }

// laneRanges is how far along axis the walls are from p, ahead and behind:
// the median, over the returns within laneWidth of the axis line through p and
// at most far away, of how far along the axis each lands. 0 where there is
// none.
func laneRanges(p pose, axis float64, angles, distances []float64, valid []bool, far float64) (ahead, behind float64) {
	var fwd, back []float64
	for i := range angles {
		if i >= len(valid) || i >= len(distances) || !valid[i] || distances[i] > far {
			continue
		}
		off := wrapAngle(p.theta + angles[i]*math.Pi/180 - axis)
		along, across := distances[i]*math.Cos(off), distances[i]*math.Sin(off)
		if math.Abs(across) > laneWidth || math.Abs(along) < 0.5 {
			continue
		}
		if along > 0 {
			fwd = append(fwd, along)
		} else {
			back = append(back, -along)
		}
	}
	return median(fwd), median(back)
}

func median(v []float64) float64 {
	if len(v) == 0 {
		return 0
	}
	sort.Float64s(v)
	return v[len(v)/2]
}

// laneAxis is the direction to measure along for a vehicle heading heading:
// the stretch's own, while the heading stays within maxStretchTurn of it,
// so that a heading that wobbles does not re-aim the lane every sweep; and
// the heading itself, to begin a new stretch, once it has strayed further.
func (w *wheelScale) laneAxis(heading float64) float64 {
	if w.have {
		d := math.Abs(wrapAngle(heading - w.axis))
		if math.Min(d, math.Pi-d) <= maxStretchTurn {
			return w.axis
		}
	}
	return heading
}

// observe is one sweep of a vehicle going straight along axis: the wheels
// went rawAlong metres along it since the last sweep, unscaled, and the walls
// are now ahead and behind (laneRanges). It says whether the scale was
// updated.
func (w *wheelScale) observe(axis, rawAlong, ahead, behind float64) bool {
	w.scale = w.factor()
	turned := math.Abs(wrapAngle(axis - w.axis))
	if !w.have || math.Min(turned, math.Pi-turned) > maxStretchTurn {
		*w = wheelScale{scale: w.scale, updates: w.updates, have: true, axis: axis, ahead: ahead, behind: behind}
		return false
	}
	if math.Abs(wrapAngle(axis-w.axis)) > math.Pi/2 {
		// The same corridor, its axis found the other way round.
		ahead, behind, rawAlong = behind, ahead, -rawAlong
		axis = w.axis
	}
	// What the lidar says the vehicle moved: the walls ahead nearer, the
	// walls behind further, by as much as it went. Each counts only if it
	// is about what the wheels predict.
	predicted := w.scale * rawAlong
	slack := stepSlackMetres + stepSlackFraction*math.Abs(rawAlong)
	var sum float64
	n := 0
	if w.ahead > 0 && ahead > 0 {
		if d := w.ahead - ahead; math.Abs(d-predicted) <= slack {
			sum, n = sum+d, n+1
		}
	}
	if w.behind > 0 && behind > 0 {
		if d := behind - w.behind; math.Abs(d-predicted) <= slack {
			sum, n = sum+d, n+1
		}
	}
	w.axis, w.ahead, w.behind = axis, ahead, behind
	if n == 0 {
		// Nothing to measure this step with: start the stretch again.
		w.lidar, w.wheels = 0, 0
		return false
	}
	w.lidar += sum / float64(n)
	w.wheels += rawAlong
	if math.Abs(w.wheels) < scaleStretchMetres {
		return false
	}
	k := w.lidar / w.wheels
	w.lidar, w.wheels = 0, 0
	if k < minWheelScale || k > maxWheelScale {
		return false
	}
	if w.updates == 0 {
		w.scale = k // the first stretch measured: nothing better to blend with
	} else {
		w.scale += scaleBlend * (k - w.scale)
	}
	w.updates++
	return true
}

// factor is what the wheels' distance is multiplied by now: 1 until a stretch
// has been measured.
func (w *wheelScale) factor() float64 {
	if w.scale == 0 {
		return 1
	}
	return w.scale
}
