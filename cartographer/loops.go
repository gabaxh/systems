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

// Finding a loop, and believing it.
//
// For each new keyframe, the older keyframes that could be the same place are
// tried: far enough back along the path that the front end has long since
// stopped matching against them, and near enough by the current estimate that
// the drift could explain the difference. The keyframe's sweep is matched
// against a submap drawn from the candidate and its neighbours, in the
// candidate's own frame; a match against the whole grid would find the
// doubled wall the loop is meant to remove.
//
// Then the match has to be believed, and most of this file is about that. A
// wrong loop is the most dangerous thing in the design: corridors and the
// doors along them repeat, and a convincing match in the wrong place folds
// the map. So a match must score well, must fix at least two directions, must
// be found again from the next keyframe with the same correction, and must
// agree with the rest of the graph once it is in it. See
// loop_closure_proposal_2026-11-05.md, section 3.4 and section 4.

import (
	"bufio"
	"context"
	"fmt"
	"log"
	"math"
	"os"
	"sort"
	"sync"
	"time"
)

// loopMatch is one match of keyframe j against the submap around keyframe i.
type loopMatch struct {
	i, j int

	// prior is where the estimate puts j in i's frame; z is where the match
	// does.
	prior, z pose

	// info is the match's information in the frame of the edge's residual;
	// infoGrid the same in i's frame, as the search measured it.
	info, infoGrid mat3
	seen           int

	// score is the likelihood under each valid return within matchRange, on
	// average: 1 for every return exactly on a wall.
	score float64

	accepted bool
}

// correction is where the match says keyframe j is, in the map frame, as a
// change to where the estimate has it: applied to any pose near j, it moves it
// the way the match would.
func (lm loopMatch) correction(frames []keyframe) pose {
	at := compose(frames[lm.i].pose, lm.z)
	return compose(at, inverse(frames[lm.j].pose))
}

// closer is the loop closure's state: the loops it has accepted, and the
// matches it is waiting to see confirmed. It is the loop goroutine's alone.
type closer struct {
	cfg        LoopConfig
	matchRange float64
	resolution float64

	loops   []edge
	streak  []loopMatch
	done    int // keyframes considered so far
	skipped int // keyframes skipped because the closer fell behind
	log     *loopLog

	// now stamps the log; a field so that tests need no clock.
	now func() time.Time
}

func newCloser(cfg LoopConfig, matchRange, resolution float64) *closer {
	return &closer{cfg: cfg, matchRange: matchRange, resolution: resolution, now: time.Now}
}

// closure is what accepting a loop decided: the keyframe poses after
// optimising, and the loop edges that were new.
type closure struct {
	nodes  []pose
	added  []loopMatch
	moved  float64 // the furthest any keyframe moved, in metres
	turned float64 // the most any keyframe turned, in radians
}

// candidate is an older keyframe j could be a return to, and how far either
// way j's match against it is searched.
type candidate struct {
	i     int
	reach float64
}

// candidates are the keyframes j could be a return to, nearest first: at
// least MinGapMetres back along the path, and within SearchRadiusMetres +
// DriftFraction × the path between the two by the map. Each comes with its
// window: from the graph's uncertainty between the two (see window), or with
// SearchSigmas negative from the path since the last loop (pathReach).
//
// Which keyframes are tried is by the path in both cases. Taking them from the
// uncertainty too, within SearchRadiusMetres plus the window, was tried: round
// the ring of loops_test.go, where the wheels' noise model is thirty times the
// drift, the window is at its 4 m cap, keyframes 5 m short of the start were
// tried, and the loop closed early on their partial overlap, at 0.64 and 0.70
// against 0.81. A tenth of the redrawn walls came out further than 10 cm from
// a real one (TestClosingTheRingRedrawsTheMap, 86 % against 97 %).
func (c *closer) candidates(m *memory, j int) []candidate {
	fj := m.frames[j]
	type near struct {
		i int
		d float64
	}
	var found []near
	for i := 0; i < j; i++ {
		fi := m.frames[i]
		gap := fj.path - fi.path
		if gap < c.cfg.MinGapMetres {
			break // the keyframes after it are nearer along the path still
		}
		d := math.Hypot(fj.pose.x-fi.pose.x, fj.pose.y-fi.pose.y)
		if d <= c.cfg.SearchRadiusMetres+c.cfg.DriftFraction*gap {
			found = append(found, near{i, d})
		}
	}
	sort.Slice(found, func(a, b int) bool { return found[a].d < found[b].d })
	if len(found) > c.cfg.MaxCandidates {
		found = found[:c.cfg.MaxCandidates]
	}
	if len(found) == 0 {
		return nil
	}

	var mg *marginals
	if c.cfg.SearchSigmas > 0 {
		// A graph that cannot be solved, which with the floors in
		// stepCovariance does not happen, falls back on the path.
		mg, _ = m.graph(c.loops).marginals()
	}
	out := make([]candidate, len(found))
	for k, f := range found {
		out[k].i = f.i
		if mg != nil {
			out[k].reach = c.window(mg.relative(f.i, j))
		} else {
			out[k].reach = c.pathReach(m, j)
		}
	}
	return out
}

// window is how far either way a match is searched, given the covariance of
// where it is looked for: SearchSigmas standard deviations along the
// direction the position is least sure in, at least the search's own range
// and at most MaxSearchMetres.
func (c *closer) window(cov mat3) float64 {
	// The larger eigenvalue of the position block.
	a, b, d := cov[0][0], cov[0][1], cov[1][1]
	top := (a+d)/2 + math.Sqrt(((a-d)/2)*((a-d)/2)+b*b)
	sigma := math.Sqrt(math.Max(top, 0))
	return math.Max(c.cfg.Search.SearchRange, math.Min(c.cfg.SearchSigmas*sigma, c.cfg.MaxSearchMetres))
}

// submap draws keyframe i and its neighbours into a grid in i's frame. Only
// neighbours far enough back along the path from j are drawn: one close to j
// would be the front end's own recent past, and the match would be against
// itself.
func (c *closer) submap(m *memory, i, j int) *grid {
	g := newGrid(c.cfg.SubmapMetres, c.cfg.SubmapMetres, c.resolution)
	g.matchRange = c.matchRange
	g.dropPastEdge = true // see grid.dropPastEdge
	origin := inverse(m.frames[i].pose)
	from, to := i-c.cfg.SubmapKeyframes, i+c.cfg.SubmapKeyframes
	if from < 0 {
		from = 0
	}
	if to >= len(m.frames) {
		to = len(m.frames) - 1
	}
	limit := m.frames[j].path - c.cfg.MinGapMetres/2
	for k := from; k <= to; k++ {
		if m.frames[k].path > limit {
			to = k - 1
			break
		}
		f := m.frames[k]
		f.sweep.draw(g, compose(origin, f.pose))
	}
	for _, s := range m.sweepsOf(from, to) {
		s.draw(g, compose(origin, m.sweepPose(s)))
	}
	return g
}

// float64s is the sweep in the form the grid works in.
func (s storedSweep) float64s() ([]float64, []float64, []bool) {
	a := make([]float64, len(s.angles))
	d := make([]float64, len(s.distances))
	for k := range s.angles {
		a[k] = float64(s.angles[k])
	}
	for k := range s.distances {
		d[k] = float64(s.distances[k])
	}
	return a, d, s.valid
}

// match tries keyframe j against the submap around keyframe i, reach metres
// either way of where the estimate puts it.
func (c *closer) match(m *memory, i, j int, reach float64) loopMatch {
	g := c.submap(m, i, j)
	prior := compose(inverse(m.frames[i].pose), m.frames[j].pose)
	a, d, v := m.frames[j].sweep.float64s()
	var res matchResult
	var info mat3
	var seen int
	if reach > c.cfg.Search.SearchRange {
		// A wide, coarse pass over the whole reach, and the usual search
		// round each of its best peaks: the usual window is what the number
		// of directions a match fixes is judged against, so it stays as it is.
		res.score = math.Inf(-1)
		for _, p := range g.widePeaks(prior, a, d, v, reach, c.cfg.Search) {
			if r, in, s := g.matchSampled(p, a, d, v, c.cfg.Search); r.score > res.score {
				res, info, seen = r, in, s
			}
		}
	} else {
		res, info, seen = g.matchSampled(prior, a, d, v, c.cfg.Search)
	}

	returns := 0
	for k := range v {
		if v[k] && (c.matchRange <= 0 || d[k] <= c.matchRange) {
			returns++
		}
	}
	z := res.at
	if seen > 0 && seen < 3 {
		raw := info
		info = headingOnly(raw)
		if seen == 2 && c.cfg.corridorCrossTrack() {
			if axis, ok := g.corridorAxis(res.at, res.score, a, d, v); ok {
				z, info = acrossCorridor(prior, res.at, axis, raw)
			}
		}
	}
	lm := loopMatch{i: i, j: j, prior: prior, z: z, infoGrid: info, seen: seen}
	if returns > 0 {
		lm.score = res.score / float64(returns)
	}
	lm.info = edgeInformation(info, z.theta)
	return lm
}

// acrossCorridor is a corridor match as the graph should have it: the
// heading and the position across the corridor from the match, the position
// along it from the estimate, prior. axis is the corridor's direction in i's
// frame, as corridorAxis finds it on the submap; info the match's
// information.
//
// The position across a corridor is what a second pass down it needs. On the
// drive of 6 November, driven three times down the same corridor, the matches
// kept saying the vehicle was 0.2 to 0.5 m to one side, consistently against
// every old keyframe, while headingOnly threw it away; the pass came out
// beside the first, and each wall twice.
//
// headingOnly exists because the first version leaked the meaningless
// position along the corridor into the position across it, through a free
// direction found a few degrees off the axis. Two things stop that here. The
// position along the axis is the estimate's, so there is nothing along it to
// leak. And the axis is the submap's own — the direction in which the score
// does not fall — to within a degree, not read off the coarse search's
// samples.
func acrossCorridor(prior, at pose, axis float64, info mat3) (pose, mat3) {
	ux, uy := math.Cos(axis), math.Sin(axis)
	along := (prior.x-at.x)*ux + (prior.y-at.y)*uy
	z := pose{at.x + along*ux, at.y + along*uy, at.theta}
	// The information across the corridor and in heading, and none along it:
	// Q Ω Q, with Q the projection onto the across direction and the heading.
	px, py := -uy, ux
	q := mat3{{px * px, px * py, 0}, {py * px, py * py, 0}, {0, 0, 1}}
	return z, q.mul(info).mul(q)
}

// headingOnly keeps, of a match that does not fix all three directions, only
// what it says about the heading.
//
// The first version kept everything but the direction the view does not fix,
// which is right in theory and went wrong on the first real drive replayed
// through it. In a corridor that direction is found from the coarse pass read
// loosely, and comes out a few degrees off the corridor's axis — (0.99, 0.11,
// −0.07) where it should be (1, 0, 0). The match's position along the corridor
// is meaningless, anywhere in the window; through that tilt, 1.26 m of it
// became a 0.22 m and 1° correction across the corridor that nothing had
// measured, and the optimiser bent the loop to meet it and moved the vehicle
// 1.3 m along the corridor, from 0.14 m out to 1.2 m.
//
// The heading is what a corridor fixes beyond doubt — turn a sweep a few
// degrees and its long walls leave the map — and on its own it cannot carry
// the along-corridor error anywhere. So that is what is kept: the heading's
// information with the position left free, 1/(Ω⁺)θθ from the
// pseudo-inverse over the directions the view fixes.
func headingOnly(info mat3) mat3 {
	values, vectors := info.eigen()
	top := math.Max(values[0], math.Max(values[1], values[2]))
	var varTheta float64
	for e, lambda := range values {
		if lambda > 1e-9*top {
			varTheta += vectors[2][e] * vectors[2][e] / lambda
		}
	}
	if varTheta <= 0 {
		return mat3{}
	}
	return diag3(0, 0, 1/varTheta)
}

// edgeInformation turns a match's information from the frame it was searched
// in — offsets of j's pose in i's frame — to the frame of the edge's residual,
// e = t2v(z⁻¹ ∘ (x_i⁻¹ ∘ x_j)), whose position part is the offset turned by
// −θ_z. With e = Q·d for Q = diag(R(−θ_z), 1), dᵀ Ω d = eᵀ (Q Ω Qᵀ) e.
func edgeInformation(grid mat3, thetaZ float64) mat3 {
	c, s := math.Cos(thetaZ), math.Sin(thetaZ)
	q := mat3{{c, s, 0}, {-s, c, 0}, {0, 0, 1}}
	return q.mul(grid).mul(q.transpose())
}

// believable is the gate a single match must pass before it counts at all. A
// corridor match, which fixes two directions, must score MinCorridorScore: it
// has an alias a corridor's width to the side, and the alias scores about as
// much as half the walls do.
func (c *closer) believable(lm loopMatch) bool {
	switch {
	case lm.seen >= 3:
		return lm.score >= c.cfg.MinScore
	case lm.seen == 2:
		return lm.score >= math.Max(c.cfg.MinScore, c.cfg.MinCorridorScore)
	}
	return false
}

// pathReach is the window by the path, the rule before 19 November and the
// one with SearchSigmas negative: DriftFraction of the path since the graph
// last pinned the chain — the newest accepted loop at or before j, or the
// start — and at least the search's own range, at most MaxSearchMetres.
//
// It shrinks to the search's own range after any loop, however far the
// vehicle then is from where it was before, and it does not see where the
// uncertainty is: a stretch held by the walls drifts less than one on the
// wheels alone, and a heading error grows into position with the distance
// from where it was made. window, from the graph, sees both.
func (c *closer) pathReach(m *memory, j int) float64 {
	since := m.frames[j].path
	for _, e := range c.loops {
		if e.j <= j && e.j < len(m.frames) {
			since = math.Min(since, m.frames[j].path-m.frames[e.j].path)
		}
	}
	return math.Max(c.cfg.Search.SearchRange, math.Min(c.cfg.DriftFraction*since, c.cfg.MaxSearchMetres))
}

// consistencyTolerance is how closely two matches must agree on the
// correction, in the directions both fix.
const (
	consistentMetres  = 0.20
	consistentRadians = 3 * math.Pi / 180
)

// consistent says whether two matches, from consecutive keyframes, say the
// same thing: applied to b's keyframe, the two corrections must put it in the
// same place, in every direction b's match fixes. Along a corridor b's match
// fixes nothing, so it cannot disagree there either.
func consistent(frames []keyframe, a, b loopMatch) bool {
	target := frames[b.j].pose
	pa := compose(a.correction(frames), target)
	pb := compose(b.correction(frames), target)
	d := [3]float64{pa.x - pb.x, pa.y - pb.y, wrapAngle(pa.theta - pb.theta)}

	// The directions b's match fixes, in the map frame: its information in
	// i's frame, turned by i's heading.
	ci, si := math.Cos(frames[b.i].pose.theta), math.Sin(frames[b.i].pose.theta)
	r := mat3{{ci, -si, 0}, {si, ci, 0}, {0, 0, 1}}
	info := r.mul(b.infoGrid).mul(r.transpose())
	values, vectors := info.eigen()
	top := math.Max(values[0], math.Max(values[1], values[2]))
	var kept [3]float64
	for e, lambda := range values {
		if lambda <= 1e-9*top {
			continue // a direction the view does not fix
		}
		var along float64
		for k := 0; k < 3; k++ {
			along += vectors[k][e] * d[k]
		}
		for k := 0; k < 3; k++ {
			kept[k] += along * vectors[k][e]
		}
	}
	return math.Hypot(kept[0], kept[1]) <= consistentMetres && math.Abs(kept[2]) <= consistentRadians
}

// consider is the loop closure's work for keyframe j: try it against its
// candidates, and if it confirms a loop that the graph accepts, the poses the
// graph puts the keyframes at. m is a snapshot; nothing here changes it.
func (c *closer) consider(m *memory, j int) (closure, bool) {
	var best loopMatch
	found := false
	for _, cand := range c.candidates(m, j) {
		lm := c.match(m, cand.i, j, cand.reach)
		ok := c.believable(lm)
		c.record(m, lm, ok, false, 0)
		if ok && (!found || lm.score > best.score) {
			best, found = lm, true
		}
	}
	if !found {
		c.streak = nil
		return closure{}, false
	}
	if n := len(c.streak); n > 0 {
		last := c.streak[n-1]
		if last.j != j-1 || !consistent(m.frames, last, best) {
			c.streak = nil
		}
	}
	c.streak = append(c.streak, best)
	if len(c.streak) < c.cfg.ConsistentMatches {
		return closure{}, false
	}

	var fresh []loopMatch
	var freshIdx []int
	for k, lm := range c.streak {
		if !lm.accepted {
			fresh = append(fresh, lm)
			freshIdx = append(freshIdx, k)
		}
	}
	if len(fresh) == 0 {
		return closure{}, false
	}
	loops := append([]edge(nil), c.loops...)
	for _, lm := range fresh {
		loops = append(loops, edge{i: lm.i, j: lm.j, z: lm.z, info: lm.info, loop: true})
	}
	g := m.graph(loops)
	first := len(g.edges) - len(fresh)

	// Phase one: the new loops without the kernel, from the headings and
	// positions solved alone, and then judged by their own χ².
	g.optimise(graphOptions{maxIterations: c.cfg.MaxIterations, initialise: true})
	// The χ² each new loop is judged by, and the one the log records: before
	// the kernel, in a graph that had to make room for it. After the kernel a
	// loop the rest disagrees with is weighed down rather than met, and its
	// χ² can come out far above maxChi2 although it passed — which is what
	// made the log of 5 November show accepted loops at 10 and 21.
	judged := make([]float64, len(fresh))
	for k := range fresh {
		chi2 := g.chi2(first + k)
		judged[k] = chi2
		if chi2 > c.cfg.MaxChi2 {
			c.record(m, fresh[k], true, false, chi2)
			log.Printf("cartographer: loop refused, keyframe %d ↔ %d: χ² %.1f with the rest of the map (at most %.1f)",
				fresh[k].j, fresh[k].i, chi2, c.cfg.MaxChi2)
			c.streak = nil
			return closure{}, false
		}
	}
	// A big correction waits for more matches. The streak is kept: the
	// keyframes after may confirm it, or break it.
	if wait, moved, turned := c.waitsForMore(fresh, g.nodes, m.frames); wait {
		log.Printf("cartographer: loop waits, keyframe %d ↔ %d: it would move the map %.2f m and %.1f°; %d of %d matches in a row so far",
			fresh[len(fresh)-1].j, fresh[len(fresh)-1].i, moved, turned*180/math.Pi, len(c.streak), c.cfg.BigCorrectionMatches)
		return closure{}, false
	}
	// Phase two: everything, with the kernel on the loops, from where phase
	// one left it.
	g.optimise(graphOptions{maxIterations: c.cfg.MaxIterations, robust: c.cfg.RobustScale})

	out := closure{nodes: g.nodes, added: fresh}
	for i, p := range g.nodes {
		out.moved = math.Max(out.moved, math.Hypot(p.x-m.frames[i].pose.x, p.y-m.frames[i].pose.y))
		out.turned = math.Max(out.turned, math.Abs(wrapAngle(p.theta-m.frames[i].pose.theta)))
	}
	for k, lm := range fresh {
		c.streak[freshIdx[k]].accepted = true
		c.record(m, lm, true, true, judged[k])
		c.loops = append(c.loops, edge{i: lm.i, j: lm.j, z: lm.z, info: lm.info, loop: true})
	}
	if c.cfg.GraphPath != "" {
		if err := g.writeG2O(c.cfg.GraphPath); err != nil {
			log.Printf("cartographer: writing the pose graph: %v", err)
		}
	}
	return out, true
}

// movedBy is the furthest any keyframe moved from frames to nodes, and the
// most any turned.
func movedBy(nodes []pose, frames []keyframe) (metres, radians float64) {
	for i, p := range nodes {
		metres = math.Max(metres, math.Hypot(p.x-frames[i].pose.x, p.y-frames[i].pose.y))
		radians = math.Max(radians, math.Abs(wrapAngle(p.theta-frames[i].pose.theta)))
	}
	return metres, radians
}

// waitsForMore says whether a closure that would put the keyframes at nodes,
// on the matches fresh, must wait for more of the streak: it would move some
// keyframe BigCorrectionMetres or turn one BigCorrectionDegrees, and fewer
// than BigCorrectionMatches agree in a row. It also says how far the closure
// would move and turn them.
//
// A match that fixes all three directions used to be exempt, as if only a
// corridor could alias. On 18 November one did not: coming along a corridor
// toward a junction, a side opening 4.4 m short of it matched the junction
// itself, scoring 0.67 and 0.68 on two keyframes, fixing all three directions
// both times. It went in at once, moved the vehicle 4.4 m along the corridor
// and turned it 6°, and the corridor the vehicle then turned into was drawn
// 5 m beside itself. The keyframes after it saw the alias fade, and a wait
// of four would have refused it; at a real junction the wait costs a metre
// of driving.
func (c *closer) waitsForMore(fresh []loopMatch, nodes []pose, frames []keyframe) (wait bool, moved, turned float64) {
	moved, turned = movedBy(nodes, frames)
	big := moved >= c.cfg.BigCorrectionMetres || turned >= c.cfg.BigCorrectionDegrees*math.Pi/180
	return big && len(c.streak) < c.cfg.BigCorrectionMatches, moved, turned
}

// loopBacklog is how many keyframes the loop closer may fall behind the front
// end before it skips ahead to the newest. A loop is still found from the
// keyframes after it; one found from keyframes a minute old would be applied
// to a map that has moved on.
const loopBacklog = 20

// closeLoops is the loop closure's goroutine. It takes a snapshot of the
// memory whenever there are keyframes it has not considered, and considers
// them in order, outside the lock, while the front end goes on mapping.
func (t *Traits) closeLoops(ctx context.Context) {
	tick := time.NewTicker(500 * time.Millisecond)
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-tick.C:
		}
		for t.closeBatch() {
			// A closure ended the batch early: go straight on with a fresh
			// snapshot rather than wait for the next tick.
		}
		if c := t.closer; c.log != nil {
			if err := c.log.flush(); err != nil {
				log.Printf("cartographer: writing the loop log: %v", err)
			}
		}
	}
}

// closeBatch takes a snapshot of the memory, if there are keyframes the loop
// closer has not considered, and considers them in order. It returns true when
// a closure ended the batch with keyframes left to consider.
func (t *Traits) closeBatch() bool {
	c := t.closer
	t.mu.RLock()
	var snap *memory
	if len(t.mem.frames) > c.done {
		snap = t.mem.snapshot()
	}
	t.mu.RUnlock()
	if snap == nil {
		return false
	}
	if behind := len(snap.frames) - c.done; behind > loopBacklog {
		c.skipped += behind - 1
		c.done = len(snap.frames) - 1
		c.streak = nil
		log.Printf("cartographer: the loop closer fell %d keyframes behind and skipped them (%d so far)", behind-1, c.skipped)
	}
	start := c.done
	c.done = len(snap.frames)
	for j := start; j < len(snap.frames); j++ {
		if cl, ok := c.consider(snap, j); ok {
			t.loopClosed(snap, cl)
			// The snapshot is stale now: its keyframes are where they were
			// before this closure moved them. Matching the rest of it would
			// find the same offset again and close the same loop again — the
			// 5 November run did, six times over. So stop, and go on from a
			// fresh snapshot.
			c.done = j + 1
			c.streak = nil
			return c.done < len(snap.frames)
		}
	}
	return false
}

// loopClosed puts a closure into the map: the keyframes where the graph put
// them, the grid drawn again from them, and the current pose moved with them.
//
// The grid is drawn outside the lock, from the snapshot the closure was found
// in; for a long run that is seconds of work, and the front end goes on
// mapping into the old grid meanwhile. Then, under the lock, whatever the
// front end added in those seconds is drawn into the new grid too — moved by
// the correction of the newest keyframe the graph knew of, which is where it
// was drawn from — and the new grid takes the old one's place.
func (t *Traits) loopClosed(snap *memory, cl closure) {
	for _, lm := range cl.added {
		dz := compose(inverse(lm.prior), lm.z)
		log.Printf("cartographer: loop closed, keyframe %d ↔ %d (score %.2f, %d directions): %.2f m and %.1f° from where the map had it",
			lm.j, lm.i, lm.score, lm.seen, math.Hypot(dz.x, dz.y), math.Abs(dz.theta)*180/math.Pi)
	}
	if cl.moved < t.cfg.Loop.RedrawMetres && cl.turned < t.cfg.Loop.RedrawDegrees*math.Pi/180 {
		// In the graph, and too small to redraw the map for. Said, so that a
		// log shows how much of what the graph found reached the map.
		log.Printf("cartographer: kept in the graph, not redrawn: keyframes moved up to %.3f m and turned up to %.2f°",
			cl.moved, cl.turned*180/math.Pi)
		return
	}

	redrawn := snap.snapshot()
	copyPoses(redrawn.frames, cl.nodes)
	// The map has grown with the drive, so the redraw starts from the grid as
	// it is now and not from the configured starting size, which would cut off
	// everything outside it. The closure may also have moved keyframes nearer
	// an edge, or past it.
	t.mu.RLock()
	g := emptyLike(t.g)
	t.mu.RUnlock()
	t.coverKeyframes(g, redrawn.frames)
	redrawn.drawAll(g)

	t.mu.Lock()
	defer t.mu.Unlock()
	// The vehicle's own displacement, not the correction's translation: the
	// correction is a transform of the map frame, and a turn of 2° about an
	// origin 40 m away has a translation of 1.4 m however little the vehicle
	// itself moved (the log of 6 November said 1.33 m for a few centimetres).
	before := t.at
	correction := t.applyClosure(g, snap, cl.nodes)
	log.Printf("cartographer: the map is redrawn from %d keyframes, moved by up to %.2f m (%d loops in all); the vehicle moved %.2f m and turned %.1f°",
		len(cl.nodes), cl.moved, len(t.closer.loops), math.Hypot(t.at.x-before.x, t.at.y-before.y), math.Abs(correction.theta)*180/math.Pi)
}

// coverKeyframes grows g, in GrowStepMetres steps, until every keyframe is at
// least GrowMarginMetres inside it, and every valid return of its sweep within
// GrowFitMetres lands inside it: the redrawn map is grown as the live one was
// (growToward, growToFit), round where the keyframes now are. A closure that
// moves the keyframes moves their returns too, and near an edge some move
// past it. Nothing, with growth off.
func (t *Traits) coverKeyframes(g *grid, frames []keyframe) {
	step, margin, reach := t.cfg.GrowStepMetres, t.cfg.GrowMarginMetres, t.cfg.GrowFitMetres
	if step <= 0 || len(frames) == 0 {
		return
	}
	x0, y0, x1, y1 := g.bounds()
	for _, f := range frames {
		x0, x1 = min(x0, f.pose.x-margin), max(x1, f.pose.x+margin)
		y0, y1 = min(y0, f.pose.y-margin), max(y1, f.pose.y+margin)
		if reach <= 0 {
			continue
		}
		s := f.sweep
		for k := range s.angles {
			if k >= len(s.valid) || k >= len(s.distances) || !s.valid[k] || float64(s.distances[k]) > reach {
				continue
			}
			wx, wy := project(f.pose, float64(s.angles[k]), float64(s.distances[k]))
			x0, x1 = min(x0, wx-g.res), max(x1, wx+g.res)
			y0, y1 = min(y0, wy-g.res), max(y1, wy+g.res)
		}
	}
	g.cover(x0, y0, x1, y1, step)
}

func copyPoses(frames []keyframe, nodes []pose) {
	for k := range frames {
		frames[k].pose = nodes[k]
	}
}

// applyClosure is the part of loopClosed done under the lock: g is the grid
// drawn from snap's sweeps at nodes. It returns the correction it moved the
// vehicle and the newer keyframes by.
//
// The correction for what came after the snapshot is taken from where the
// snapshot's newest keyframe is now, not from where the snapshot had it. The
// two differ when another closure has moved it since; the graph's poses say
// where things are, and moving by the difference from the stale pose would
// apply that other closure a second time. That is what turned the vehicle
// 25° on the 5 November run (TestTwoClosuresFromOneSnapshotDoNotStack).
func (t *Traits) applyClosure(g *grid, snap *memory, nodes []pose) pose {
	m := t.mem
	last := len(snap.frames) - 1
	correction := compose(nodes[last], inverse(m.frames[last].pose))
	frames, sweeps := m.since(snap)
	copyPoses(m.frames[:len(snap.frames)], nodes)
	for _, k := range frames {
		m.frames[k].pose = compose(correction, m.frames[k].pose)
	}
	// The front end may have grown the old grid while this one was drawn;
	// the new one is at least as big, and reaches the newer keyframes too.
	ox0, oy0, ox1, oy1 := t.g.bounds()
	g.cover(ox0, oy0, ox1, oy1, 0)
	t.coverKeyframes(g, m.frames)
	for _, k := range frames {
		m.frames[k].sweep.draw(g, m.frames[k].pose)
	}
	for _, s := range sweeps {
		s.draw(g, m.sweepPose(s))
	}
	t.g = g

	// The vehicle is near the newest keyframe, and moves with it. So does
	// its velocity, which is in the map frame.
	t.at = compose(correction, t.at)
	// The last sweep drawn moves too: it was taken near the vehicle, and the
	// next sweep is drawn by how far it is from there.
	t.drawn = compose(correction, t.drawn)
	c, s := math.Cos(correction.theta), math.Sin(correction.theta)
	t.vx, t.vy = c*t.vx-s*t.vy, s*t.vx+c*t.vy
	// A sweep being matched against the old grid right now finds out from
	// this that it was, and moves too (see consume).
	t.corrections = compose(correction, t.corrections)
	t.redraws++
	return correction
}

// record writes one match to the log, if there is one.
func (c *closer) record(m *memory, lm loopMatch, believed, accepted bool, chi2 float64) {
	if c.log == nil {
		return
	}
	dz := compose(inverse(lm.prior), lm.z)
	c.log.write(loopRow{
		t: c.now(), i: lm.i, j: lm.j, score: lm.score, seen: lm.seen,
		dx: dz.x, dy: dz.y, dtheta: dz.theta, chi2: chi2, believed: believed, accepted: accepted,
	})
}

//-------------------------------------The loop log

type loopRow struct {
	t                  time.Time
	i, j               int
	score              float64
	seen               int
	dx, dy, dtheta     float64 // where the match moved j from the estimate, in i's frame
	chi2               float64 // after optimising without the kernel, what maxChi2 judges; 0 if not tried
	believed, accepted bool
}

// loopLog writes one CSV line per match tried, and another for each one
// put to the graph: what the gates are tuned from, and what MATLAB reads.
type loopLog struct {
	mu sync.Mutex
	f  *os.File
	w  *bufio.Writer
}

func newLoopLog(path string) (*loopLog, error) {
	f, err := os.OpenFile(path, os.O_WRONLY|os.O_CREATE|os.O_APPEND, 0o644)
	if err != nil {
		return nil, err
	}
	w := bufio.NewWriter(f)
	if st, err := f.Stat(); err == nil && st.Size() == 0 {
		fmt.Fprintln(w, "t,i,j,score,seen,dx,dy,dthetaDeg,chi2,believed,accepted")
	}
	return &loopLog{f: f, w: w}, nil
}

func (l *loopLog) write(r loopRow) {
	l.mu.Lock()
	defer l.mu.Unlock()
	fmt.Fprintf(l.w, "%.3f,%d,%d,%.4f,%d,%.4f,%.4f,%.3f,%.3f,%t,%t\n", float64(r.t.UnixMilli())/1000,
		r.i, r.j, r.score, r.seen, r.dx, r.dy, r.dtheta*180/math.Pi, r.chi2, r.believed, r.accepted)
}

func (l *loopLog) flush() error {
	l.mu.Lock()
	defer l.mu.Unlock()
	return l.w.Flush()
}

func (l *loopLog) close() error {
	l.mu.Lock()
	defer l.mu.Unlock()
	err := l.w.Flush()
	if cerr := l.f.Close(); err == nil {
		err = cerr
	}
	return err
}
