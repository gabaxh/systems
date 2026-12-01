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
	"math/rand"
	"testing"
)

// loopyChain is curvedChain with loops between keyframes far apart along it,
// every few keyframes, the way a drive back over mapped corridors makes them.
func loopyChain(n, loops int, seed int64) *poseGraph {
	g := curvedChain(n)
	rng := rand.New(rand.NewSource(seed))
	for k := 0; k < loops; k++ {
		i := rng.Intn(n - 20)
		j := i + 15 + rng.Intn(n-i-15)
		z := compose(inverse(g.nodes[i]), g.nodes[j])
		z.x += 0.05 * rng.NormFloat64()
		z.y += 0.05 * rng.NormFloat64()
		g.edges = append(g.edges, edge{i: i, j: j, z: z, info: diag3(400, 400, 2e4), loop: true})
	}
	return g
}

// mulBlocks is H x, from the blocks the system holds, node 0 held fixed.
func mulBlocks(sys system, edges []edge, diag []mat3, x [][3]float64) [][3]float64 {
	y := make([][3]float64, len(x))
	for i := 1; i < len(x); i++ {
		y[i] = diag[i].mulVec(x[i])
	}
	for k, e := range edges {
		if e.i == 0 || e.j == 0 || e.i == e.j {
			continue
		}
		yi := sys.off[k].mulVec(x[e.j])
		yj := sys.off[k].transpose().mulVec(x[e.i])
		for c := 0; c < 3; c++ {
			y[e.i][c] += yi[c]
			y[e.j][c] += yj[c]
		}
	}
	return y
}

// The factorisation solves the system: for a chain with loops all along it,
// H x gives back the right-hand side, to rounding, damped or not.
func TestTheFactorisationSolvesTheSystem(t *testing.T) {
	for _, c := range []struct {
		n, loops int
		lambda   float64
	}{{60, 0, 0}, {60, 20, 0}, {300, 150, 0}, {300, 150, 1e-3}} {
		g := loopyChain(c.n, c.loops, int64(c.n+c.loops))
		sys := g.linearise(0)
		diag := make([]mat3, c.n)
		for i := 1; i < c.n; i++ {
			d := sys.diag[i]
			for k := 0; k < 3; k++ {
				d[k][k] += c.lambda*d[k][k] + 1e-9
			}
			diag[i] = d
		}
		f, ok := factorBlocks(c.n, diag, g.edges, sys.off)
		if !ok {
			t.Fatalf("%d keyframes, %d loops: no factorisation", c.n, c.loops)
		}
		rng := rand.New(rand.NewSource(3))
		rhs := make([][3]float64, c.n)
		for i := 1; i < c.n; i++ {
			rhs[i] = [3]float64{rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64()}
		}
		x := f.solve(rhs)
		y := mulBlocks(sys, g.edges, diag, x)
		worst, scale := 0.0, 0.0
		for i := 1; i < c.n; i++ {
			for k := 0; k < 3; k++ {
				worst = math.Max(worst, math.Abs(y[i][k]-rhs[i][k]))
				scale = math.Max(scale, math.Abs(rhs[i][k]))
			}
		}
		if x[0] != [3]float64{} {
			t.Errorf("%d keyframes, %d loops: node 0 moved, %v", c.n, c.loops, x[0])
		}
		if worst > 1e-8*scale {
			t.Errorf("%d keyframes, %d loops, λ %g: H x is %.2g off the right-hand side", c.n, c.loops, c.lambda, worst)
		}
	}
}

// Minimum degree keeps the fill small: a chain with a loop every couple of
// keyframes keeps each eliminated keyframe coupled to a handful of others,
// where in the order the keyframes were taken a loop from the start to the
// end couples every keyframe between to both its ends.
func TestMinimumDegreeKeepsTheFillSmall(t *testing.T) {
	g := loopyChain(600, 300, 7)
	sys := g.linearise(0)
	diag := make([]mat3, 600)
	for i := 1; i < 600; i++ {
		diag[i] = sys.diag[i]
	}
	f, ok := factorBlocks(600, diag, g.edges, sys.off)
	if !ok {
		t.Fatal("no factorisation")
	}
	fill, widest := 0, 0
	for _, b := range f.below {
		fill += len(b)
		widest = max(widest, len(b))
	}
	t.Logf("600 keyframes, 300 loops: %d blocks below the pivots, at most %d for one keyframe", fill, widest)
	if fill > 20*600 {
		t.Errorf("%d blocks below the pivots for 600 keyframes; the ordering is not keeping the fill down", fill)
	}
}
