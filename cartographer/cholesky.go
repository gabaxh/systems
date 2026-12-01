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
	"container/heap"
	"sort"
)

// The pose graph's linear system solved directly: block Gaussian elimination
// of H, one keyframe's 3 × 3 block at a time, in an order that keeps the fill
// small.
//
// Conjugate gradients, preconditioned with the chain of keyframes, did well
// while the graph was mostly a chain. A drive back over mapped corridors adds
// a loop every keyframe or two, and every loop is a few more iterations: on
// the drive of 30 November a solve took 65 iterations with 20 loops and 750
// with 234, an optimisation 4.4 s, and the loop closer fell behind and
// skipped 149 keyframes.
//
// A factorisation costs what the graph's shape costs, not what its
// conditioning does. In the order the keyframes were taken it would fill in
// every block between the two ends of each loop; eliminated lowest degree
// first (minimum degree, Tinney and Walker 1967, as g2o's and Ceres'
// orderings are) a chain with loops along it fills in little. The order is
// chosen as the elimination goes, from the blocks each keyframe is still
// coupled to.

// blockFactor is H after elimination, kept for solving: for each keyframe in
// the order it was eliminated, its pivot's inverse and the blocks coupling it
// to the keyframes eliminated after it.
type blockFactor struct {
	n     int
	order []int
	inv   []mat3      // by node: the inverse of its pivot block
	below [][]coupled // by node: the blocks to the nodes eliminated after it
}

type coupled struct {
	node  int
	block mat3 // H_node,k at the time k was eliminated
}

// factorBlocks eliminates the damped system, node 0 held fixed: diag its
// diagonal blocks, off each edge's off-diagonal block H_ij. ok is false if a
// pivot is not invertible, which a damped H positive definite never gives.
func factorBlocks(n int, diag []mat3, edges []edge, off []mat3) (*blockFactor, bool) {
	// The coupling of each node to the others still to be eliminated:
	// a[i][j] is H_ij. Node 0 is not a variable and has none.
	a := make([]map[int]mat3, n)
	for i := 1; i < n; i++ {
		a[i] = map[int]mat3{}
	}
	for k, e := range edges {
		if e.i == e.j || e.i == 0 || e.j == 0 {
			continue
		}
		a[e.i][e.j] = a[e.i][e.j].add(off[k])
		a[e.j][e.i] = a[e.j][e.i].add(off[k].transpose())
	}
	pivot := append([]mat3(nil), diag...)

	f := &blockFactor{n: n, inv: make([]mat3, n), below: make([][]coupled, n)}
	done := make([]bool, n)
	// Minimum degree: the node coupled to the fewest still to go, from a heap
	// of (degree, node). A node whose degree changes is pushed again; an
	// entry whose degree is no longer the node's is stale, and skipped.
	queue := &degreeHeap{}
	for i := 1; i < n; i++ {
		heap.Push(queue, degreeEntry{len(a[i]), i})
	}
	for step := 1; step < n; step++ {
		var k int
		for {
			e := heap.Pop(queue).(degreeEntry)
			if !done[e.node] && e.degree == len(a[e.node]) {
				k = e.node
				break
			}
		}
		inv, ok := pivot[k].inverse()
		if !ok {
			return nil, false
		}
		f.inv[k], done[k] = inv, true
		f.order = append(f.order, k)

		nbrs := make([]coupled, 0, len(a[k]))
		for i, b := range a[k] { // b is H_ki
			nbrs = append(nbrs, coupled{i, b.transpose()}) // H_ik
		}
		// In node order, so that the sums come out the same every run.
		sort.Slice(nbrs, func(p, q int) bool { return nbrs[p].node < nbrs[q].node })
		f.below[k] = nbrs
		// The Schur complement: H_ij −= H_ik H_kk⁻¹ H_kj for every pair of
		// k's neighbours, which couples them if they were not.
		for _, ci := range nbrs {
			left := ci.block.mul(inv) // H_ik H_kk⁻¹
			for _, cj := range nbrs {
				u := left.mul(cj.block.transpose()) // · H_kj
				if ci.node == cj.node {
					pivot[ci.node] = pivot[ci.node].sub(u)
					continue
				}
				a[ci.node][cj.node] = a[ci.node][cj.node].sub(u)
			}
			delete(a[ci.node], k)
		}
		for _, ci := range nbrs {
			heap.Push(queue, degreeEntry{len(a[ci.node]), ci.node})
		}
		a[k] = nil
	}
	return f, true
}

// degreeEntry and degreeHeap are the minimum-degree queue: lowest degree
// first, and the lower node of two the same, so the order is the same every
// run.
type degreeEntry struct{ degree, node int }

type degreeHeap []degreeEntry

func (h degreeHeap) Len() int { return len(h) }
func (h degreeHeap) Less(p, q int) bool {
	return h[p].degree < h[q].degree || (h[p].degree == h[q].degree && h[p].node < h[q].node)
}
func (h degreeHeap) Swap(p, q int)       { h[p], h[q] = h[q], h[p] }
func (h *degreeHeap) Push(x interface{}) { *h = append(*h, x.(degreeEntry)) }
func (h *degreeHeap) Pop() interface{} {
	old := *h
	e := old[len(old)-1]
	*h = old[:len(old)-1]
	return e
}

// solve is x with H x = rhs, node 0 held fixed at zero.
func (f *blockFactor) solve(rhs [][3]float64) [][3]float64 {
	b := make([][3]float64, f.n)
	copy(b, rhs)
	b[0] = [3]float64{}
	// Forward: each eliminated node passes its part of the right-hand side on
	// to the nodes it was coupled to, b_i −= H_ik H_kk⁻¹ b_k.
	for _, k := range f.order {
		y := f.inv[k].mulVec(b[k])
		for _, c := range f.below[k] {
			v := c.block.mulVec(y)
			for d := 0; d < 3; d++ {
				b[c.node][d] -= v[d]
			}
		}
	}
	// Back: in reverse, x_k = H_kk⁻¹ (b_k − Σ H_ki x_i) over the nodes
	// eliminated after k, which are solved by then.
	x := make([][3]float64, f.n)
	for o := len(f.order) - 1; o >= 0; o-- {
		k := f.order[o]
		r := b[k]
		for _, c := range f.below[k] {
			v := c.block.transpose().mulVec(x[c.node])
			for d := 0; d < 3; d++ {
				r[d] -= v[d]
			}
		}
		x[k] = f.inv[k].mulVec(r)
	}
	return x
}

func (a mat3) sub(b mat3) mat3 {
	for i := range a {
		for j := range a[i] {
			a[i][j] -= b[i][j]
		}
	}
	return a
}
