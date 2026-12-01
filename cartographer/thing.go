/*******************************************************************************
 * Copyright (c) 2026 Synecdoque
 *
 * The software is licensed under the MIT License. See the LICENSE file in this
 * repository for details.
 *
 * Contributors:
 *   Jan A. van Deventer, Luleå - initial implementation
 *   Gabriel Axheim Gustafsson, Luleå - gyrodometry's sampler and the vigie's heading
 ***************************************************************************SDG*/

package main

import (
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"log"
	"math"
	"net/http"
	"sort"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/sdoque/mbaigo/components"
	"github.com/sdoque/mbaigo/forms"
	"github.com/sdoque/mbaigo/usecases"
)

const (
	unitMetre  = "<http://qudt.org/vocab/unit/M>"
	unitDegree = "<http://qudt.org/vocab/unit/DEG>"
	unitPct    = "<http://qudt.org/vocab/unit/PERCENT>"
)

// CartographerConfig is what the operator may set.
type CartographerConfig struct {
	// The map's starting extent in metres, centred on the first sweep, and how
	// fine its cells are. 5 cm is enough to see a doorway.
	WidthMetres  float64 `json:"widthMetres"`
	HeightMetres float64 `json:"heightMetres"`
	Resolution   float64 `json:"resolutionMetres"`

	// The map grows as the vehicle drives: when it comes within
	// GrowMarginMetres of an edge it is driving toward, that edge moves out by
	// GrowStepMetres. A map sized for the whole building up front is mostly
	// unknown cells, sent in full with every map request. Absent means 5 m and
	// 10 m; a negative step keeps the map at its starting size.
	GrowMarginMetres float64 `json:"growMarginMetres"`
	GrowStepMetres   float64 `json:"growStepMetres"`

	// GrowFitMetres grows the map, in the same steps, until every valid
	// return within this distance of the sensor lands inside it, whichever
	// way the vehicle is going. The margin alone grows the map round the
	// vehicle, not round what it sees: on 20 November a room seen through a
	// door from a corridor 7.5 m from the edge was cut in half by it, and the
	// edge never moved. Absent means 12 m, as FreeRangeMetres; negative, off.
	GrowFitMetres float64 `json:"growFitMetres"`

	// PollMs is how often a sweep is asked for.
	PollMs int `json:"pollMs"`

	// MatchRangeMetres is how far out a return is trusted for working out where
	// the vehicle is. Returns beyond it still go into the map.
	MatchRangeMetres float64 `json:"matchRangeMetres"`

	// AlongRangeMetres is how far out a return along a corridor's axis may
	// be to measure, against the end wall it reaches, how far the vehicle
	// went down the corridor: set beside the wheels' distance, that is the
	// wheels' scale, applied to all they say (see wheelscale.go). Absent
	// means 35 m; negative, off, and the wheels' distance is taken as it is,
	// as before 2 December.
	AlongRangeMetres float64 `json:"alongRangeMetres"`

	// FreeRangeMetres is how far along a beam the cells are cleared. The
	// return itself is drawn wherever it is; a long beam from a pose a
	// fraction of a degree out would clear the walls it grazes (see
	// grid.freeRange). Absent means 12 m; negative, no limit.
	FreeRangeMetres float64 `json:"freeRangeMetres"`

	// MinTravel and MinTurn are how far the vehicle must have moved, since the
	// last sweep folded into the map, before another is. Integrating every
	// sweep from a standing vehicle burns the same evidence into the same
	// cells until they saturate, which makes the map look confident about a
	// view it only ever had once.
	MinTravelMetres  float64 `json:"minTravelMetres"`
	MinTurnDegrees   float64 `json:"minTurnDegrees"`
	MinValidFraction float64 `json:"minValidFraction"`

	// Where the map picture is written, and how often. This is what a person
	// looks at; the map service is what a system consumes.
	PGMPath      string `json:"pgmPath"`
	PGMIntervalS int    `json:"pgmIntervalSeconds"`

	Search SearchConfig `json:"search"`

	// HeadingFromWalls lets the walls set the heading where they fix it but
	// not the position, as down a corridor; the wheels then supply only how
	// far the vehicle went. Absent means on. Off is there to compare maps.
	HeadingFromWalls *bool `json:"headingFromWalls,omitempty"`

	// CrossTrackFromWalls lets the walls set the position across a corridor,
	// where they fix it, and the wheels only the position along it. Absent
	// means on. Off takes the whole position from the wheels in a corridor,
	// as before 7 November.
	CrossTrackFromWalls *bool `json:"crossTrackFromWalls,omitempty"`

	// Odometry is the loader's wheel encoders, turned into motion between
	// sweeps. See odometry.go.
	Odometry OdometryConfig `json:"odometry"`

	// Gyro is gyrodometry: the wheels' heading corrected by the vigie's gyro
	// where the two disagree. Off unless enabled. See gyrodometry.go.
	Gyro GyroConfig `json:"gyro"`

	// Loop is loop closure: keyframes, a pose graph, and a map that snaps
	// shut when the vehicle comes back to where it has been. Off unless
	// enabled. See keyframes.go and loop_closure_proposal_2026-11-05.md.
	Loop LoopConfig `json:"loop"`
}

func (c CartographerConfig) headingFromWalls() bool {
	return c.HeadingFromWalls == nil || *c.HeadingFromWalls
}

func (c CartographerConfig) crossTrackFromWalls() bool {
	return c.CrossTrackFromWalls == nil || *c.CrossTrackFromWalls
}

// freeRange is the grid's freeRange: FreeRangeMetres, or 0, no limit, where it
// is negative.
func (c CartographerConfig) freeRange() float64 {
	return math.Max(0, c.FreeRangeMetres)
}

// Traits holds the map and everything that changes it.
type Traits struct {
	cfg   CartographerConfig
	owner *components.System

	// frame names this map. Each run starts a new map with its origin at the
	// first sweep, so the same coordinates name another place after a
	// restart; the frame carries the start time so that a path or goal from
	// the previous map can be recognized as such rather than followed.
	frame string

	scanCervice  *components.Cervice
	leftCervice  *components.Cervice
	rightCervice *components.Cervice
	odo          *odometer
	odoFailures  int
	// readWheels fetches the scanner axle's two wheels. A field so that the
	// whole mapping step can be tested without a loader.
	readWheels func() (left, right wheelSample, err error)

	// With gyrodometry on, the wheels and the vigie's heading are read by a
	// sampler of their own, and gyro holds the motion since the last sweep.
	// Off, gyro is nil and none of this is used.
	headingCervice *components.Cervice
	readHeading    func() (degrees float64, at time.Time, err error)
	gyro           *gyrodometer
	gyroLog        *intervalLog
	// The gyro's turn since the last sweep, for a sweep whose wheels failed;
	// consume's alone.
	gyroTurn     float64
	haveGyroTurn bool

	mu sync.RWMutex
	g  *grid
	at pose
	// mem is what loop closure remembers of the run: the keyframes and the
	// sweeps drawn between them. nil with loop closure off. closer is the loop
	// goroutine's, and is not under the lock.
	mem    *memory
	closer *closer
	// corrections is every closure's correction so far, composed: a sweep
	// matched against the grid while a closure swapped it is moved by what
	// changed. redraws counts the swaps.
	corrections pose
	redraws     int
	// velocity carried between sweeps, used as the prior when no odometry is
	// available: the best guess about where the vehicle is now is where it was
	// going last time.
	vx, vy, vtheta float64
	lastSweep      time.Time
	// drawn is where the last sweep drawn into the map was taken: a sweep is
	// drawn once the vehicle has moved MinTravelMetres or turned
	// MinTurnDegrees from it. A loop closure moves it with the vehicle.
	drawn        pose
	integrated   int
	degenerate   int
	wallHeadings int // sweeps whose heading came from the walls, position from the wheels
	// wheels is the wheels' scale, measured down corridors against their end
	// walls; consume's alone.
	wheels        wheelScale
	failures      int
	usingOdometry bool
}

//-------------------------------------Instantiate a unit asset template

func initTemplate() *components.UnitAsset {
	mapSvc := components.Service{
		Definition: "map",
		SubPath:    "map",
		Details: map[string][]string{
			"Forms":   {"MapA_v1a"},
			"Unit":    {unitMetre},
			"Methods": components.HTTPMethods("GET"),
		},
		RegPeriod:   30,
		Description: "the occupancy grid built so far",
	}

	poseSvc := components.Service{
		Definition: "pose",
		SubPath:    "pose",
		Details: map[string][]string{
			"Forms":   {"PoseA_v1a"},
			"Unit":    {unitMetre},
			"Methods": components.HTTPMethods("GET"),
		},
		RegPeriod:     2,
		SubscribeAble: true,
		Description:   "where in the map the sensor is believed to be",
	}

	coverage := components.Service{
		Definition: "coverage",
		SubPath:    "coverage",
		Details: map[string][]string{
			"Forms":   {"SignalA_v1a"},
			"Unit":    {unitPct},
			"Methods": components.HTTPMethods("GET"),
		},
		RegPeriod:   10,
		Description: "the share of the grid that has been observed at all",
	}

	return &components.UnitAsset{
		Name:    "Surveyor",
		Mission: components.MissionAggregation,
		ServicesMap: components.Services{
			mapSvc.SubPath:   &mapSvc,
			poseSvc.SubPath:  &poseSvc,
			coverage.SubPath: &coverage,
		},
		Traits: &CartographerConfig{
			WidthMetres:         30,
			HeightMetres:        30,
			Resolution:          0.05,
			GrowMarginMetres:    5,
			GrowStepMetres:      10,
			GrowFitMetres:       12,
			PollMs:              200,
			MatchRangeMetres:    10,
			AlongRangeMetres:    35,
			FreeRangeMetres:     12,
			MinTravelMetres:     0.10,
			MinTurnDegrees:      5,
			MinValidFraction:    0.20,
			PGMPath:             "map.pgm",
			PGMIntervalS:        10,
			Search:              defaultSearch(),
			HeadingFromWalls:    &on,
			CrossTrackFromWalls: &on,
			Odometry:            defaultOdometry(),
			Gyro:                defaultGyro(),
			Loop:                defaultLoop(),
		},
	}
}

//-------------------------------------Instantiate the unit asset

func newResource(uac usecases.ConfigurableAsset, sys *components.System) (*components.UnitAsset, func()) {
	cfg := CartographerConfig{}
	if len(uac.Traits) > 0 {
		if err := json.Unmarshal(uac.Traits[0], &cfg); err != nil {
			log.Fatalf("cartographer: cannot parse traits: %v", err)
		}
	}
	applyDefaults(&cfg)

	t := &Traits{
		cfg:   cfg,
		owner: sys,
		frame: forms.PolarMap + "@" + time.Now().UTC().Format(time.RFC3339),
		g:     newGrid(cfg.WidthMetres, cfg.HeightMetres, cfg.Resolution),
		scanCervice: &components.Cervice{
			Definition: "scan",
			Protos:     components.SProtocols(sys.Husk.ProtoPort),
			Mode:       "get",
			Nodes:      make(map[string][]components.NodeInfo),
		},
		// The wheels of the scanner's axle. They replace a generic "pose"
		// cervice that nothing provided — and that this system's own pose
		// service would have matched, feeding the map its own estimate back
		// as if it were odometry.
		leftCervice:  wheelCervice(cfg.Odometry, "leftWheel", cfg.Odometry.LeftNodeID, sys),
		rightCervice: wheelCervice(cfg.Odometry, "rightWheel", cfg.Odometry.RightNodeID, sys),
		odo:          newOdometer(cfg.Odometry),
	}
	switch cfg.Odometry.DistanceFrom {
	case "", "both", "left", "right":
	default:
		log.Fatalf(`cartographer: odometry.distanceFrom is %q; it is "both", "left" or "right"`, cfg.Odometry.DistanceFrom)
	}
	if cfg.Odometry.on() {
		log.Printf("cartographer: odometry from the loader's wheels %d and %d (%s), %.4f m apart",
			cfg.Odometry.LeftNodeID, cfg.Odometry.RightNodeID, axleName(cfg.Odometry), cfg.Odometry.Track)
		if w := cfg.Odometry.oneWheel(); w != "" {
			switch {
			case !cfg.Gyro.on() || cfg.Gyro.Mode == "odometry":
				log.Printf("cartographer: odometry.distanceFrom is %q, but one wheel needs the gyro to say how far the axle turned and gyrodometry is off or in mode odometry; both wheels are used", w)
			default:
				log.Printf("cartographer: how far the axle went from the %s wheel alone, and how far it turned from the gyro; the other wheel only when the gyro is missing", w)
			}
		}
	} else {
		log.Println("cartographer: odometry is switched off; each sweep starts from constant velocity")
	}
	log.Printf("cartographer: this map is %s", t.frame)

	t.readWheels = t.readLoaderWheels
	t.g.matchRange = cfg.MatchRangeMetres
	t.g.freeRange = cfg.freeRange()
	if cfg.Loop.on() {
		t.mem = newMemory(cfg.Loop)
		t.closer = newCloser(cfg.Loop, cfg.MatchRangeMetres, cfg.Resolution)
		if cfg.Loop.LogPath != "" {
			l, err := newLoopLog(cfg.Loop.LogPath)
			if err != nil {
				log.Fatalf("cartographer: cannot open the loop log: %v", err)
			}
			t.closer.log = l
		}
		log.Printf("cartographer: loop closure on: a keyframe every %.2f m or %.0f°, loops looked for %.0f m or more back along the path",
			cfg.Loop.KeyframeTravelMetres, cfg.Loop.KeyframeTurnDegrees, cfg.Loop.MinGapMetres)
		go t.closeLoops(sys.Ctx)
	}

	cervices := components.Cervices{
		t.scanCervice.Definition:   t.scanCervice,
		t.leftCervice.IReferentce:  t.leftCervice,
		t.rightCervice.IReferentce: t.rightCervice,
	}
	switch {
	case cfg.Gyro.on() && !cfg.Odometry.on():
		log.Println("cartographer: gyro.enabled is set but odometry is off; gyrodometry needs the wheels, so it is off too")
	case cfg.Gyro.on():
		t.headingCervice = &components.Cervice{
			Definition: "heading",
			Protos:     components.SProtocols(sys.Husk.ProtoPort),
			Mode:       "get",
			Nodes:      make(map[string][]components.NodeInfo),
			Details:    cfg.Gyro.Sensor,
		}
		cervices[t.headingCervice.Definition] = t.headingCervice
		t.readHeading = t.readVigieHeading
		t.gyro = newGyrodometer(cfg.Gyro, cfg.Odometry)
		if cfg.Gyro.LogPath != "" {
			l, err := newIntervalLog(cfg.Gyro.LogPath)
			if err != nil {
				log.Fatalf("cartographer: cannot open the gyrodometry log: %v", err)
			}
			t.gyroLog = l
			t.gyro.onInterval = l.write
		}
		log.Printf("cartographer: gyrodometry on, mode %s: the heading of the vigie with %s, compared with the wheels every %d ms, threshold %.2f°/s",
			cfg.Gyro.Mode, detailsText(cfg.Gyro.Sensor), cfg.Gyro.IntervalMs, cfg.Gyro.ThresholdDegreesPerSecond)
		go t.sampleMotion(sys.Ctx)
	}

	ua := &components.UnitAsset{
		Name:        uac.Name,
		Mission:     uac.Mission,
		Owner:       sys,
		Details:     uac.Details,
		ServicesMap: usecases.MakeServiceMap(uac.Services),
		CervicesMap: cervices,
		Traits:      t,
	}
	ua.ServingFunc = func(w http.ResponseWriter, r *http.Request, servicePath string) {
		serving(t, w, r, servicePath)
	}

	go t.run(sys.Ctx)
	go t.snapshot(sys.Ctx)

	return ua, func() {
		if t.gyroLog != nil {
			if err := t.gyroLog.close(); err != nil {
				log.Printf("cartographer: closing the gyrodometry log: %v", err)
			}
		}
		if t.closer != nil && t.closer.log != nil {
			if err := t.closer.log.close(); err != nil {
				log.Printf("cartographer: closing the loop log: %v", err)
			}
		}
		if err := t.g.writePGM(cfg.PGMPath); err != nil {
			log.Printf("cartographer: could not write the final map: %v", err)
			return
		}
		log.Printf("cartographer: final map written to %s", cfg.PGMPath)
	}
}

func applyDefaults(cfg *CartographerConfig) {
	if cfg.WidthMetres <= 0 {
		cfg.WidthMetres = 30
	}
	if cfg.HeightMetres <= 0 {
		cfg.HeightMetres = 30
	}
	if cfg.GrowMarginMetres <= 0 {
		cfg.GrowMarginMetres = 5
	}
	if cfg.GrowStepMetres == 0 {
		cfg.GrowStepMetres = 10
	}
	if cfg.GrowFitMetres == 0 {
		cfg.GrowFitMetres = 12
	}
	if cfg.Resolution <= 0 {
		cfg.Resolution = 0.05
	}
	if cfg.PollMs <= 0 {
		cfg.PollMs = 200
	}
	if cfg.AlongRangeMetres == 0 {
		cfg.AlongRangeMetres = 35
	}
	if cfg.MatchRangeMetres <= 0 {
		cfg.MatchRangeMetres = 10
	}
	if cfg.FreeRangeMetres == 0 {
		cfg.FreeRangeMetres = 12
	}
	if cfg.MinValidFraction <= 0 {
		cfg.MinValidFraction = 0.20
	}
	if cfg.PGMPath == "" {
		cfg.PGMPath = "map.pgm"
	}
	if cfg.PGMIntervalS <= 0 {
		cfg.PGMIntervalS = 10
	}
	if cfg.Search.CoarseStep <= 0 {
		cfg.Search = defaultSearch()
	}
	applyOdometryDefaults(&cfg.Odometry)
	applyGyroDefaults(&cfg.Gyro)
	applyLoopDefaults(&cfg.Loop)
}

// wheelCervice is the quest for one wheel's travel on the loader.
func wheelCervice(o OdometryConfig, ref string, nodeID int, sys *components.System) *components.Cervice {
	details := map[string][]string{"NodeID": {strconv.Itoa(nodeID)}}
	for k, v := range o.Vehicle {
		details[k] = v
	}
	return &components.Cervice{
		IReferentce: ref,
		Definition:  "distance",
		Protos:      components.SProtocols(sys.Husk.ProtoPort),
		Mode:        "get",
		Nodes:       make(map[string][]components.NodeInfo),
		Details:     details,
	}
}

// detailsText writes a service's details as a person would: Model Livox Mid-360.
func detailsText(d map[string][]string) string {
	keys := make([]string, 0, len(d))
	for k := range d {
		keys = append(keys, k)
	}
	sort.Strings(keys)
	parts := make([]string, 0, len(keys))
	for _, k := range keys {
		parts = append(parts, k+" "+strings.Join(d[k], ", "))
	}
	return strings.Join(parts, "; ")
}

func axleName(o OdometryConfig) string {
	switch {
	case o.LeftNodeID == 1 && o.RightNodeID == 2:
		return "the front axle"
	case o.LeftNodeID == 3 && o.RightNodeID == 4:
		return "the back axle"
	}
	return "a custom pair"
}

//-------------------------------------The mapping loop

func (t *Traits) run(ctx context.Context) {
	tick := time.NewTicker(time.Duration(t.cfg.PollMs) * time.Millisecond)
	defer tick.Stop()

	for {
		select {
		case <-ctx.Done():
			return
		case <-tick.C:
			sw, err := t.fetchScan()
			if err != nil {
				// A 503 from the guetteur is expected and frequent: it says so
				// whenever it is blind or its sweep has gone stale, which is
				// exactly when mapping would be inventing geometry.
				//
				// Saying nothing at all was wrong, though. A cartographer that
				// never finds a scan service produces a map of pure "unknown"
				// and looks like it is working, which is how this system spent
				// its first live run: the orchestrator was on an https URL in a
				// cloud with no CA, every discovery failed, and the only
				// evidence was a grey square.
				t.noteFailure(err)
				continue
			}
			t.mu.Lock()
			t.failures = 0
			t.mu.Unlock()
			t.consume(sw)
		}
	}
}

// noteFailure reports that no sweep could be had, loudly the first time and
// rarely after that. The first one is what a person needs; the rest would bury
// it at five per second.
func (t *Traits) noteFailure(err error) {
	t.mu.Lock()
	t.failures++
	n := t.failures
	t.mu.Unlock()

	switch {
	case n == 1:
		log.Printf("cartographer: no sweep to map: %v", err)
		log.Println("cartographer: if this repeats, check that a guetteur is running and registered, " +
			"and that the orchestrator's coreSystems URL uses http in a cloud with no CA")
	case n%100 == 0:
		log.Printf("cartographer: still no sweep after %d attempts: %v", n, err)
	}
}

// fetchScan asks the guetteur for its latest sweep, discovering it if need be.
func (t *Traits) fetchScan() (*forms.ScanA_v1a, error) {
	if len(t.scanCervice.Nodes) == 0 {
		if err := usecases.Search4Services(t.scanCervice, t.owner); err != nil {
			return nil, err
		}
	}
	f, err := usecases.GetState(t.scanCervice, t.owner)
	if err != nil {
		t.scanCervice.Nodes = make(map[string][]components.NodeInfo)
		return nil, err
	}
	sw, ok := f.(*forms.ScanA_v1a)
	if !ok {
		return nil, errUnexpectedForm
	}
	// The three arrays are separate on the wire and nothing but this stops a
	// provider from sending them ragged. Indexing them out of step would put an
	// obstacle at the wrong bearing, which is worse than dropping the sweep.
	if err := sw.Check(); err != nil {
		return nil, err
	}
	return sw, nil
}

// odometryDelta is how the scanner moved since the previous sweep, according
// to the wheels, in the scanner's frame at that sweep.
func (t *Traits) odometryDelta(now time.Time) (pose, bool) {
	if !t.cfg.Odometry.on() {
		return pose{}, false
	}
	if t.gyro != nil {
		return t.gyroDelta()
	}
	l, r, err := t.readWheels()
	if err != nil {
		t.noteOdometry(err)
		return pose{}, false
	}
	delta, ok, err := t.odo.advance(l, r, now)
	if err != nil {
		t.noteOdometry(err)
	}
	if ok {
		t.odoFailures = 0
	}
	return delta, ok
}

// gyroDelta is the motion gyrodometry has made of the wheels and the gyro
// since the previous sweep, moved to the scanner the way odometer.advance
// moves the wheels'. When the wheels failed but the gyro did not, the gyro's
// turn is kept for consume to use with constant velocity.
func (t *Traits) gyroDelta() (pose, bool) {
	m := t.gyro.take()
	if !m.ok {
		t.noteOdometry(m.err)
		t.gyroTurn, t.haveGyroTurn = m.gyroTurn, m.gyroOK
		return pose{}, false
	}
	t.odoFailures = 0
	mount := t.odo.mount
	return compose(compose(inverse(mount), m.axle), mount), true
}

// sampleMotion reads the wheels and the vigie's heading every pollMs, keeps
// them with their timestamps, and lets the gyrodometer compare whatever
// intervals have closed. Its read errors are not logged: a sweep without
// odometry says why, at a rate a person can read.
func (t *Traits) sampleMotion(ctx context.Context) {
	tick := time.NewTicker(time.Duration(t.cfg.Gyro.PollMs) * time.Millisecond)
	defer tick.Stop()
	report := time.NewTicker(30 * time.Second)
	defer report.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-report.C:
			log.Printf("cartographer: gyrodometry — %s", t.gyro.summary())
			if t.gyroLog != nil {
				if err := t.gyroLog.flush(); err != nil {
					log.Printf("cartographer: writing the gyrodometry log: %v", err)
				}
			}
		case now := <-tick.C:
			if l, r, err := t.readWheels(); err == nil {
				t.gyro.addWheels(l, r)
			}
			if h, at, err := t.readHeading(); err == nil {
				t.gyro.addHeading(h, at)
			}
			t.gyro.step(now)
		}
	}
}

// readVigieHeading asks the vigie for its heading, in degrees, discovering it
// if need be. A 503 — the vigie still measuring its zero, or just after a gap
// in its stream — is an error here, and leaves a hole in the history that
// keeps the gyro out of the intervals across it.
func (t *Traits) readVigieHeading() (float64, time.Time, error) {
	cer := t.headingCervice
	if len(cer.Nodes) == 0 {
		if err := usecases.Search4Services(cer, t.owner); err != nil {
			return 0, time.Time{}, err
		}
	}
	f, err := usecases.GetState(cer, t.owner)
	if err != nil {
		return 0, time.Time{}, fmt.Errorf("heading: %w", err)
	}
	sig, ok := f.(*forms.SignalA_v1a)
	if !ok {
		return 0, time.Time{}, errUnexpectedForm
	}
	if sig.Unit != "" && sig.Unit != unitDegree {
		return 0, time.Time{}, fmt.Errorf("heading came in %s, not degrees", sig.Unit)
	}
	return sig.Value, sig.Timestamp, nil
}

func (t *Traits) readLoaderWheels() (wheelSample, wheelSample, error) {
	l, errL := t.readWheel(t.leftCervice)
	r, errR := t.readWheel(t.rightCervice)
	return l, r, errors.Join(errL, errR)
}

func (t *Traits) readWheel(cer *components.Cervice) (wheelSample, error) {
	if len(cer.Nodes) == 0 {
		if err := usecases.Search4Services(cer, t.owner); err != nil {
			return wheelSample{}, err
		}
	}
	f, err := usecases.GetState(cer, t.owner)
	if err != nil {
		return wheelSample{}, fmt.Errorf("%s: %w", cer.IReferentce, err)
	}
	sig, ok := f.(*forms.SignalA_v1a)
	if !ok {
		return wheelSample{}, errUnexpectedForm
	}
	// The loader's distance is in meters. Anything else would be integrated
	// as meters into a map of the wrong size.
	if sig.Unit != "" && sig.Unit != unitMetre {
		return wheelSample{}, fmt.Errorf("%s: distance came in %s, not meters", cer.IReferentce, sig.Unit)
	}
	return wheelSample{metres: sig.Value, at: sig.Timestamp}, nil
}

// noteOdometry reports why a sweep had no odometry: the first time, and then
// now and again. Mapping carries on from constant velocity meanwhile.
func (t *Traits) noteOdometry(err error) {
	t.odoFailures++
	var jump *discontinuity
	if errors.As(err, &jump) || t.odoFailures == 1 || t.odoFailures%100 == 0 {
		log.Printf("cartographer: no odometry for this sweep: %v", err)
	}
}

// consume folds one sweep into the map, first working out where it was taken.
func (t *Traits) consume(sw *forms.ScanA_v1a) {
	if len(sw.Angles) == 0 {
		return
	}
	// A sweep that is mostly silence is not evidence of open space, and
	// matching against it puts the vehicle wherever the few returns happen to
	// fit. Better to skip it and say so through the coverage figure.
	if frac := float64(sw.ValidCount()) / float64(len(sw.Angles)); frac < t.cfg.MinValidFraction {
		return
	}

	t.mu.Lock()
	first := t.integrated == 0
	prior := t.at
	dt := 0.0
	if !t.lastSweep.IsZero() {
		dt = sw.Timestamp.Sub(t.lastSweep).Seconds()
	}
	vx, vy, vtheta := t.vx, t.vy, t.vtheta
	g := t.g
	corrections := t.corrections
	t.mu.Unlock()

	// The wheels say how far the scanner moved since the last sweep, and that
	// motion is applied to where the map says the last sweep was taken. The
	// odometry's own position is never used: it lives in a frame that started
	// wherever the loader was switched on.
	odo, haveOdometry := t.odometryDelta(time.Now())
	// The wheels' distance in the lidar's metres (see wheelscale.go); the
	// turn is the wheels' or the gyro's, and is not scaled.
	raw, last := odo, prior
	if haveOdometry {
		f := t.wheels.factor()
		odo.x, odo.y = f*odo.x, f*odo.y
		prior = compose(prior, odo)
		t.mu.Lock()
		t.usingOdometry = true
		t.mu.Unlock()
	} else if dt > 0 && dt < 2 {
		// Constant velocity. Crude, and the reason a real odometry source is
		// worth having: it assumes the vehicle kept doing what it was doing.
		prior = pose{prior.x + vx*dt, prior.y + vy*dt, prior.theta + vtheta*dt}
		// With gyrodometry, the wheels may have failed while the gyro did
		// not; then at least the turn is measured rather than assumed.
		if t.haveGyroTurn {
			prior.theta = wrapAngle(t.at.theta + t.gyroTurn)
		}
	}
	t.haveGyroTurn = false

	at, sharp := prior, true
	wallsHeading := false // in a corridor, the walls set the heading
	ranged := false       // the wheels' scale was measured on this sweep (below)
	if !first {
		m := g.match(prior, sw.Angles, sw.Distances, sw.Valid, t.cfg.Search)
		at, sharp = m.at, m.sharp

		if !sharp {
			if haveOdometry {
				// The view cannot pin the vehicle down, so the matcher cannot
				// improve on odometry and trying makes it worse: it would slide
				// the pose along whichever direction the map is indifferent to.
				// Take the odometry's position along that direction.
				at = prior
				// Across it the walls do fix the position, and the wheels'
				// heading error, a degree say, turns into 0.3 m of sideways
				// drift in 18 m. Driven down twice, a corridor then came out
				// with each wall drawn twice. So where the view leaves only
				// one direction free, the match sets the position across it.
				axis, corridor := g.corridorAxis(m.at, m.score, sw.Angles, sw.Distances, sw.Valid)
				if corridor && t.cfg.crossTrackFromWalls() {
					ux, uy := math.Cos(axis), math.Sin(axis)
					along := (prior.x-m.at.x)*ux + (prior.y-m.at.y)*uy
					at.x, at.y = m.at.x+along*ux, m.at.y+along*uy
				}
				// The heading is another matter. Parallel walls say nothing
				// about how far along them the vehicle is, but exactly which
				// way it faces, and the wheels are worst at precisely that: a
				// few millimetres of tyre or a moment of slip is a turn that
				// never happened, and it bends every wall drawn after it. So
				// where the walls fix the heading they set it, and the wheels
				// keep only what the walls cannot see.
				if m.headingSharp && t.cfg.headingFromWalls() {
					at.theta = m.at.theta
					wallsHeading = true
					t.mu.Lock()
					t.wallHeadings++
					n := t.wallHeadings
					t.mu.Unlock()
					if n == 1 || n%500 == 0 {
						log.Printf("cartographer: in a corridor — heading from the walls, and the position across it where they fix it; along it from the wheels (%d sweeps)", n)
					}
				}
			} else {
				// Nothing to fall back on. Refusing to map is the honest
				// answer: a corridor mapped from a pose that cannot be known
				// comes out the wrong length, and looks entirely convincing.
				t.mu.Lock()
				t.degenerate++
				n := t.degenerate
				t.mu.Unlock()
				if n == 1 || n%50 == 0 {
					log.Printf("cartographer: the view does not fix the vehicle's position (%d sweeps skipped) — this needs odometry, not a better guess", n)
				}
				return
			}
		}
	}
	// The wheels' scale, measured along the way the vehicle is going: a ray
	// along its heading meets a fixed wall as much nearer as it went (see
	// wheelscale.go). Only while it goes straight, by the odometry's own
	// turn; a turn ends the stretch.
	if !first && haveOdometry && t.cfg.AlongRangeMetres > 0 && math.Abs(raw.theta) < maxRangingTurn {
		axis := t.wheels.laneAxis(at.theta)
		c, s := math.Cos(last.theta), math.Sin(last.theta)
		rawAlong := (c*raw.x-s*raw.y)*math.Cos(axis) + (s*raw.x+c*raw.y)*math.Sin(axis)
		ahead, behind := laneRanges(at, axis, sw.Angles, sw.Distances, sw.Valid, t.cfg.AlongRangeMetres)
		ranged = true
		if t.wheels.observe(axis, rawAlong, ahead, behind) && (t.wheels.updates == 1 || t.wheels.updates%20 == 0) {
			log.Printf("cartographer: the wheels' distance is scaled by %.3f, measured against the walls ahead and behind (%d stretches)", t.wheels.scale, t.wheels.updates)
		}
	}
	if !ranged {
		t.wheels.have = false // turning, or no wheels: the stretch ends here
	}

	t.mu.Lock()
	defer t.mu.Unlock()

	// A loop closure redrew the map while this sweep was being matched
	// against the old one. The pose it was given is in the old map's terms,
	// so it moves by what the closure did to the vehicle, and the sweep goes
	// into the new grid.
	if t.corrections != corrections {
		at = compose(compose(t.corrections, inverse(corrections)), at)
		g = t.g
	}

	// The motion since the last sweep counts toward the edge to the next
	// keyframe whether or not this sweep is drawn: the vehicle moved either way.
	// How it was placed is how far the step may be off: see memory.step.
	if t.mem != nil && !first {
		how := byConstantVelocity
		switch {
		case sharp:
			how = byMatch
		case wallsHeading:
			how = byWallsHeading
		case haveOdometry:
			how = byWheels
		}
		t.mem.step(t.at, at, how)
	}

	t.growToward(g, t.at, at)

	// How far the vehicle has come since the last sweep drawn, not since the
	// last sweep. Measured from the last sweep, a vehicle under half a metre a
	// second moves less than MinTravelMetres between two sweeps at 5 Hz, and
	// nothing it saw was drawn: on 30 November, in a U-turn at a quarter of a
	// metre a second, no sweep was drawn for 10 s, the matcher slid against a
	// map that had stopped growing, the keyframes came 2.5 m apart, and of the
	// drive's sweeps fewer than half reached the map.
	moved := math.Hypot(at.x-t.drawn.x, at.y-t.drawn.y)
	turned := math.Abs(wrapAngle(at.theta-t.drawn.theta)) * 180 / math.Pi
	if first || moved >= t.cfg.MinTravelMetres || turned >= t.cfg.MinTurnDegrees {
		t.growToFit(g, at, sw.Angles, sw.Distances, sw.Valid)
		g.integrate(at, sw.Angles, sw.Distances, sw.Valid)
		t.drawn = at
		t.integrated++
		if t.mem != nil {
			t.mem.keep(at, sw)
		}
	}

	if dt > 0 {
		t.vx = (at.x - t.at.x) / dt
		t.vy = (at.y - t.at.y) / dt
		t.vtheta = wrapAngle(at.theta-t.at.theta) / dt
	}
	t.at = at
	t.lastSweep = sw.Timestamp
}

// growToward grows g ahead of a vehicle that moved from one pose to the next:
// each edge it is within GrowMarginMetres of and driving toward moves out by
// GrowStepMetres, or by as many steps as it takes to put it GrowMarginMetres
// away again. An edge the vehicle is driving away from, or along, stays put,
// so the map grows the way the vehicle goes and not round wherever it stops
// near an edge. A vehicle outside the grid altogether, as a loop closure can
// leave it, grows it whichever way it is going: a sweep from outside the grid
// is not drawn at all. Under the lock.
func (t *Traits) growToward(g *grid, from, to pose) {
	step, margin := t.cfg.GrowStepMetres, t.cfg.GrowMarginMetres
	if step <= 0 {
		return
	}
	x0, y0, x1, y1 := g.bounds()
	dx, dy := to.x-from.x, to.y-from.y
	need := func(room, toward float64) bool { return room < 0 || (room < margin && toward > 0) }
	// The box the grid must cover; cover grows each side it does not reach
	// in whole steps.
	bx0, by0, bx1, by1 := x0, y0, x1, y1
	if need(to.x-x0, -dx) {
		bx0 = to.x - margin
	}
	if need(x1-to.x, dx) {
		bx1 = to.x + margin
	}
	if need(to.y-y0, -dy) {
		by0 = to.y - margin
	}
	if need(y1-to.y, dy) {
		by1 = to.y + margin
	}
	if g.cover(bx0, by0, bx1, by1, step) {
		logGrowth(g, to, "the vehicle came near an edge")
	}
}

// growToFit grows g, in GrowStepMetres steps, until every valid return within
// GrowFitMetres of the sensor at p lands inside it, a cell to spare. Returns
// further out do not grow it: there the beam counts a quarter (see
// grid.freeRange), and a stray return 40 m off would grow the map by a room
// that is not there. Under the lock.
func (t *Traits) growToFit(g *grid, p pose, angles, distances []float64, valid []bool) {
	step, reach := t.cfg.GrowStepMetres, t.cfg.GrowFitMetres
	if step <= 0 || reach <= 0 {
		return
	}
	x0, y0, x1, y1 := g.bounds()
	for i := range angles {
		if i >= len(valid) || i >= len(distances) || !valid[i] || distances[i] > reach {
			continue
		}
		wx, wy := project(p, angles[i], distances[i])
		x0, x1 = math.Min(x0, wx-g.res), math.Max(x1, wx+g.res)
		y0, y1 = math.Min(y0, wy-g.res), math.Max(y1, wy+g.res)
	}
	if g.cover(x0, y0, x1, y1, step) {
		logGrowth(g, p, "returns fell outside it")
	}
}

func logGrowth(g *grid, at pose, why string) {
	x0, y0, x1, y1 := g.bounds()
	log.Printf("cartographer: the map has grown to %.0f × %.0f m (x %.0f to %.0f, y %.0f to %.0f): %s, the vehicle at x=%.2f y=%.2f",
		x1-x0, y1-y0, x0, x1, y0, y1, why, at.x, at.y)
}

// snapshot writes the picture a person looks at.
func (t *Traits) snapshot(ctx context.Context) {
	tick := time.NewTicker(time.Duration(t.cfg.PGMIntervalS) * time.Second)
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-tick.C:
			t.mu.RLock()
			n := t.integrated
			err := t.g.writePGM(t.cfg.PGMPath)
			at := t.at
			t.mu.RUnlock()
			if err != nil {
				log.Printf("cartographer: cannot write %s: %v", t.cfg.PGMPath, err)
				continue
			}
			if n > 0 {
				log.Printf("cartographer: %d sweeps mapped, at x=%.2f y=%.2f heading=%.0f°  → %s",
					n, at.x, at.y, at.theta*180/math.Pi, t.cfg.PGMPath)
			}
		}
	}
}

func wrapAngle(a float64) float64 {
	for a > math.Pi {
		a -= 2 * math.Pi
	}
	for a < -math.Pi {
		a += 2 * math.Pi
	}
	return a
}

//-------------------------------------The services

func (t *Traits) mapService(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		http.Error(w, "Method is not supported.", http.StatusNotFound)
		return
	}
	t.mu.RLock()
	f := t.g.form()
	n := t.integrated
	t.mu.RUnlock()

	if n == 0 {
		http.Error(w, "nothing has been mapped yet", http.StatusServiceUnavailable)
		return
	}
	f.Frame = t.frame
	f.Timestamp = time.Now()
	usecases.HTTPProcessGetRequest(w, r, &f)
}

// poseService answers where the sensor is believed to be — and refuses to
// answer before anything has been mapped, because the starting pose is an
// assumption rather than a measurement and a consumer cannot tell the two apart
// from the numbers alone.
func (t *Traits) poseService(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		http.Error(w, "Method is not supported.", http.StatusNotFound)
		return
	}
	t.mu.RLock()
	at, n, last := t.at, t.integrated, t.lastSweep
	t.mu.RUnlock()

	if n == 0 {
		http.Error(w, "no pose yet: nothing has been mapped", http.StatusServiceUnavailable)
		return
	}
	f := forms.PoseA_v1a{}
	f.NewForm()
	f.X, f.Y = at.x, at.y
	f.Heading = at.theta * 180 / math.Pi
	f.Frame = t.frame
	f.DistanceUnit = unitMetre
	f.AngleUnit = unitDegree
	f.Timestamp = last
	usecases.HTTPProcessGetRequest(w, r, &f)
}

func (t *Traits) coverageService(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		http.Error(w, "Method is not supported.", http.StatusNotFound)
		return
	}
	t.mu.RLock()
	seen := 0
	for _, v := range t.g.cells {
		if v != 0 {
			seen++
		}
	}
	total := len(t.g.cells)
	t.mu.RUnlock()

	f := forms.SignalA_v1a{}
	f.NewForm()
	if total > 0 {
		f.Value = 100 * float64(seen) / float64(total)
	}
	f.Unit = unitPct
	f.Timestamp = time.Now()
	usecases.HTTPProcessGetRequest(w, r, &f)
}
