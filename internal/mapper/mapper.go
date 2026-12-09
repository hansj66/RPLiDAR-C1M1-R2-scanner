// Package mapper turns lidar samples plus IMU orientation into world-frame points, and
// tracks the rig's position with 2D scan matching.
//
// Pipeline per lidar revolution:
//  1. Each sample is rotated into a level, rig-centred frame using the IMU orientation at
//     the time it was measured.
//  2. Points near the scan height form a 2D scan that is matched against the 2D map
//     (package slam), giving the rig's X/Y position and a correction to the IMU's yaw.
//  3. All points of the revolution are placed in the world with that pose and added to
//     the point cloud.
//
// Scan matching only runs while the lidar is roughly level. When it is tilted (sweeping
// floor and ceiling) the rig is assumed to stay where it is.
package mapper

import (
	"math"
	"sync"
	"sync/atomic"
	"time"

	"lidartest/internal/cloud"
	"lidartest/internal/geom"
	"lidartest/internal/lidar"
	"lidartest/internal/rig"
	"lidartest/internal/slam"
)

// Orientation looks up the IMU orientation at a given time.
type Orientation interface {
	At(t time.Time) (geom.Quat, bool)
}

const (
	MinRange = 0.15 // m; closer returns are the rig itself, cables or hands
	MaxRange = 12.0 // m; C1 rated range

	sliceHalfHeight = 0.6                // m; points this close to scan height are used for matching
	minMatchRange   = 0.3                // m
	maxMatchTilt    = 12 * math.Pi / 180 // only match when the scan plane is this level
	maxMapTilt      = 8 * math.Pi / 180  // only add to the 2D map when this level
	minPoints       = 60                 // minimum 2D points for a match
	minScore        = 0.40               // below this a match is rejected (good real matches score ~0.9)
	mapUpdateDist   = 0.05               // m moved before the 2D map is updated again
	mapUpdateAngle  = 1 * math.Pi / 180
	pathStep        = 0.05 // m between stored path points
	lostRecovery    = 3    // consecutive failed matches before searching a wider window
	maxSegmentGap   = 0.25 // m; consecutive hits closer than this are joined in the 2D map
	warmupRevs      = 10   // revolutions ignored while the lidar motor spins up

	gridRes   = 0.05 // m
	gridSize  = 60   // m
	gridSigma = 0.07 // m
)

var recoveryParams = slam.Params{
	LinearWindow: 0.6, AngularWindow: 30 * math.Pi / 180,
	CoarseAngle: 1 * math.Pi / 180, FineLinear: 0.01, FineAngle: 0.2 * math.Pi / 180,
}

// Stats describes the most recent revolution.
type Stats struct {
	Points2D  int     // points used for matching
	TiltDeg   float64 // scan plane tilt from level
	Attempted bool    // a match was attempted
	Matched   bool    // ... and accepted
	Score     float64 // match score 0..1
	Lost      int     // consecutive rejected matches
	MatchTime time.Duration
}

type revolution struct {
	pts  []geom.Vec3 // level, rig-centred points (before yaw correction and translation)
	upZ  float64     // sum of the lidar up vector's world Z over the samples
	nOri int
}

// Mapper accumulates points into a cloud.
type Mapper struct {
	Cloud *cloud.Cloud
	imu   Orientation

	revs     chan revolution
	resetReq atomic.Bool
	matching atomic.Bool
	paused   atomic.Bool

	// Owned by the lidar goroutine.
	cur revolution

	// Owned by the worker goroutine.
	grid        *slam.Grid
	pose, prev  slam.Pose2
	lastMapPose slam.Pose2
	lost        int
	revCount    int

	// Published snapshots, guarded by mu.
	mu       sync.Mutex
	pubPose  slam.Pose2
	stats    Stats
	lastScan []geom.Vec3
	path     []geom.Vec3
}

// New creates a mapper writing into c and starts its worker goroutine.
func New(c *cloud.Cloud, imu Orientation) *Mapper {
	m := &Mapper{Cloud: c, imu: imu, revs: make(chan revolution, 2)}
	m.matching.Store(true)
	m.resetState()
	go func() {
		for r := range m.revs {
			m.process(r)
		}
	}()
	return m
}

// OnSample handles one lidar sample. It is called from the lidar goroutine.
func (m *Mapper) OnSample(s lidar.Sample) {
	if s.Start && len(m.cur.pts) > 0 {
		select {
		case m.revs <- m.cur:
		default: // worker busy: drop this revolution rather than stall the lidar
		}
		m.cur = revolution{pts: make([]geom.Vec3, 0, 600)}
	}
	if !s.Valid() || s.DistM < MinRange || s.DistM > MaxRange {
		return
	}
	q, ok := m.imu.At(s.Time)
	if !ok {
		return
	}
	m.cur.pts = append(m.cur.pts, rig.LidarToWorld(q, rig.ScanPoint(s.AngleDeg, s.DistM)))
	m.cur.upZ += rig.LidarToWorld(q, rig.Up).Z
	m.cur.nOri++
}

func (m *Mapper) resetState() {
	m.grid = slam.NewGrid(gridRes, gridSize, gridSigma)
	m.pose, m.prev, m.lastMapPose, m.lost, m.revCount = slam.Pose2{}, slam.Pose2{}, slam.Pose2{}, 0, 0
	m.mu.Lock()
	m.pubPose, m.stats, m.lastScan, m.path = slam.Pose2{}, Stats{}, nil, []geom.Vec3{{}}
	m.mu.Unlock()
}

// process runs on the worker goroutine.
func (m *Mapper) process(r revolution) {
	if m.resetReq.Swap(false) {
		m.resetState()
		m.Cloud.Reset()
	}
	m.revCount++
	if m.revCount <= warmupRevs {
		return // first revolutions arrive while the motor is still spinning up
	}
	st := Stats{}
	if r.nOri > 0 {
		st.TiltDeg = math.Acos(math.Max(-1, math.Min(1, r.upZ/float64(r.nOri)))) * 180 / math.Pi
	}
	tilt := st.TiltDeg * math.Pi / 180

	var pts2 []slam.Vec2
	for _, v := range r.pts {
		if math.Abs(v.Z) < sliceHalfHeight {
			if d := math.Hypot(v.X, v.Y); d >= minMatchRange && d <= MaxRange {
				pts2 = append(pts2, slam.Vec2{X: v.X, Y: v.Y})
			}
		}
	}
	st.Points2D = len(pts2)
	enough := len(pts2) >= minPoints

	addToCloud := true
	if m.matching.Load() && !m.grid.Empty() && tilt <= maxMatchTilt && enough {
		// Damped constant-velocity prediction.
		guess := slam.Pose2{
			X:     m.pose.X + 0.5*(m.pose.X-m.prev.X),
			Y:     m.pose.Y + 0.5*(m.pose.Y-m.prev.Y),
			Theta: m.pose.Theta + 0.5*(m.pose.Theta-m.prev.Theta),
		}
		params := slam.DefaultParams
		if m.lost >= lostRecovery {
			guess, params = m.pose, recoveryParams
		}
		t0 := time.Now()
		est, score := m.grid.Match(pts2, guess, params)
		st.MatchTime = time.Since(t0)
		st.Attempted, st.Score = true, score
		if score >= minScore {
			m.prev, m.pose = m.pose, est
			m.lost = 0
			st.Matched = true
		} else {
			m.prev = m.pose
			m.lost++
			addToCloud = false // don't smear the map with a scan we couldn't place
		}
	} else {
		m.prev = m.pose
	}
	st.Lost = m.lost

	// Update the 2D map: first level scan, then whenever we have moved enough.
	if m.matching.Load() && tilt <= maxMapTilt && enough && (m.grid.Empty() || st.Matched) {
		moved := math.Hypot(m.pose.X-m.lastMapPose.X, m.pose.Y-m.lastMapPose.Y)
		turned := math.Abs(m.pose.Theta - m.lastMapPose.Theta)
		if m.grid.Empty() || moved >= mapUpdateDist || turned >= mapUpdateAngle {
			m.grid.AddScan(pts2, m.pose, maxSegmentGap)
			m.lastMapPose = m.pose
		}
	}

	world := make([]geom.Vec3, len(r.pts))
	for i, v := range r.pts {
		world[i] = m.toWorld(m.pose, v)
	}
	if addToCloud && !m.paused.Load() {
		for _, p := range world {
			m.Cloud.Add(p)
		}
	}

	m.mu.Lock()
	m.pubPose, m.stats, m.lastScan = m.pose, st, world
	if last := m.path[len(m.path)-1]; math.Hypot(m.pose.X-last.X, m.pose.Y-last.Y) >= pathStep {
		m.path = append(m.path, geom.Vec3{X: m.pose.X, Y: m.pose.Y})
	}
	m.mu.Unlock()
}

// toWorld applies the 2D pose (yaw correction + translation) to a level, rig-centred point.
func (m *Mapper) toWorld(p slam.Pose2, v geom.Vec3) geom.Vec3 {
	w := p.Apply(slam.Vec2{X: v.X, Y: v.Y})
	return geom.Vec3{X: w.X, Y: w.Y, Z: v.Z}
}

// Rotate applies the current yaw correction to a world-oriented direction (e.g. the
// lidar's forward vector from the IMU).
func (m *Mapper) Rotate(v geom.Vec3) geom.Vec3 {
	p := m.Pose()
	p.X, p.Y = 0, 0
	return m.toWorld(p, v)
}

// LastScan returns the world points of the most recent revolution.
func (m *Mapper) LastScan() []geom.Vec3 {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.lastScan
}

// Pose returns the current 2D pose estimate.
func (m *Mapper) Pose() slam.Pose2 {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.pubPose
}

// Position returns the rig position in the world frame.
func (m *Mapper) Position() geom.Vec3 {
	p := m.Pose()
	return geom.Vec3{X: p.X, Y: p.Y}
}

// Path returns the rig's trajectory.
func (m *Mapper) Path() []geom.Vec3 {
	m.mu.Lock()
	defer m.mu.Unlock()
	return append([]geom.Vec3(nil), m.path...)
}

// Stats returns statistics for the most recent revolution.
func (m *Mapper) Stats() Stats {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.stats
}

// Reset clears the point cloud, the 2D map and the pose (on the next revolution).
func (m *Mapper) Reset() { m.resetReq.Store(true) }

// SetMatching enables or disables scan matching. Disabled, the rig is assumed stationary.
func (m *Mapper) SetMatching(on bool) { m.matching.Store(on) }

// Matching reports whether scan matching is enabled.
func (m *Mapper) Matching() bool { return m.matching.Load() }

// SetPaused stops or resumes adding points to the cloud (the live scan still updates).
func (m *Mapper) SetPaused(p bool) { m.paused.Store(p) }

// Paused reports whether recording is paused.
func (m *Mapper) Paused() bool { return m.paused.Load() }
