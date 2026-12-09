package mapper

import (
	"math"
	"testing"
	"time"

	"lidartest/internal/cloud"
	"lidartest/internal/geom"
	"lidartest/internal/lidar"
	"lidartest/internal/rig"
)

type fixed geom.Quat

func (f fixed) At(time.Time) (geom.Quat, bool) { return geom.Quat(f), true }

// levelQuat is the IMU orientation for which the lidar frame equals the world frame.
func levelQuat() geom.Quat {
	// q maps sensor axes to world; sensor axes in lidar terms: +X right, +Y down, +Z forward.
	return geom.QuatFromColumns(geom.Vec3{Y: -1}, geom.Vec3{Z: -1}, geom.Vec3{X: 1})
}

func waitFor(t *testing.T, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for !cond() {
		if time.Now().After(deadline) {
			t.Fatal("timed out")
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func TestLevelQuat(t *testing.T) {
	q := levelQuat()
	for _, v := range []geom.Vec3{rig.Forward, rig.Left, rig.Up} {
		if got := rig.LidarToWorld(q, v); math.Abs(got.X-v.X)+math.Abs(got.Y-v.Y)+math.Abs(got.Z-v.Z) > 1e-9 {
			t.Fatalf("lidar %+v -> world %+v", v, got)
		}
	}
}

func TestFiltersAndPause(t *testing.T) {
	c := cloud.New(0.01, 100)
	m := New(c, fixed(levelQuat()))
	m.SetMatching(false)
	m.revCount = warmupRevs // skip warm-up in tests
	m.OnSample(lidar.Sample{Start: true, AngleDeg: 0, DistM: 2, Quality: 30})
	m.OnSample(lidar.Sample{AngleDeg: 10, DistM: 0.05, Quality: 30}) // too close
	m.OnSample(lidar.Sample{AngleDeg: 20, DistM: 0, Quality: 0})     // no return
	m.OnSample(lidar.Sample{Start: true, AngleDeg: 0, DistM: 2, Quality: 30})
	waitFor(t, func() bool { n, _ := c.Len(); return n > 0 })

	p := c.Since(0, 10, nil)
	if len(p) != 1 || math.Abs(float64(p[0].X)-2) > 1e-6 || math.Abs(float64(p[0].Y)) > 1e-6 {
		t.Fatalf("points %+v, want one at (2, 0, 0)", p)
	}

	m.SetPaused(true)
	m.OnSample(lidar.Sample{AngleDeg: 90, DistM: 3, Quality: 30})
	m.OnSample(lidar.Sample{Start: true, AngleDeg: 0, DistM: 2, Quality: 30})
	time.Sleep(50 * time.Millisecond)
	if n, _ := c.Len(); n != 1 {
		t.Fatalf("paused mapper added points: %d", n)
	}
}

// Room walls for ray casting: 6×4 m with a pillar.
var walls = [][2][2]float64{
	{{-2.5, -1.7}, {3.5, -1.7}}, {{3.5, -1.7}, {3.5, 2.3}}, {{3.5, 2.3}, {-2.5, 2.3}}, {{-2.5, 2.3}, {-2.5, -1.7}},
	{{1.2, 0.8}, {1.6, 0.8}}, {{1.6, 0.8}, {1.6, 1.2}}, {{1.6, 1.2}, {1.2, 1.2}}, {{1.2, 1.2}, {1.2, 0.8}},
}

// simRevolution simulates one lidar revolution from (x, y) with true yaw psi.
func simRevolution(x, y, psi float64) []lidar.Sample {
	var out []lidar.Sample
	for i := 0; i < 500; i++ {
		a := float64(i) * 360 / 500
		d := rig.ScanPoint(a, 1) // direction in the lidar frame
		s, c := math.Sincos(psi)
		dx, dy := c*d.X-s*d.Y, s*d.X+c*d.Y
		best := math.Inf(1)
		for _, w := range walls {
			ex, ey := w[1][0]-w[0][0], w[1][1]-w[0][1]
			den := dx*ey - dy*ex
			if math.Abs(den) < 1e-12 {
				continue
			}
			t := ((w[0][0]-x)*ey - (w[0][1]-y)*ex) / den
			u := ((w[0][0]-x)*dy - (w[0][1]-y)*dx) / den
			if t > 0 && u >= 0 && u <= 1 && t < best {
				best = t
			}
		}
		out = append(out, lidar.Sample{AngleDeg: a, DistM: best, Quality: 30, Start: i == 0})
	}
	return out
}

func TestTracksMotionAndYawDrift(t *testing.T) {
	c := cloud.New(0.02, 1_000_000)
	m := New(c, fixed(levelQuat())) // the IMU always reports yaw 0
	m.revCount = warmupRevs         // skip warm-up in tests
	feed := func(rev []lidar.Sample) {
		for _, s := range rev {
			m.OnSample(s)
		}
	}
	feed(simRevolution(0, 0, 0))
	// The rig moves 10 cm / 5 cm and actually turns 2°, which the IMU misses.
	feed(simRevolution(0.10, 0.05, 2*math.Pi/180))
	feed(simRevolution(0.10, 0.05, 2*math.Pi/180)[:1]) // start of next revolution flushes it
	waitFor(t, func() bool { return m.Stats().Attempted })

	st, p := m.Stats(), m.Pose()
	if !st.Matched {
		t.Fatalf("match rejected: %+v", st)
	}
	if d := math.Hypot(p.X-0.10, p.Y-0.05); d > 0.015 {
		t.Errorf("position error %.3f m: %+v", d, p)
	}
	if d := math.Abs(p.Theta*180/math.Pi - 2); d > 0.4 {
		t.Errorf("yaw correction %.2f°, want 2°", p.Theta*180/math.Pi)
	}
}
