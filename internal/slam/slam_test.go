package slam

import (
	"math"
	"math/rand"
	"testing"
)

// room is a 6×4 m rectangle centred on (0.5, 0.3) with a 0.6×0.4 m box inside it.
var room = [][2]Vec2{
	{{-2.5, -1.7}, {3.5, -1.7}}, {{3.5, -1.7}, {3.5, 2.3}}, {{3.5, 2.3}, {-2.5, 2.3}}, {{-2.5, 2.3}, {-2.5, -1.7}},
	{{1.2, 0.8}, {1.8, 0.8}}, {{1.8, 0.8}, {1.8, 1.2}}, {{1.8, 1.2}, {1.2, 1.2}}, {{1.2, 1.2}, {1.2, 0.8}},
}

// simulate casts n rays from pose and returns hits in the scan frame, with range noise.
func simulate(pose Pose2, n int, noise float64, rng *rand.Rand) []Vec2 {
	var out []Vec2
	for i := 0; i < n; i++ {
		a := float64(i) / float64(n) * 2 * math.Pi
		dx, dy := math.Cos(a+pose.Theta), math.Sin(a+pose.Theta)
		best := math.Inf(1)
		for _, w := range room {
			if t, ok := intersect(pose.X, pose.Y, dx, dy, w[0], w[1]); ok && t < best {
				best = t
			}
		}
		if math.IsInf(best, 1) {
			continue
		}
		r := best + rng.NormFloat64()*noise
		out = append(out, Vec2{r * math.Cos(a), r * math.Sin(a)})
	}
	return out
}

func intersect(ox, oy, dx, dy float64, a, b Vec2) (float64, bool) {
	ex, ey := b.X-a.X, b.Y-a.Y
	den := dx*ey - dy*ex
	if math.Abs(den) < 1e-12 {
		return 0, false
	}
	t := ((a.X-ox)*ey - (a.Y-oy)*ex) / den
	u := ((a.X-ox)*dy - (a.Y-oy)*dx) / den
	return t, t > 0 && u >= 0 && u <= 1
}

func TestMatchRecoversMotion(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	g := NewGrid(0.05, 20, 0.07)
	g.AddScan(simulate(Pose2{}, 500, 0.01, rng), Pose2{}, 0.25)

	truth := Pose2{X: 0.17, Y: -0.11, Theta: 3.5 * math.Pi / 180}
	scan := simulate(truth, 500, 0.01, rng)
	got, score := g.Match(scan, Pose2{}, DefaultParams) // guess: no motion
	if d := math.Hypot(got.X-truth.X, got.Y-truth.Y); d > 0.015 {
		t.Errorf("position error %.3f m: got %+v want %+v", d, got, truth)
	}
	if d := math.Abs(got.Theta-truth.Theta) * 180 / math.Pi; d > 0.4 {
		t.Errorf("heading error %.2f°", d)
	}
	if score < 0.5 {
		t.Errorf("score %.2f unexpectedly low", score)
	}
}

func TestTrackWalk(t *testing.T) {
	// Walk 2 m across the room in 5 cm / 0.5° steps, updating the map as we go.
	rng := rand.New(rand.NewSource(2))
	g := NewGrid(0.05, 20, 0.07)
	est, prev := Pose2{}, Pose2{}
	g.AddScan(simulate(est, 500, 0.01, rng), est, 0.25)
	for i := 1; i <= 40; i++ {
		truth := Pose2{X: 0.05 * float64(i), Y: 0.01 * float64(i), Theta: 0.5 * float64(i) * math.Pi / 180}
		guess := Pose2{2*est.X - prev.X, 2*est.Y - prev.Y, 2*est.Theta - prev.Theta} // constant velocity
		prev = est
		est, _ = g.Match(simulate(truth, 500, 0.01, rng), guess, DefaultParams)
		g.AddScan(simulate(truth, 500, 0.01, rng), est, 0.25)
	}
	truth := Pose2{X: 2, Y: 0.4, Theta: 20 * math.Pi / 180}
	if d := math.Hypot(est.X-truth.X, est.Y-truth.Y); d > 0.05 {
		t.Errorf("drift after 2 m: %.3f m (est %+v)", d, est)
	}
	if d := math.Abs(est.Theta-truth.Theta) * 180 / math.Pi; d > 1 {
		t.Errorf("heading drift %.2f°", d)
	}
}

func BenchmarkMatch(b *testing.B) {
	rng := rand.New(rand.NewSource(1))
	g := NewGrid(0.05, 40, 0.07)
	g.Add(simulate(Pose2{}, 500, 0.01, rng), Pose2{})
	scan := simulate(Pose2{X: 0.1, Y: 0.05, Theta: 0.03}, 400, 0.01, rng)
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		g.Match(scan, Pose2{}, DefaultParams)
	}
}
