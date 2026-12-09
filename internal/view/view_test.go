package view

import (
	"math"
	"testing"

	"lidartest/internal/geom"
)

// Projection maths only; no ebiten images are created.
func TestProjectUnprojectRoundTrip(t *testing.T) {
	for _, mode := range []Mode{TopDown, Isometric} {
		r := &Renderer{Mode: mode, Scale: 50, PanX: 13, PanY: -7, Azimuth: 0.4, w: 800, h: 600}
		p := geom.Vec3{X: 1.5, Y: -2.25}
		sx, sy := r.Project(p)
		x, y := r.Unproject(float64(sx), float64(sy))
		if math.Abs(x-p.X) > 1e-3 || math.Abs(y-p.Y) > 1e-3 {
			t.Errorf("%v: round trip gave (%.4f, %.4f), want (%.4f, %.4f)", mode, x, y, p.X, p.Y)
		}
	}
}

func TestTopDownNorthIsUp(t *testing.T) {
	r := &Renderer{Mode: TopDown, Scale: 10, w: 100, h: 100}
	_, y := r.Project(geom.Vec3{Y: 1})
	if y >= 50 {
		t.Fatalf("north should be above centre, got y=%v", y)
	}
}

func TestIsoUpIsUp(t *testing.T) {
	r := &Renderer{Mode: Isometric, Scale: 10, w: 100, h: 100}
	_, y := r.Project(geom.Vec3{Z: 1})
	if y >= 50 {
		t.Fatalf("higher points should be higher on screen, got y=%v", y)
	}
}

func TestZoomAtKeepsPointFixed(t *testing.T) {
	r := &Renderer{Mode: TopDown, Scale: 50, w: 800, h: 600}
	x0, y0 := r.Unproject(600, 100)
	r.ZoomAt(600, 100, 1.7)
	x1, y1 := r.Unproject(600, 100)
	if math.Abs(x0-x1) > 1e-9 || math.Abs(y0-y1) > 1e-9 {
		t.Fatalf("zoom moved the point under the cursor: (%v,%v) -> (%v,%v)", x0, y0, x1, y1)
	}
}

func TestIsoAt90IsTopDown(t *testing.T) {
	td := &Renderer{Mode: TopDown, Scale: 30, Azimuth: 0.7, w: 640, h: 480}
	iso := &Renderer{Mode: Isometric, Scale: 30, Azimuth: 0.7, Elevation: MaxElevation, w: 640, h: 480}
	p := geom.Vec3{X: 2, Y: -1, Z: 0.3}
	x0, y0 := td.Project(p)
	x1, y1 := iso.Project(p)
	if math.Abs(float64(x0-x1)) > 0.01 || math.Abs(float64(y0-y1)) > 0.6 { // 89° vs 90°
		t.Fatalf("top-down (%v,%v) vs iso at max elevation (%v,%v)", x0, y0, x1, y1)
	}
}

func TestOrbitClampsElevation(t *testing.T) {
	r := &Renderer{Mode: Isometric, Elevation: 0.5}
	r.Orbit(0.1, 10)
	if r.Elevation != MaxElevation {
		t.Fatalf("elevation %v not clamped to max", r.Elevation)
	}
	r.Orbit(0, -10)
	if r.Elevation != MinElevation {
		t.Fatalf("elevation %v not clamped to min", r.Elevation)
	}
}

func TestViewDirIsPerpendicularToScreen(t *testing.T) {
	r := &Renderer{Mode: Isometric, Scale: 1, Azimuth: 1.1, Elevation: 0.6}
	d := r.ViewDir()
	x, y := r.ProjectDir(d)
	if math.Hypot(float64(x), float64(y)) > 1e-5 {
		t.Fatalf("view direction should project to a point, got (%v, %v)", x, y)
	}
}
