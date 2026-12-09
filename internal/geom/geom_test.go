package geom

import (
	"math"
	"testing"
)

func near(a, b Vec3) bool {
	return math.Abs(a.X-b.X) < 1e-9 && math.Abs(a.Y-b.Y) < 1e-9 && math.Abs(a.Z-b.Z) < 1e-9
}

func TestRotate(t *testing.T) {
	// 90 degrees about Z maps X -> Y.
	h := math.Sqrt(0.5)
	q := Quat{W: h, Z: h}
	if got := q.Rotate(Vec3{X: 1}); !near(got, Vec3{Y: 1}) {
		t.Fatalf("got %+v", got)
	}
	// 90 degrees about X maps Y -> Z.
	q = Quat{W: h, X: h}
	if got := q.Rotate(Vec3{Y: 1}); !near(got, Vec3{Z: 1}) {
		t.Fatalf("got %+v", got)
	}
}

func TestSlerp(t *testing.T) {
	h := math.Sqrt(0.5)
	a, b := Identity, Quat{W: h, Z: h} // 0 and 90 degrees about Z
	mid := Slerp(a, b, 0.5)
	got := mid.Rotate(Vec3{X: 1})
	want := Vec3{X: math.Cos(math.Pi / 4), Y: math.Sin(math.Pi / 4)}
	if !near(got, want) {
		t.Fatalf("slerp midpoint rotates X to %+v, want %+v", got, want)
	}
	// Opposite-sign representation of b must give the same result.
	if got2 := Slerp(a, Quat{-b.W, -b.X, -b.Y, -b.Z}, 0.5).Rotate(Vec3{X: 1}); !near(got2, want) {
		t.Fatalf("short-arc handling: %+v", got2)
	}
}

func TestQuatFromColumnsAndMul(t *testing.T) {
	// Cyclic permutation X->Y, Y->Z, Z->X (all four branches are exercised by the cases below).
	cases := [][3]Vec3{
		{{Y: 1}, {Z: 1}, {X: 1}},
		{{X: 1}, {Y: -1}, {Z: -1}}, // 180° about X
		{{X: -1}, {Y: 1}, {Z: -1}}, // 180° about Y
		{{X: -1}, {Y: -1}, {Z: 1}}, // 180° about Z
		{{X: 1}, {Y: 1}, {Z: 1}},   // identity
	}
	for _, c := range cases {
		q := QuatFromColumns(c[0], c[1], c[2])
		for i, axis := range []Vec3{{X: 1}, {Y: 1}, {Z: 1}} {
			if got := q.Rotate(axis); !near(got, c[i]) {
				t.Fatalf("columns %+v: axis %d -> %+v", c, i, got)
			}
		}
	}
	a := AxisAngle(Vec3{Z: 1}, math.Pi/2)
	b := AxisAngle(Vec3{X: 1}, math.Pi/2)
	v := Vec3{Y: 1}
	if got, want := a.Mul(b).Rotate(v), a.Rotate(b.Rotate(v)); !near(got, want) {
		t.Fatalf("Mul: %+v vs %+v", got, want)
	}
}
