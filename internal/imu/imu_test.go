package imu

import (
	"math"
	"testing"
	"time"

	"lidartest/internal/geom"
)

func TestParse(t *testing.T) {
	s, err := parse("Q,0.71863,-0.69537,-0.00830,0.00006,359.94,0.62,88.06,0,3,1,2")
	if err != nil || s.HasAcc || s.CalAcc != 1 || s.CalMag != 2 {
		t.Fatalf("old format: %+v %v", s, err)
	}
	s, err = parse("Q,1,0,0,0,0,0,0,3,3,3,3,0.42,-11.92,0.30")
	if err != nil || !s.HasAcc || s.Acc.Y != -11.92 {
		t.Fatalf("new format: %+v %v", s, err)
	}
	if _, err := parse("Q,1,2,3"); err == nil {
		t.Fatal("expected error for short line")
	}
}

func TestAtInterpolates(t *testing.T) {
	r := NewReader("", 0)
	t0 := time.Now()
	h := math.Sqrt(0.5)
	r.history[0] = stamped{t0, geom.Identity}
	r.history[1] = stamped{t0.Add(100 * time.Millisecond), geom.Quat{W: h, Z: h}}
	r.histN = 2

	q, ok := r.At(t0.Add(50 * time.Millisecond))
	v := q.Rotate(geom.Vec3{X: 1})
	if !ok || math.Abs(v.X-v.Y) > 1e-9 || v.X < 0.7 {
		t.Fatalf("midpoint rotates X to %+v", v)
	}
	if q, _ := r.At(t0.Add(time.Second)); q != (geom.Quat{W: h, Z: h}) {
		t.Fatalf("future time should clamp to newest, got %+v", q)
	}
	if q, _ := r.At(t0.Add(-time.Second)); q != geom.Identity {
		t.Fatalf("past time should clamp to oldest, got %+v", q)
	}
}
