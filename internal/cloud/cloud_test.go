package cloud

import (
	"math"
	"testing"

	"lidartest/internal/geom"
)

func TestVoxelDedup(t *testing.T) {
	c := New(0.02, 10)
	if !c.Add(geom.Vec3{X: 1.001, Y: -2.001, Z: 0.5}) {
		t.Fatal("first point should be added")
	}
	if c.Add(geom.Vec3{X: 1.005, Y: -2.005, Z: 0.505}) {
		t.Fatal("point in same voxel should be rejected")
	}
	if !c.Add(geom.Vec3{X: 1.03, Y: -2.001, Z: 0.5}) {
		t.Fatal("point in neighbouring voxel should be added")
	}
	if !c.Add(geom.Vec3{X: -1.001, Y: 2.001, Z: -0.5}) {
		t.Fatal("mirrored point should be a different voxel")
	}
	if n, _ := c.Len(); n != 3 {
		t.Fatalf("len %d", n)
	}
	if got := c.Since(1, 1, nil); len(got) != 1 || got[0].X < 1.02 {
		t.Fatalf("Since: %+v", got)
	}
	c.Reset()
	if n, gen := c.Len(); n != 0 || gen != 1 {
		t.Fatalf("after reset: n=%d gen=%d", n, gen)
	}
}

func TestMax(t *testing.T) {
	c := New(0.01, 2)
	c.Add(geom.Vec3{X: 0})
	c.Add(geom.Vec3{X: 1})
	if c.Add(geom.Vec3{X: 2}) || !c.Full() {
		t.Fatal("cloud should be full")
	}
}

func TestSinceUnlimited(t *testing.T) {
	c := New(0.01, 10)
	c.Add(geom.Vec3{X: 0})
	c.Add(geom.Vec3{X: 1})
	if got := c.Since(1, math.MaxInt, nil); len(got) != 1 {
		t.Fatalf("got %d points, want 1", len(got))
	}
}
