package rig

import (
	"math"
	"testing"

	"lidartest/internal/geom"
)

func near(a, b geom.Vec3) bool {
	return math.Abs(a.X-b.X) < 1e-3 && math.Abs(a.Y-b.Y) < 1e-3 && math.Abs(a.Z-b.Z) < 1e-3
}

func TestMountIsRotation(t *testing.T) {
	// forward x left must equal up (right-handed) in the sensor frame too.
	f, l, u := LidarToSensor(Forward), LidarToSensor(Left), LidarToSensor(Up)
	if !near(f.Cross(l), u) {
		t.Fatalf("mount is not a proper rotation: %+v x %+v != %+v", f, l, u)
	}
}

func TestMeasuredOrientation(t *testing.T) {
	// Quaternion measured with the rig standing on the desk: lidar up must map to world up.
	q := geom.Quat{W: 0.71863, X: -0.69537, Y: -0.00830, Z: 0.00006}.Normalize()
	up := LidarToWorld(q, Up)
	if up.Z < 0.99 {
		t.Fatalf("lidar up in world = %+v, want ~(0,0,1)", up)
	}
	if fw := LidarToWorld(q, Forward); math.Abs(fw.Z) > 0.05 {
		t.Fatalf("lidar forward should be horizontal, got %+v", fw)
	}
}

func TestScanPoint(t *testing.T) {
	// 90° clockwise from forward is to the right (-Y).
	if p := ScanPoint(90, 2); !near(p, geom.Vec3{Y: -2}) {
		t.Fatalf("got %+v", p)
	}
}
