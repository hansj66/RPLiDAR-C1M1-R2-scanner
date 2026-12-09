// Package rig describes how the IMU is mounted on the lidar.
//
// Lidar frame (ROS convention): +X forward (the arrow on top of the RPLIDAR, its 0°
// direction), +Y left, +Z up. Scan angles from the C1 increase clockwise seen from above.
//
// The Adafruit BNO055 board is mounted vertically on the front of the lidar, component
// side facing forward and the pin header at the bottom. The BNO055's axes are then:
//
//	sensor +Z = lidar forward (out of the chip face)
//	sensor +Y = lidar down    (towards the pin header; gravity reads -g on Y at rest)
//	sensor +X = lidar right
package rig

import (
	"math"

	"lidartest/internal/geom"
)

// LidarToSensor maps a vector in the lidar frame to the IMU sensor frame.
func LidarToSensor(v geom.Vec3) geom.Vec3 {
	// lidar forward (x) -> sensor +Z, lidar left (y) -> sensor -X, lidar up (z) -> sensor -Y
	return geom.Vec3{X: -v.Y, Y: -v.Z, Z: v.X}
}

// LidarToWorld maps a lidar-frame vector into the world frame using the IMU orientation
// (q rotates sensor-frame vectors into the world frame; world +Z is up).
func LidarToWorld(q geom.Quat, v geom.Vec3) geom.Vec3 {
	return q.Rotate(LidarToSensor(v))
}

// Lidar frame axes.
var (
	Forward = geom.Vec3{X: 1}
	Left    = geom.Vec3{Y: 1}
	Up      = geom.Vec3{Z: 1}
)

// ScanPoint converts an RPLIDAR measurement (angle in degrees clockwise from forward,
// distance in metres) into a point in the lidar frame.
func ScanPoint(angleDeg, dist float64) geom.Vec3 {
	a := angleDeg * math.Pi / 180
	return geom.Vec3{X: dist * math.Cos(a), Y: -dist * math.Sin(a)}
}
