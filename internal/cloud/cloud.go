// Package cloud stores a growing 3D point cloud, de-duplicated on a voxel grid so that
// rescanning the same surface does not add more points.
package cloud

import (
	"math"
	"sync"

	"lidartest/internal/geom"
)

// Point is a stored point in world coordinates (metres).
type Point struct{ X, Y, Z float32 }

// Cloud is safe for concurrent use: one writer (the lidar goroutine), many readers.
type Cloud struct {
	mu     sync.RWMutex
	voxel  float64
	max    int
	index  map[uint64]struct{}
	points []Point
	gen    int // incremented on Reset so readers know to start over
}

// New creates a cloud with the given voxel size (metres) and maximum number of points.
func New(voxel float64, max int) *Cloud {
	return &Cloud{voxel: voxel, max: max, index: make(map[uint64]struct{}, 1<<16)}
}

func (c *Cloud) key(p geom.Vec3) uint64 {
	const bias = 1 << 20 // 21 bits per axis: ±1M voxels
	q := func(v float64) uint64 { return uint64(int64(math.Floor(v/c.voxel))+bias) & (1<<21 - 1) }
	return q(p.X) | q(p.Y)<<21 | q(p.Z)<<42
}

// Add inserts p unless its voxel is already occupied or the cloud is full.
// It reports whether the point was added.
func (c *Cloud) Add(p geom.Vec3) bool {
	k := c.key(p)
	c.mu.Lock()
	defer c.mu.Unlock()
	if len(c.points) >= c.max {
		return false
	}
	if _, ok := c.index[k]; ok {
		return false
	}
	c.index[k] = struct{}{}
	c.points = append(c.points, Point{float32(p.X), float32(p.Y), float32(p.Z)})
	return true
}

// Len returns the number of points and the current generation.
func (c *Cloud) Len() (n, gen int) {
	c.mu.RLock()
	defer c.mu.RUnlock()
	return len(c.points), c.gen
}

// Full reports whether the cloud has reached its maximum size.
func (c *Cloud) Full() bool {
	c.mu.RLock()
	defer c.mu.RUnlock()
	return len(c.points) >= c.max
}

// Since appends up to limit points starting at index from to dst. Points are never
// reordered, so a reader can keep track of how far it has got.
func (c *Cloud) Since(from, limit int, dst []Point) []Point {
	c.mu.RLock()
	defer c.mu.RUnlock()
	if from >= len(c.points) {
		return dst
	}
	to := len(c.points)
	if limit < to-from { // written this way so that a huge limit cannot overflow
		to = from + limit
	}
	return append(dst, c.points[from:to]...)
}

// Reset removes all points.
func (c *Cloud) Reset() {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.points = nil
	c.index = make(map[uint64]struct{}, 1<<16)
	c.gen++
}
