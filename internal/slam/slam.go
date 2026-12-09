// Package slam estimates the rig's horizontal position and a heading correction by
// matching each lidar revolution against a 2D map built from earlier revolutions.
//
// Method: correlative scan matching (Olson 2009). The map is a likelihood grid where each
// cell holds exp(-d²/2σ²) for the distance d to the nearest wall hit seen so far. A scan is
// scored by summing the likelihood at its points; the best pose is found by exhaustive
// search over a window around the predicted pose, first coarse (one cell, 1°) and then
// refined with bilinear interpolation.
//
// The IMU already provides roll and pitch (so scans can be levelled) and a yaw estimate;
// the matcher estimates X, Y and a yaw correction Theta on top of it.
package slam

import (
	"math"
)

// Vec2 is a 2D point in metres.
type Vec2 struct{ X, Y float64 }

// Pose2 is a 2D pose: translation in metres, rotation in radians.
type Pose2 struct{ X, Y, Theta float64 }

// Apply transforms a point from the scan frame into the map frame.
func (p Pose2) Apply(v Vec2) Vec2 {
	s, c := math.Sincos(p.Theta)
	return Vec2{p.X + c*v.X - s*v.Y, p.Y + s*v.X + c*v.Y}
}

// Grid is a square likelihood map centred on the origin.
type Grid struct {
	Res   float64 // metres per cell
	N     int     // cells per side
	lik   []float32
	R     int     // kernel radius in cells
	inv2s float64 // 1 / (2σ²) in cells⁻²
	empty bool
}

// NewGrid creates a grid of sizeM×sizeM metres with resolution res. sigma is the
// standard deviation of the hit likelihood kernel in metres.
func NewGrid(res, sizeM, sigma float64) *Grid {
	n := int(math.Ceil(sizeM / res))
	r := int(math.Ceil(3 * sigma / res))
	sc := sigma / res
	return &Grid{Res: res, N: n, lik: make([]float32, n*n), R: r, inv2s: 1 / (2 * sc * sc), empty: true}
}

// Empty reports whether nothing has been added yet.
func (g *Grid) Empty() bool { return g.empty }

// cell returns continuous cell coordinates for a map point.
func (g *Grid) cell(v Vec2) (float64, float64) {
	return v.X/g.Res + float64(g.N)/2, v.Y/g.Res + float64(g.N)/2
}

// Add inserts the scan points, transformed by pose, as wall hits. Each cell keeps the
// maximum over hits of exp(-d²/2σ²), with d measured from the exact hit position to the
// cell centre (not snapped to the grid, which would bias the match by up to half a cell).
func (g *Grid) Add(pts []Vec2, pose Pose2) {
	r := g.R
	for _, p := range pts {
		cx, cy := g.cell(pose.Apply(p))
		ix, iy := int(math.Floor(cx)), int(math.Floor(cy))
		if ix < r || iy < r || ix >= g.N-r || iy >= g.N-r {
			continue
		}
		for dy := -r; dy <= r; dy++ {
			ddy := float64(iy+dy) + 0.5 - cy
			row := (iy + dy) * g.N
			for dx := -r; dx <= r; dx++ {
				ddx := float64(ix+dx) + 0.5 - cx
				k := float32(math.Exp(-(ddx*ddx + ddy*ddy) * g.inv2s))
				if k > g.lik[row+ix+dx] {
					g.lik[row+ix+dx] = k
				}
			}
		}
		g.empty = false
	}
}

// AddScan inserts an ordered scan (consecutive points are neighbours in angle). Gaps of
// less than maxGap between consecutive points are treated as wall segments and filled in,
// so the likelihood does not ripple between the sparse hits on distant or oblique walls.
func (g *Grid) AddScan(pts []Vec2, pose Pose2, maxGap float64) {
	step := g.Res / 2
	dense := make([]Vec2, 0, len(pts)*2)
	for i, p := range pts {
		dense = append(dense, p)
		if i+1 == len(pts) {
			break
		}
		q := pts[i+1]
		d := math.Hypot(q.X-p.X, q.Y-p.Y)
		if d > maxGap || d <= step {
			continue
		}
		n := int(d / step)
		for k := 1; k < n; k++ {
			t := float64(k) / float64(n)
			dense = append(dense, Vec2{p.X + (q.X-p.X)*t, p.Y + (q.Y-p.Y)*t})
		}
	}
	g.Add(dense, pose)
}

// At returns the bilinearly interpolated likelihood at a map point.
func (g *Grid) At(v Vec2) float64 {
	cx, cy := g.cell(v)
	return g.bilinear(cx-0.5, cy-0.5)
}

func (g *Grid) bilinear(x, y float64) float64 {
	ix, iy := int(math.Floor(x)), int(math.Floor(y))
	if ix < 0 || iy < 0 || ix >= g.N-1 || iy >= g.N-1 {
		return 0
	}
	fx, fy := x-float64(ix), y-float64(iy)
	i := iy*g.N + ix
	a, b := float64(g.lik[i]), float64(g.lik[i+1])
	c, d := float64(g.lik[i+g.N]), float64(g.lik[i+g.N+1])
	return (a*(1-fx)+b*fx)*(1-fy) + (c*(1-fx)+d*fx)*fy
}

// Params controls the search.
type Params struct {
	LinearWindow  float64 // ± metres around the guess
	AngularWindow float64 // ± radians around the guess
	CoarseAngle   float64 // radians per coarse angular step
	FineLinear    float64 // metres per fine step
	FineAngle     float64 // radians per fine step
}

// DefaultParams suit a hand-carried rig at a 10 Hz scan rate.
var DefaultParams = Params{
	LinearWindow:  0.30,
	AngularWindow: 6 * math.Pi / 180,
	CoarseAngle:   1 * math.Pi / 180,
	FineLinear:    0.01,
	FineAngle:     0.2 * math.Pi / 180,
}

// Match finds the pose near guess that best aligns pts with the map. The score is the mean
// likelihood of the points (0..1); higher is better.
func (g *Grid) Match(pts []Vec2, guess Pose2, p Params) (Pose2, float64) {
	if len(pts) == 0 {
		return guess, 0
	}
	best, bestScore := g.coarse(pts, guess, p)
	return g.refine(pts, best, bestScore, p)
}

// coarse searches whole-cell translations and CoarseAngle rotations.
func (g *Grid) coarse(pts []Vec2, guess Pose2, p Params) (Pose2, float64) {
	nLin := int(math.Ceil(p.LinearWindow / g.Res))
	nAng := int(math.Ceil(p.AngularWindow / p.CoarseAngle))
	half := float64(g.N) / 2
	cells := make([]int, len(pts)) // flat cell index of each rotated point at zero offset
	best, bestScore := guess, -1.0
	for a := -nAng; a <= nAng; a++ {
		th := guess.Theta + float64(a)*p.CoarseAngle
		s, c := math.Sincos(th)
		valid := 0
		for _, v := range pts {
			x := int(math.Floor((guess.X+c*v.X-s*v.Y)/g.Res + half))
			y := int(math.Floor((guess.Y+s*v.X+c*v.Y)/g.Res + half))
			if x < nLin || y < nLin || x >= g.N-nLin || y >= g.N-nLin {
				continue // would leave the grid for some offsets
			}
			cells[valid] = y*g.N + x
			valid++
		}
		for dy := -nLin; dy <= nLin; dy++ {
			for dx := -nLin; dx <= nLin; dx++ {
				off := dy*g.N + dx
				sum := float32(0)
				for _, i := range cells[:valid] {
					sum += g.lik[i+off]
				}
				if sc := float64(sum) / float64(len(pts)); sc > bestScore {
					bestScore = sc
					best = Pose2{guess.X + float64(dx)*g.Res, guess.Y + float64(dy)*g.Res, th}
				}
			}
		}
	}
	return best, bestScore
}

// refine searches around the coarse result with sub-cell steps and bilinear lookups.
// Scores are only compared among refined candidates (the start pose is one of them), since
// interpolated and nearest-cell scores are on slightly different scales.
func (g *Grid) refine(pts []Vec2, start Pose2, _ float64, p Params) (Pose2, float64) {
	best, bestScore := start, -1.0
	nLin := int(math.Ceil(g.Res / p.FineLinear))
	nAng := int(math.Ceil(p.CoarseAngle / p.FineAngle))
	rot := make([]Vec2, len(pts))
	for a := -nAng; a <= nAng; a++ {
		th := start.Theta + float64(a)*p.FineAngle
		s, c := math.Sincos(th)
		for i, v := range pts {
			rot[i] = Vec2{c*v.X - s*v.Y, s*v.X + c*v.Y}
		}
		for dy := -nLin; dy <= nLin; dy++ {
			for dx := -nLin; dx <= nLin; dx++ {
				x0 := start.X + float64(dx)*p.FineLinear
				y0 := start.Y + float64(dy)*p.FineLinear
				sum := 0.0
				for _, v := range rot {
					sum += g.At(Vec2{x0 + v.X, y0 + v.Y})
				}
				if sc := sum / float64(len(pts)); sc > bestScore {
					bestScore, best = sc, Pose2{x0, y0, th}
				}
			}
		}
	}
	return best, bestScore
}
