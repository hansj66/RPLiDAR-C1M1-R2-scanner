// Package view renders a point cloud with ebiten in a top-down or orbiting isometric
// (orthographic) projection.
//
// While the view is still, points are painted incrementally onto a persistent layer: each
// frame only the points added since the last frame are drawn. While the view is moving
// (dragging, auto-rotate), a decimated subset of the cloud is drawn straight to the screen
// every frame, and the layer is rebuilt once the view settles.
package view

import (
	"image"
	"image/color"
	"math"
	"time"

	"github.com/hajimehoshi/ebiten/v2"

	"lidartest/internal/cloud"
	"lidartest/internal/geom"
)

// Mode is the projection.
type Mode int

const (
	TopDown Mode = iota
	Isometric
)

func (m Mode) String() string {
	if m == TopDown {
		return "top-down"
	}
	return "isometric"
}

const (
	quadsPerBatch     = 10000  // 4 vertices, 6 indices each; indices must stay < 65536
	maxPointsPerFrame = 500000 // layer rebuild budget per frame
	lodTarget         = 200000 // max points drawn per frame while the view is moving
	settle            = 150 * time.Millisecond

	gizmoTurn = 30 * math.Pi / 180 // top-down gizmo is seen from slightly to the side

	MinElevation = 5 * math.Pi / 180
	MaxElevation = 89 * math.Pi / 180
)

// Renderer projects and paints points. It is not safe for concurrent use; call it from
// ebiten's Update/Draw.
type Renderer struct {
	Mode      Mode
	Scale     float64 // pixels per metre
	PanX      float64 // screen offset of the world origin from the centre, pixels
	PanY      float64
	Azimuth   float64 // rotation of the world about the vertical axis, radians
	Elevation float64 // isometric camera elevation above the horizon, radians
	PointSize float32 // pixels
	ZMin      float64 // height range for the colour map, metres
	ZMax      float64

	w, h  int
	layer *ebiten.Image
	white *ebiten.Image

	// Local copy of the cloud with precomputed colours.
	pts      []cloud.Point
	cols     [][3]float32
	gen      int
	colorKey [2]float64

	drawn      int // points painted on the layer
	last       viewKey
	lastChange time.Time

	verts []ebiten.Vertex
	idx   []uint16
}

type viewKey struct {
	mode                      Mode
	scale, panX, panY, az, el float64
	ps                        float32
}

// proj is the projection as an affine map: screen = c + A·(x, y, z).
type proj struct{ ax, ay, bx, by, bz, cx, cy float32 }

// New creates a renderer for a w×h pixel area.
func New(w, h int) *Renderer {
	img := ebiten.NewImage(3, 3)
	img.Fill(color.White)
	r := &Renderer{
		Mode: TopDown, Scale: 80, PointSize: 2, ZMin: -1.5, ZMax: 2.0,
		Azimuth: 0, Elevation: 35 * math.Pi / 180,
		w: w, h: h, layer: ebiten.NewImage(w, h),
		white: img.SubImage(image.Rect(1, 1, 2, 2)).(*ebiten.Image),
	}
	r.idx = make([]uint16, 0, quadsPerBatch*6)
	for i := 0; i < quadsPerBatch; i++ {
		b := uint16(i * 4)
		r.idx = append(r.idx, b, b+1, b+2, b+1, b+3, b+2)
	}
	return r
}

func (r *Renderer) elevation() float64 {
	if r.Mode == TopDown {
		return math.Pi / 2
	}
	return math.Max(MinElevation, math.Min(MaxElevation, r.Elevation))
}

// projection: rotate the world by Azimuth about Z, then look at it orthographically from
// the given elevation. Top-down is elevation 90° (north up).
func (r *Renderer) projection() proj {
	sa, ca := math.Sincos(r.Azimuth)
	se, ce := math.Sincos(r.elevation())
	s := r.Scale
	return proj{
		ax: float32(s * ca), ay: float32(-s * sa), // screen x = s·(x·cos a − y·sin a)
		bx: float32(-s * se * sa), by: float32(-s * se * ca), bz: float32(-s * ce),
		cx: float32(float64(r.w)/2 + r.PanX), cy: float32(float64(r.h)/2 + r.PanY),
	}
}

func (p proj) apply(x, y, z float32) (float32, float32) {
	return p.cx + p.ax*x + p.ay*y, p.cy + p.bx*x + p.by*y + p.bz*z
}

// Project maps a world point to screen coordinates.
func (r *Renderer) Project(p geom.Vec3) (float32, float32) {
	return r.projection().apply(float32(p.X), float32(p.Y), float32(p.Z))
}

// ProjectDir projects a direction (no translation, 1 pixel per metre). In top-down mode it
// uses a 35° elevation so that 3D directions stay readable (for the orientation gizmo).
func (r *Renderer) ProjectDir(v geom.Vec3) (float32, float32) {
	q := *r
	q.Scale, q.PanX, q.PanY, q.w, q.h = 1, 0, 0, 0, 0
	if q.Mode == TopDown {
		q.Mode, q.Elevation, q.Azimuth = Isometric, 35*math.Pi/180, q.Azimuth+gizmoTurn
	}
	return q.projection().apply(float32(v.X), float32(v.Y), float32(v.Z))
}

// ViewDir returns the world direction pointing into the screen, matching ProjectDir.
func (r *Renderer) ViewDir() geom.Vec3 {
	e, az := r.elevation(), r.Azimuth
	if r.Mode == TopDown {
		e, az = 35*math.Pi/180, az+gizmoTurn
	}
	sa, ca := math.Sincos(az)
	se, ce := math.Sincos(e)
	return geom.Vec3{X: sa * ce, Y: ca * ce, Z: -se} // screen-x × screen-y(down)
}

// Unproject maps a screen point back to the world plane z = 0.
func (r *Renderer) Unproject(sx, sy float64) (x, y float64) {
	cx, cy := float64(r.w)/2+r.PanX, float64(r.h)/2+r.PanY
	xr := (sx - cx) / r.Scale
	yr := -(sy - cy) / (r.Scale * math.Sin(r.elevation()))
	sa, ca := math.Sincos(-r.Azimuth)
	return xr*ca - yr*sa, xr*sa + yr*ca
}

// ZoomAt multiplies the scale by f keeping the screen point (sx, sy) fixed.
func (r *Renderer) ZoomAt(sx, sy, f float64) {
	cx, cy := float64(r.w)/2+r.PanX, float64(r.h)/2+r.PanY
	r.PanX += (sx - cx) * (1 - f)
	r.PanY += (sy - cy) * (1 - f)
	r.Scale *= f
}

// Orbit rotates the isometric view by the given azimuth and elevation deltas (radians).
func (r *Renderer) Orbit(dAz, dEl float64) {
	r.Azimuth = math.Mod(r.Azimuth+dAz, 2*math.Pi)
	r.Elevation = math.Max(MinElevation, math.Min(MaxElevation, r.Elevation+dEl))
}

// Moving reports whether the view changed recently (and is drawn at reduced detail).
func (r *Renderer) Moving() bool { return time.Since(r.lastChange) < settle }

// Pending reports how many points are not yet on the full-detail layer.
func (r *Renderer) Pending() int { return len(r.pts) - r.drawn }

// sync pulls new points from the cloud and colours them.
func (r *Renderer) sync(c *cloud.Cloud) {
	_, gen := c.Len()
	if gen != r.gen {
		r.pts, r.cols, r.gen, r.drawn = r.pts[:0], r.cols[:0], gen, 0
		r.layer.Clear()
	}
	if k := [2]float64{r.ZMin, r.ZMax}; k != r.colorKey {
		r.colorKey = k
		for i, p := range r.pts {
			r.cols[i] = heightColor3(float64(p.Z), r.ZMin, r.ZMax)
		}
		r.drawn = 0
		r.layer.Clear()
	}
	from := len(r.pts)
	r.pts = c.Since(from, math.MaxInt, r.pts)
	for _, p := range r.pts[from:] {
		r.cols = append(r.cols, heightColor3(float64(p.Z), r.ZMin, r.ZMax))
	}
}

// Draw paints the cloud onto dst.
func (r *Renderer) Draw(dst *ebiten.Image, c *cloud.Cloud) {
	r.sync(c)
	k := viewKey{r.Mode, r.Scale, r.PanX, r.PanY, r.Azimuth, r.elevation(), r.PointSize}
	if k != r.last {
		r.last, r.lastChange = k, time.Now()
		r.drawn = 0
		r.layer.Clear()
	}
	pr := r.projection()
	n := len(r.pts)

	if !r.Moving() && r.drawn < n {
		to := min(n, r.drawn+maxPointsPerFrame)
		r.paint(r.layer, pr, r.drawn, to, 1)
		r.drawn = to
	}
	if r.Moving() || n-r.drawn > 20000 {
		// Moving, or the layer is still being rebuilt: draw a decimated cloud directly.
		stride := max(1, (n+lodTarget-1)/lodTarget)
		r.paint(dst, pr, 0, n, stride)
		return
	}
	dst.DrawImage(r.layer, nil)
}

func (r *Renderer) paint(dst *ebiten.Image, pr proj, from, to, stride int) {
	half := r.PointSize / 2
	if stride > 1 {
		half *= 1.25 // slightly bigger points so the decimated cloud doesn't look sparse
	}
	r.verts = r.verts[:0]
	flush := func() {
		if len(r.verts) > 0 {
			dst.DrawTriangles(r.verts, r.idx[:len(r.verts)/4*6], r.white, nil)
			r.verts = r.verts[:0]
		}
	}
	for i := from; i < to; i += stride {
		p, c := r.pts[i], r.cols[i]
		x, y := pr.apply(p.X, p.Y, p.Z)
		if x < -half || y < -half || x > float32(r.w)+half || y > float32(r.h)+half {
			continue
		}
		v := ebiten.Vertex{SrcX: 1, SrcY: 1, ColorR: c[0], ColorG: c[1], ColorB: c[2], ColorA: 1}
		v.DstX, v.DstY = x-half, y-half
		r.verts = append(r.verts, v)
		v.DstX = x + half
		r.verts = append(r.verts, v)
		v.DstX, v.DstY = x-half, y+half
		r.verts = append(r.verts, v)
		v.DstX = x + half
		r.verts = append(r.verts, v)
		if len(r.verts) == quadsPerBatch*4 {
			flush()
		}
	}
	flush()
}

func heightColor3(z, zmin, zmax float64) [3]float32 {
	cr, cg, cb := HeightColor(z, zmin, zmax)
	return [3]float32{cr, cg, cb}
}

// HeightColor maps z within [zmin, zmax] onto a blue→cyan→green→yellow→red ramp.
func HeightColor(z, zmin, zmax float64) (float32, float32, float32) {
	t := (z - zmin) / (zmax - zmin)
	t = math.Max(0, math.Min(1, t))
	stops := [...][3]float64{
		{0.25, 0.35, 0.95}, {0.15, 0.80, 0.95}, {0.30, 0.90, 0.35}, {0.98, 0.85, 0.20}, {0.95, 0.30, 0.25},
	}
	f := t * float64(len(stops)-1)
	i := min(int(f), len(stops)-2)
	u := f - float64(i)
	a, b := stops[i], stops[i+1]
	return float32(a[0] + (b[0]-a[0])*u), float32(a[1] + (b[1]-a[1])*u), float32(a[2] + (b[2]-a[2])*u)
}
