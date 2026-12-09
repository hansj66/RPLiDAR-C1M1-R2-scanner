package main

import (
	"image/color"
	"math"
	"sort"

	"github.com/hajimehoshi/ebiten/v2"
	"github.com/hajimehoshi/ebiten/v2/ebitenutil"
	"github.com/hajimehoshi/ebiten/v2/vector"

	"lidartest/internal/geom"
	"lidartest/internal/rig"
	"lidartest/internal/view"
)

var (
	colBg     = color.RGBA{0x10, 0x12, 0x17, 0xff}
	colGrid   = color.RGBA{0x26, 0x2a, 0x33, 0xff}
	colGridHi = color.RGBA{0x45, 0x4b, 0x58, 0xff}
	colArrow  = color.RGBA{0xff, 0xb0, 0x20, 0xff}
	colScan   = color.RGBA{0xff, 0x5a, 0xa0, 0xff}
	colWarn   = color.RGBA{0xff, 0x70, 0x60, 0xff}
	colAxes   = [3]color.RGBA{
		{0xe0, 0x4a, 0x4a, 0xff}, // forward red
		{0x4a, 0xd0, 0x5a, 0xff}, // left green
		{0x4a, 0x8a, 0xf0, 0xff}, // up blue
	}
	worldAxes = [3]geom.Vec3{{X: 1}, {Y: 1}, {Z: 1}}
	lidarAxes = [3]geom.Vec3{rig.Forward, rig.Left, rig.Up}
)

// drawGrid draws a 1 m (or coarser, when zoomed out) grid on the z = 0 plane.
func drawGrid(dst *ebiten.Image, v *view.Renderer, w, h int) {
	minX, minY := math.Inf(1), math.Inf(1)
	maxX, maxY := math.Inf(-1), math.Inf(-1)
	for _, c := range [4][2]float64{{0, 0}, {float64(w), 0}, {0, float64(h)}, {float64(w), float64(h)}} {
		x, y := v.Unproject(c[0], c[1])
		minX, maxX = math.Min(minX, x), math.Max(maxX, x)
		minY, maxY = math.Min(minY, y), math.Max(maxY, y)
	}
	step := 1.0
	for (maxX-minX)/step > 120 || (maxY-minY)/step > 120 {
		step *= 5
	}
	line := func(a, b geom.Vec3, col color.Color) {
		x0, y0 := v.Project(a)
		x1, y1 := v.Project(b)
		vector.StrokeLine(dst, x0, y0, x1, y1, 1, col, false)
	}
	for x := math.Floor(minX/step) * step; x <= maxX; x += step {
		col := colGrid
		if x == 0 {
			col = colGridHi
		}
		line(geom.Vec3{X: x, Y: minY}, geom.Vec3{X: x, Y: maxY}, col)
	}
	for y := math.Floor(minY/step) * step; y <= maxY; y += step {
		col := colGrid
		if y == 0 {
			col = colGridHi
		}
		line(geom.Vec3{X: minX, Y: y}, geom.Vec3{X: maxX, Y: y}, col)
	}
}

func drawArrow(dst *ebiten.Image, x0, y0, x1, y1, width float32, col color.Color) {
	dx, dy := x1-x0, y1-y0
	l := float32(math.Hypot(float64(dx), float64(dy)))
	if l < 1 {
		return
	}
	ux, uy := dx/l, dy/l
	head := min(l*0.4, 24)
	bx, by := x1-ux*head, y1-uy*head
	vector.StrokeLine(dst, x0, y0, bx, by, width, col, true)

	var p vector.Path
	p.MoveTo(x1, y1)
	p.LineTo(bx-uy*head*0.45, by+ux*head*0.45)
	p.LineTo(bx+uy*head*0.45, by-ux*head*0.45)
	p.Close()
	op := &vector.DrawPathOptions{AntiAlias: true}
	op.ColorScale.ScaleWithColor(col)
	vector.FillPath(dst, &p, nil, op)
}

// drawGizmo shows the lidar's axes in the world frame, seen from the view's direction.
func drawGizmo(dst *ebiten.Image, v *view.Renderer, cx, cy, size float32, q geom.Quat) {
	iso := v.ProjectDir
	for i, a := range worldAxes {
		x, y := iso(a.Scale(float64(size)))
		vector.StrokeLine(dst, cx, cy, cx+x, cy+y, 1, colGridHi, true)
		ebitenutil.DebugPrintAt(dst, []string{"E", "N", "Up"}[i], int(cx+x*1.1)-4, int(cy+y*1.1)-8)
	}
	type ax struct {
		i     int
		v     geom.Vec3
		depth float64
	}
	var list []ax
	into := v.ViewDir()
	for i, a := range lidarAxes {
		w := rig.LidarToWorld(q, a)
		list = append(list, ax{i, w, w.Dot(into)}) // farthest first
	}
	sort.Slice(list, func(a, b int) bool { return list[a].depth > list[b].depth })
	for _, a := range list {
		x, y := iso(a.v.Scale(float64(size) * 0.9))
		drawArrow(dst, cx, cy, cx+x, cy+y, 3, colAxes[a.i])
	}
}
