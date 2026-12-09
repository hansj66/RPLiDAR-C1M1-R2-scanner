package main

import (
	"fmt"
	"image/color"
	"log"
	"math"
	"strings"
	"time"

	"github.com/hajimehoshi/ebiten/v2"
	"github.com/hajimehoshi/ebiten/v2/ebitenutil"
	"github.com/hajimehoshi/ebiten/v2/inpututil"
	"github.com/hajimehoshi/ebiten/v2/vector"

	"lidartest/internal/geom"
	"lidartest/internal/imu"
	"lidartest/internal/lidar"
	"lidartest/internal/mapper"
	"lidartest/internal/rig"
	"lidartest/internal/view"
)

const (
	screenW = 1280
	screenH = 800
	gravity = 9.81

	keyRotateSpeed  = math.Pi / 2        // rad/s while Q/E is held
	autoRotateSpeed = 20 * math.Pi / 180 // rad/s
	dragOrbitSpeed  = 0.008              // rad per pixel
)

var colPath = color.RGBA{0xff, 0x80, 0x30, 0xc0}

type app struct {
	imu     *imu.Reader
	imuPort string
	lidar   *lidar.Reader // nil if disabled
	mapper  *mapper.Mapper
	view    *view.Renderer

	autoRotate bool

	// Screenshots (see screenshot.go).
	started        time.Time
	shots          []shot
	shotsDone      bool
	exitOnShot     bool
	saveNext       string
	dragging       bool
	lastMX, lastMY int
	chars          []rune
}

func newApp(ir *imu.Reader, imuPort string, lr *lidar.Reader, m *mapper.Mapper) *app {
	return &app{imu: ir, imuPort: imuPort, lidar: lr, mapper: m, view: view.New(screenW, screenH), started: time.Now()}
}

func (a *app) home() {
	v := a.view
	v.Scale, v.PanX, v.PanY, v.Azimuth, v.Elevation = 80, 0, 0, 0, 35*math.Pi/180
	a.autoRotate = false
}

func (a *app) Update() error {
	v := a.view
	dt := 1 / float64(ebiten.TPS())
	pressed := inpututil.IsKeyJustPressed
	if a.exitOnShot && a.shotsDone {
		return ebiten.Termination
	}
	if pressed(ebiten.KeyF12) {
		a.saveNext = fmt.Sprintf("screenshots/lidarmap-%s.png", time.Now().Format("20060102-150405"))
	}

	if pressed(ebiten.KeySpace) {
		if v.Mode == view.TopDown {
			v.Mode = view.Isometric
		} else {
			v.Mode = view.TopDown
		}
	}
	if ebiten.IsKeyPressed(ebiten.KeyQ) {
		v.Orbit(-keyRotateSpeed*dt, 0)
	}
	if ebiten.IsKeyPressed(ebiten.KeyE) {
		v.Orbit(keyRotateSpeed*dt, 0)
	}
	if pressed(ebiten.KeyO) {
		a.autoRotate = !a.autoRotate
	}
	if a.autoRotate && v.Mode == view.Isometric {
		v.Orbit(autoRotateSpeed*dt, 0)
	}
	if pressed(ebiten.KeyH) {
		a.home()
	}
	if pressed(ebiten.KeyR) {
		a.mapper.Reset()
	}
	if pressed(ebiten.KeyP) {
		a.mapper.SetPaused(!a.mapper.Paused())
	}
	if pressed(ebiten.KeyM) {
		a.mapper.SetMatching(!a.mapper.Matching())
	}
	if pressed(ebiten.KeyC) {
		if err := a.imu.Send("a"); err != nil {
			log.Printf("start accel calibration: %v", err)
		}
	}
	if pressed(ebiten.KeyEscape) {
		if err := a.imu.Send("x"); err != nil {
			log.Printf("cancel accel calibration: %v", err)
		}
	}
	// +/- by character, so it works on any keyboard layout.
	a.chars = ebiten.AppendInputChars(a.chars[:0])
	for _, c := range a.chars {
		switch c {
		case '+':
			v.PointSize = min(v.PointSize+1, 8)
		case '-':
			v.PointSize = max(v.PointSize-1, 1)
		}
	}

	// Mouse: wheel zooms around the cursor. Left drag orbits (isometric) or pans
	// (top-down); right drag or Shift+left drag always pans.
	mx, my := ebiten.CursorPosition()
	if _, wy := ebiten.Wheel(); wy != 0 {
		v.ZoomAt(float64(mx), float64(my), math.Pow(1.15, wy))
	}
	left := ebiten.IsMouseButtonPressed(ebiten.MouseButtonLeft)
	right := ebiten.IsMouseButtonPressed(ebiten.MouseButtonRight)
	if left || right {
		if a.dragging {
			dx, dy := float64(mx-a.lastMX), float64(my-a.lastMY)
			pan := right || ebiten.IsKeyPressed(ebiten.KeyShift) || v.Mode == view.TopDown
			if pan {
				v.PanX += dx
				v.PanY += dy
			} else {
				v.Orbit(dx*dragOrbitSpeed, dy*dragOrbitSpeed)
				a.autoRotate = false
			}
		}
		a.dragging = true
	} else {
		a.dragging = false
	}
	a.lastMX, a.lastMY = mx, my
	return nil
}

func (a *app) Draw(screen *ebiten.Image) {
	screen.Fill(colBg)
	drawGrid(screen, a.view, screenW, screenH)
	a.view.Draw(screen, a.mapper.Cloud)

	// Walked path.
	path := a.mapper.Path()
	for i := 1; i < len(path); i++ {
		x0, y0 := a.view.Project(path[i-1])
		x1, y1 := a.view.Project(path[i])
		vector.StrokeLine(screen, x0, y0, x1, y1, 2, colPath, true)
	}

	// Live scan on top, so its alignment with the map is visible.
	for _, p := range a.mapper.LastScan() {
		x, y := a.view.Project(p)
		vector.FillRect(screen, x-1, y-1, 2, 2, colScan, false)
	}

	s, imuOK := a.imu.Latest()
	q := geom.Identity
	if imuOK {
		q = s.Q
	}

	// Rig marker with the lidar's forward direction (IMU orientation + scan-matched yaw).
	pos := a.mapper.Position()
	fwd := a.mapper.Rotate(rig.LidarToWorld(q, rig.Forward))
	px, py := a.view.Project(pos)
	fx, fy := a.view.Project(pos.Add(fwd))
	// Fixed on-screen length, so the arrow stays visible at any zoom. Its length still
	// shrinks when the lidar points up or down (forward is then nearly vertical on screen).
	k := 60 / float32(a.view.Scale) // 1 m forward -> 60 px when horizontal
	drawArrow(screen, px, py, px+(fx-px)*k, py+(fy-py)*k, 3, colArrow)
	vector.FillCircle(screen, px, py, 5, colArrow, true)

	drawGizmo(screen, a.view, screenW-90, 100, 60, q)
	a.drawHUD(screen, s, imuOK, q, fwd)
	a.takeScreenshots(screen)
}

func (a *app) drawHUD(screen *ebiten.Image, s imu.Sample, imuOK bool, q geom.Quat, fwd geom.Vec3) {
	var b strings.Builder
	v := a.view
	n, _ := a.mapper.Cloud.Len()
	rec := "RECORDING"
	if a.mapper.Paused() {
		rec = "PAUSED"
	}
	if a.mapper.Cloud.Full() {
		rec = "FULL (press R to reset)"
	}
	fmt.Fprintf(&b, "View: %s", v.Mode)
	if v.Mode == view.Isometric {
		fmt.Fprintf(&b, " (azimuth %.0f, elevation %.0f)", v.Azimuth*180/math.Pi, v.Elevation*180/math.Pi)
		if a.autoRotate {
			b.WriteString(" auto-rotating")
		}
	}
	fmt.Fprintf(&b, "   Points: %d   %s", n, rec)
	if v.Moving() || v.Pending() > 20000 {
		b.WriteString("   (reduced detail while moving)")
	}
	b.WriteString("\n")

	if a.lidar == nil {
		b.WriteString("Lidar: disabled")
	} else if st := a.lidar.Status(); st.Connected {
		fmt.Fprintf(&b, "Lidar: %.1f rev/s  %.0f samples/s", st.RevHz, st.SamplesPerSec)
	} else if st.Err != nil {
		fmt.Fprintf(&b, "Lidar: ERROR %v", st.Err)
	} else {
		b.WriteString("Lidar: connecting / spinning up...")
	}
	rate, err := a.imu.Status()
	switch {
	case err != nil:
		fmt.Fprintf(&b, "   IMU: ERROR %v\n", err)
	case !imuOK:
		b.WriteString("   IMU: waiting for data...\n")
	default:
		fmt.Fprintf(&b, "   IMU: %.0f Hz  cal sys/gyr/acc/mag %d/%d/%d/%d", rate, s.CalSys, s.CalGyr, s.CalAcc, s.CalMag)
		if s.HasAcc {
			fmt.Fprintf(&b, "  |a| %.2f", s.Acc.Len())
		}
		b.WriteString("\n")
	}

	// Scan matching status.
	pose, st := a.mapper.Pose(), a.mapper.Stats()
	heading := math.Mod(math.Atan2(fwd.X, fwd.Y)*180/math.Pi+360, 360)
	if a.mapper.Matching() {
		fmt.Fprintf(&b, "Scan matching ON: pos (%.2f, %.2f) m  heading %.1f  yaw corr %+.1f  tilt %.1f  2D pts %d",
			pose.X, pose.Y, heading, pose.Theta*180/math.Pi, st.TiltDeg, st.Points2D)
		switch {
		case st.Matched:
			fmt.Fprintf(&b, "  score %.2f  %.1f ms", st.Score, float64(st.MatchTime.Microseconds())/1000)
		case st.Attempted:
			fmt.Fprintf(&b, "  score %.2f  REJECTED (%d in a row)", st.Score, st.Lost)
		case st.TiltDeg > 12:
			b.WriteString("  tilted: holding position")
		}
	} else {
		fmt.Fprintf(&b, "Scan matching OFF (rig assumed stationary)  heading %.1f  tilt %.1f", heading, st.TiltDeg)
	}
	if v.Mode == view.TopDown {
		b.WriteString("\n\nSpace: switch to 3D view (then drag to rotate)   drag pan   wheel zoom\n")
	} else {
		b.WriteString("\n\nSpace: switch to top-down   DRAG ROTATES   right/Shift drag pan   wheel zoom\n")
	}
	b.WriteString("Q/E rotate  O auto-rotate  H home  +/- point size  R reset map  P pause  M scan matching\n")
	b.WriteString("C calibrate accel  Esc cancel calibration")
	ebitenutil.DebugPrintAt(screen, b.String(), 10, 8)
	if imuOK && s.HasAcc && math.Abs(s.Acc.Len()-gravity) > 0.5 {
		vector.FillCircle(screen, 4, 31, 3, colWarn, true)
	}

	msgs := a.imu.Messages()
	if len(msgs) > 4 {
		msgs = msgs[len(msgs)-4:]
	}
	if len(msgs) > 0 {
		ebitenutil.DebugPrintAt(screen, "IMU: "+strings.Join(msgs, "\nIMU: "), 10, screenH-16*len(msgs)-6)
	}
}

func (a *app) Layout(_, _ int) (int, int) { return screenW, screenH }
