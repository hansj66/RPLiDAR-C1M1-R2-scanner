// Command lidarmap builds a live 3D point cloud from an RPLIDAR C1 and a BNO055 IMU.
package main

import (
	"flag"
	"fmt"
	"log"
	"math"
	"os"
	"os/signal"
	"syscall"
	"time"

	"github.com/hajimehoshi/ebiten/v2"

	"lidartest/internal/cloud"
	"lidartest/internal/imu"
	"lidartest/internal/lidar"
	"lidartest/internal/mapper"
	"lidartest/internal/rig"
	"lidartest/internal/view"
)

func main() {
	imuPort := flag.String("imu", "/dev/cu.usbserial-2130", "serial port of the ESP32/BNO055")
	imuBaud := flag.Int("imu-baud", 115200, "IMU serial baud rate")
	lidarPort := flag.String("lidar", "/dev/cu.usbserial-2110", "serial port of the RPLIDAR C1 (empty to disable)")
	lidarBaud := flag.Int("lidar-baud", 460800, "lidar serial baud rate")
	voxel := flag.Float64("voxel", 0.02, "point cloud voxel size in metres (one point per voxel)")
	maxPoints := flag.Int("max-points", 3_000_000, "maximum number of points in the map")
	dump := flag.Bool("dump", false, "print status to stdout instead of opening a window")
	shotsFlag := flag.String("screenshot", "", "save screenshots after delays, e.g. 8s:a.png,12s:b.png")
	exitAfter := flag.Bool("exit-after-screenshots", false, "quit once all -screenshot shots are saved")
	iso := flag.Bool("iso", false, "start in the isometric view")
	azimuth := flag.Float64("azimuth", 0, "initial view azimuth in degrees")
	elevation := flag.Float64("elevation", 35, "initial isometric elevation in degrees")
	autoRotate := flag.Bool("auto-rotate", false, "start with the isometric view auto-rotating")
	flag.Parse()

	ir := imu.NewReader(*imuPort, *imuBaud)
	go ir.Run()

	m := mapper.New(cloud.New(*voxel, *maxPoints), ir)

	var lr *lidar.Reader
	if *lidarPort != "" {
		lr = lidar.NewReader(*lidarPort, *lidarBaud, m.OnSample)
		go lr.Run()
		defer lr.Close()
		// Stop the lidar motor on Ctrl-C too.
		sig := make(chan os.Signal, 1)
		signal.Notify(sig, os.Interrupt, syscall.SIGTERM)
		go func() {
			<-sig
			lr.Close()
			os.Exit(0)
		}()
	}

	if *dump {
		runDump(ir, lr, m)
		return
	}

	ebiten.SetWindowSize(screenW, screenH)
	ebiten.SetWindowTitle("Lidar + IMU room mapper")
	ebiten.SetWindowResizingMode(ebiten.WindowResizingModeEnabled)
	a := newApp(ir, *imuPort, lr, m)
	if *shotsFlag != "" {
		shots, err := parseShots(*shotsFlag)
		if err != nil {
			log.Fatal(err)
		}
		a.shots, a.exitOnShot = shots, *exitAfter
	}
	if *iso {
		a.view.Mode = view.Isometric
	}
	a.view.Azimuth = *azimuth * math.Pi / 180
	a.view.Elevation = *elevation * math.Pi / 180
	a.autoRotate = *autoRotate
	if err := ebiten.RunGame(a); err != nil {
		log.Fatal(err)
	}
}

// runDump prints a status line every second, for testing without a window.
func runDump(ir *imu.Reader, lr *lidar.Reader, m *mapper.Mapper) {
	for range time.Tick(time.Second) {
		line := ""
		if lr != nil {
			st := lr.Status()
			line += fmt.Sprintf("lidar %v %.1f rev/s %.0f samples/s  ", st.Connected, st.RevHz, st.SamplesPerSec)
		}
		n, _ := m.Cloud.Len()
		p, st := m.Pose(), m.Stats()
		line += fmt.Sprintf("points %d  pose (%.2f, %.2f, %+.1f°) tilt %.1f 2D %d score %.2f matched %v  ",
			n, p.X, p.Y, p.Theta*180/math.Pi, st.TiltDeg, st.Points2D, st.Score, st.Matched)
		if s, ok := ir.Latest(); ok {
			rate, _ := ir.Status()
			h := rig.LidarToWorld(s.Q, rig.Forward)
			line += fmt.Sprintf("imu %.0f Hz heading %.1f cal %d/%d/%d/%d", rate,
				math.Mod(math.Atan2(h.X, h.Y)*180/math.Pi+360, 360), s.CalSys, s.CalGyr, s.CalAcc, s.CalMag)
		} else {
			line += "imu waiting"
		}
		fmt.Println(line)
	}
}
