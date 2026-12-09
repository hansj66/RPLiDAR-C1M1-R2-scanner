package main

import (
	"fmt"
	"image"
	"image/png"
	"log"
	"os"
	"path/filepath"
	"strings"
	"time"

	"github.com/hajimehoshi/ebiten/v2"
)

// shot is a scheduled screenshot: after Delay, apply Setup (if any) and save to Path.
type shot struct {
	Delay time.Duration
	Path  string
}

// parseShots parses "8s:a.png,12s:b.png".
func parseShots(s string) ([]shot, error) {
	var out []shot
	for _, part := range strings.Split(s, ",") {
		if part = strings.TrimSpace(part); part == "" {
			continue
		}
		d, p, ok := strings.Cut(part, ":")
		if !ok {
			return nil, fmt.Errorf("screenshot %q: want <delay>:<file.png>", part)
		}
		dur, err := time.ParseDuration(d)
		if err != nil {
			return nil, fmt.Errorf("screenshot %q: %w", part, err)
		}
		out = append(out, shot{dur, p})
	}
	return out, nil
}

// savePNG writes the screen image to path.
func savePNG(screen *ebiten.Image, path string) error {
	b := screen.Bounds()
	img := image.NewRGBA(b)
	screen.ReadPixels(img.Pix)
	if err := os.MkdirAll(filepath.Dir(path), 0o755); err != nil {
		return err
	}
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	return png.Encode(f, img)
}

// takeScreenshots saves any due screenshots of the finished frame. It returns true once all
// scheduled shots are taken.
func (a *app) takeScreenshots(screen *ebiten.Image) bool {
	for len(a.shots) > 0 && time.Since(a.started) >= a.shots[0].Delay {
		s := a.shots[0]
		a.shots = a.shots[1:]
		if err := savePNG(screen, s.Path); err != nil {
			log.Printf("screenshot %s: %v", s.Path, err)
		} else {
			log.Printf("screenshot saved: %s", s.Path)
		}
		a.shotsDone = len(a.shots) == 0
	}
	if a.saveNext != "" {
		if err := savePNG(screen, a.saveNext); err != nil {
			log.Printf("screenshot: %v", err)
		} else {
			log.Printf("screenshot saved: %s", a.saveNext)
		}
		a.saveNext = ""
	}
	return a.shotsDone
}
