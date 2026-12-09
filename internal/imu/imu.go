// Package imu reads orientation samples streamed by the ESP32/BNO055 firmware.
//
// Line format: Q,<w>,<x>,<y>,<z>,<heading>,<roll>,<pitch>,<sys>,<gyr>,<acc>,<mag>[,<ax>,<ay>,<az>]
// Lines starting with '#' are status messages from the firmware.
package imu

import (
	"bufio"
	"fmt"
	"log"
	"strconv"
	"strings"
	"sync"
	"time"

	"go.bug.st/serial"

	"lidartest/internal/geom"
)

// Sample is one orientation reading.
type Sample struct {
	Q                    geom.Quat
	Heading, Roll, Pitch float64 // BNO055 Euler angles, degrees
	CalSys, CalGyr       int     // calibration 0..3
	CalAcc, CalMag       int
	Acc                  geom.Vec3 // m/s^2 in the sensor frame (gravity + motion)
	HasAcc               bool
	Time                 time.Time
}

// Reader continuously reads samples from a serial port in the background.
type Reader struct {
	port string
	baud int

	mu       sync.RWMutex
	latest   Sample
	ok       bool
	rate     float64
	err      error
	conn     serial.Port
	messages []string
	history  [historyLen]stamped
	histN    int // total samples ever written
}

// stamped is an orientation with its arrival time.
type stamped struct {
	t time.Time
	q geom.Quat
}

const historyLen = 512 // ~5 s at 100 Hz

// At returns the orientation at time t, interpolated between the two nearest samples.
// Times outside the stored history are clamped to the oldest/newest sample.
func (r *Reader) At(t time.Time) (geom.Quat, bool) {
	r.mu.RLock()
	defer r.mu.RUnlock()
	n := min(r.histN, historyLen)
	if n == 0 {
		return geom.Identity, false
	}
	at := func(i int) stamped { // i = 0 is the newest
		return r.history[(r.histN-1-i+historyLen)%historyLen]
	}
	if !t.Before(at(0).t) {
		return at(0).q, true
	}
	for i := 1; i < n; i++ {
		older, newer := at(i), at(i-1)
		if !t.Before(older.t) {
			span := newer.t.Sub(older.t).Seconds()
			if span <= 0 {
				return newer.q, true
			}
			return geom.Slerp(older.q, newer.q, t.Sub(older.t).Seconds()/span), true
		}
	}
	return at(n - 1).q, true
}

const maxMessages = 10

// Send writes a command string to the firmware (e.g. "a" to start accel calibration).
func (r *Reader) Send(cmd string) error {
	r.mu.RLock()
	p := r.conn
	r.mu.RUnlock()
	if p == nil {
		return fmt.Errorf("imu port not open")
	}
	_, err := p.Write([]byte(cmd))
	return err
}

// Messages returns the most recent status messages from the firmware, oldest first.
func (r *Reader) Messages() []string {
	r.mu.RLock()
	defer r.mu.RUnlock()
	return append([]string(nil), r.messages...)
}

func (r *Reader) addMessage(m string) {
	r.mu.Lock()
	defer r.mu.Unlock()
	r.messages = append(r.messages, m)
	if len(r.messages) > maxMessages {
		r.messages = r.messages[len(r.messages)-maxMessages:]
	}
}

// NewReader creates a reader; call Run (typically in a goroutine) to start it.
func NewReader(port string, baud int) *Reader {
	return &Reader{port: port, baud: baud}
}

// Latest returns the most recent sample and whether one has been received.
func (r *Reader) Latest() (Sample, bool) {
	r.mu.RLock()
	defer r.mu.RUnlock()
	return r.latest, r.ok
}

// Status returns the sample rate (Hz) and the last connection error, if any.
func (r *Reader) Status() (float64, error) {
	r.mu.RLock()
	defer r.mu.RUnlock()
	return r.rate, r.err
}

// Run opens the port and reads forever, reconnecting on errors.
func (r *Reader) Run() {
	for {
		err := r.readPort()
		r.mu.Lock()
		r.err = err
		r.rate = 0
		r.mu.Unlock()
		log.Printf("imu: %v (retrying)", err)
		time.Sleep(time.Second)
	}
}

func (r *Reader) readPort() error {
	// Keep DTR/RTS low so the ESP32 auto-reset circuit does not reset the board.
	p, err := serial.Open(r.port, &serial.Mode{
		BaudRate:          r.baud,
		InitialStatusBits: &serial.ModemOutputBits{DTR: false, RTS: false},
	})
	if err != nil {
		return err
	}
	r.mu.Lock()
	r.err = nil
	r.conn = p
	r.mu.Unlock()
	defer func() {
		r.mu.Lock()
		r.conn = nil
		r.mu.Unlock()
		p.Close()
	}()

	sc := bufio.NewScanner(p)
	count, windowStart := 0, time.Now()
	for sc.Scan() {
		line := strings.TrimSpace(sc.Text())
		if strings.HasPrefix(line, "#") {
			log.Printf("imu: %s", line)
			r.addMessage(strings.TrimSpace(strings.TrimPrefix(line, "#")))
			continue
		}
		s, err := parse(line)
		if err != nil {
			continue // boot noise, partial lines
		}
		count++
		r.mu.Lock()
		r.latest, r.ok = s, true
		r.history[r.histN%historyLen] = stamped{s.Time, s.Q}
		r.histN++
		if dt := time.Since(windowStart); dt >= time.Second {
			r.rate = float64(count) / dt.Seconds()
			count, windowStart = 0, time.Now()
		}
		r.mu.Unlock()
	}
	if err := sc.Err(); err != nil {
		return err
	}
	return fmt.Errorf("port %s closed", r.port)
}

func parse(line string) (Sample, error) {
	f := strings.Split(line, ",")
	if (len(f) != 12 && len(f) != 15) || f[0] != "Q" {
		return Sample{}, fmt.Errorf("bad line")
	}
	var v [7]float64
	for i := range v {
		x, err := strconv.ParseFloat(f[i+1], 64)
		if err != nil {
			return Sample{}, err
		}
		v[i] = x
	}
	var c [4]int
	for i := range c {
		x, err := strconv.Atoi(f[i+8])
		if err != nil {
			return Sample{}, err
		}
		c[i] = x
	}
	s := Sample{
		Q:       geom.Quat{W: v[0], X: v[1], Y: v[2], Z: v[3]}.Normalize(),
		Heading: v[4], Roll: v[5], Pitch: v[6],
		CalSys: c[0], CalGyr: c[1], CalAcc: c[2], CalMag: c[3],
		Time: time.Now(),
	}
	if len(f) == 15 {
		var a [3]float64
		for i := range a {
			x, err := strconv.ParseFloat(f[i+12], 64)
			if err != nil {
				return Sample{}, err
			}
			a[i] = x
		}
		s.Acc, s.HasAcc = geom.Vec3{X: a[0], Y: a[1], Z: a[2]}, true
	}
	return s, nil
}
