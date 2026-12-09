// Package lidar is a driver for the Slamtec RPLIDAR C1 (standard SCAN mode).
//
// Protocol summary (RPLIDAR serial protocol, 460800 baud, 8N1):
//
//	request:  0xA5 <cmd> [payload]
//	response: 0xA5 0x5A <len:30 bits, mode:2 bits> <type> followed by data
//
//	STOP       0x25  no response, wait >= 1 ms
//	RESET      0x40  no response, wait ~1 s
//	GET_INFO   0x50  20 bytes: model, fw minor, fw major, hw, serial[16]
//	GET_HEALTH 0x52  3 bytes: status (0 ok, 1 warning, 2 error), error code u16
//	SCAN       0x20  stream of 5-byte samples:
//	  byte 0: quality<<2 | !S<<1 | S   (S = first sample of a new revolution)
//	  byte 1: angle_q6[6:0]<<1 | C     (C = check bit, always 1)
//	  byte 2: angle_q6[14:7]           (angle in degrees = angle_q6 / 64, clockwise)
//	  byte 3-4: distance_q2 (LE)       (distance in mm = distance_q2 / 4, 0 = invalid)
package lidar

import (
	"encoding/binary"
	"errors"
	"fmt"
	"log"
	"sync"
	"time"

	"go.bug.st/serial"
)

const (
	cmdStop      = 0x25
	cmdReset     = 0x40
	cmdScan      = 0x20
	cmdGetInfo   = 0x50
	cmdGetHealth = 0x52
)

// samplePeriod is the C1's time between samples in standard scan mode (~5.1 kHz).
const samplePeriod = 196 * time.Microsecond

// Sample is one lidar measurement.
type Sample struct {
	AngleDeg float64 // clockwise from the lidar's forward direction (arrow on top)
	DistM    float64 // metres; 0 means no return
	Quality  int     // 0..63
	Start    bool    // first sample of a new revolution
	Time     time.Time
}

// Valid reports whether the sample has a usable distance.
func (s Sample) Valid() bool { return s.DistM > 0 && s.Quality > 0 }

// Info is the device information returned by GET_INFO.
type Info struct {
	Model           byte
	FirmwareMajor   byte
	FirmwareMinor   byte
	Hardware        byte
	SerialNumberHex string
}

func (i Info) String() string {
	return fmt.Sprintf("model 0x%02X fw %d.%02d hw %d sn %s", i.Model, i.FirmwareMajor, i.FirmwareMinor,
		i.Hardware, i.SerialNumberHex)
}

// Status is a snapshot of the reader's state.
type Status struct {
	Connected     bool
	Info          Info
	RevHz         float64 // revolutions per second
	SamplesPerSec float64
	Err           error
}

// Reader streams samples from the lidar in the background.
type Reader struct {
	port     string
	baud     int
	onSample func(Sample)

	mu       sync.Mutex
	conn     serial.Port
	closed   bool
	status   Status
	cur      []Sample
	lastScan []Sample
}

// NewReader creates a reader. onSample, if not nil, is called for every sample from the
// reader goroutine; it must be fast.
func NewReader(port string, baud int, onSample func(Sample)) *Reader {
	return &Reader{port: port, baud: baud, onSample: onSample}
}

// Status returns the current status.
func (r *Reader) Status() Status {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.status
}

// LastScan returns the most recent complete revolution.
func (r *Reader) LastScan() []Sample {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.lastScan
}

// Close stops the motor and closes the port. Run returns afterwards.
func (r *Reader) Close() {
	r.mu.Lock()
	r.closed = true
	c := r.conn
	r.mu.Unlock()
	if c != nil {
		_, _ = c.Write([]byte{0xA5, cmdStop})
		time.Sleep(20 * time.Millisecond)
		c.Close()
	}
}

func (r *Reader) isClosed() bool {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.closed
}

// Run connects and streams until Close is called, reconnecting on errors.
func (r *Reader) Run() {
	for !r.isClosed() {
		err := r.session()
		if r.isClosed() {
			return
		}
		r.mu.Lock()
		r.status = Status{Err: err}
		r.mu.Unlock()
		log.Printf("lidar: %v (retrying)", err)
		time.Sleep(time.Second)
	}
}

func (r *Reader) session() error {
	p, err := serial.Open(r.port, &serial.Mode{
		BaudRate:          r.baud,
		InitialStatusBits: &serial.ModemOutputBits{DTR: false, RTS: false},
	})
	if err != nil {
		return err
	}
	r.mu.Lock()
	if r.closed {
		r.mu.Unlock()
		p.Close()
		return nil
	}
	r.conn = p
	r.mu.Unlock()
	defer func() {
		r.mu.Lock()
		r.conn = nil
		r.mu.Unlock()
		p.Close()
	}()

	d := &device{p: p}
	info, err := d.start()
	if err != nil {
		return err
	}
	log.Printf("lidar: %s, scanning", info)
	r.mu.Lock()
	r.status = Status{Connected: true, Info: info}
	r.mu.Unlock()

	var (
		lastStart   time.Time
		count       int
		windowStart = time.Now()
	)
	buf := make([]byte, 0, 8192)
	chunk := make([]byte, 4096)
	// The motor needs ~2.3 s to spin up before the first sample arrives.
	timeout := 6 * time.Second
	for {
		n, err := d.readSome(chunk, timeout)
		timeout = 2 * time.Second
		if err != nil {
			return err
		}
		buf = append(buf, chunk[:n]...)
		now := time.Now()
		var samples []Sample
		buf, samples = decode(buf, now)
		// Samples arrive in bursts; back-date each one assuming a constant sample period
		// so they can be matched with the IMU orientation at the time they were measured.
		for i := range samples {
			samples[i].Time = now.Add(-time.Duration(len(samples)-1-i) * samplePeriod)
		}
		for _, s := range samples {
			if r.onSample != nil {
				r.onSample(s)
			}
			r.mu.Lock()
			if s.Start {
				if len(r.cur) > 0 {
					r.lastScan = r.cur
				}
				r.cur = make([]Sample, 0, 600)
				if !lastStart.IsZero() {
					r.status.RevHz = 1 / now.Sub(lastStart).Seconds()
				}
				lastStart = now
			}
			r.cur = append(r.cur, s)
			r.mu.Unlock()
		}
		count += len(samples)
		if dt := now.Sub(windowStart); dt >= time.Second {
			r.mu.Lock()
			r.status.SamplesPerSec = float64(count) / dt.Seconds()
			r.mu.Unlock()
			count, windowStart = 0, now
		}
	}
}

// decode extracts as many valid samples from buf as possible and returns the unconsumed
// remainder. Bytes that fail the check bits are skipped to resynchronise.
func decode(buf []byte, t time.Time) ([]byte, []Sample) {
	var out []Sample
	i := 0
	for i+5 <= len(buf) {
		b := buf[i : i+5]
		s := b[0] & 1
		ns := (b[0] >> 1) & 1
		if s == ns || b[1]&1 != 1 {
			i++
			continue
		}
		angleQ6 := uint16(b[2])<<7 | uint16(b[1]>>1)
		distQ2 := binary.LittleEndian.Uint16(b[3:5])
		out = append(out, Sample{
			AngleDeg: float64(angleQ6) / 64,
			DistM:    float64(distQ2) / 4000,
			Quality:  int(b[0] >> 2),
			Start:    s == 1,
			Time:     t,
		})
		i += 5
	}
	rest := append(buf[:0:0], buf[i:]...)
	return rest, out
}

// device wraps the low-level request/response handling.
type device struct{ p serial.Port }

func (d *device) send(cmd byte) error {
	_, err := d.p.Write([]byte{0xA5, cmd})
	return err
}

// readSome reads at least one byte, failing if nothing arrives within timeout.
func (d *device) readSome(buf []byte, timeout time.Duration) (int, error) {
	if err := d.p.SetReadTimeout(timeout); err != nil {
		return 0, err
	}
	n, err := d.p.Read(buf)
	if err != nil {
		return 0, err
	}
	if n == 0 {
		return 0, errors.New("timeout waiting for data")
	}
	return n, nil
}

func (d *device) readFull(buf []byte, timeout time.Duration) error {
	deadline := time.Now().Add(timeout)
	for got := 0; got < len(buf); {
		left := time.Until(deadline)
		if left <= 0 {
			return fmt.Errorf("timeout: got %d of %d bytes", got, len(buf))
		}
		n, err := d.readSome(buf[got:], left)
		if err != nil {
			return err
		}
		got += n
	}
	return nil
}

// request sends cmd and returns the response payload of the expected length.
func (d *device) request(cmd byte, wantLen int, wantType byte) ([]byte, error) {
	if err := d.send(cmd); err != nil {
		return nil, err
	}
	desc := make([]byte, 7)
	if err := d.readFull(desc, time.Second); err != nil {
		return nil, fmt.Errorf("cmd 0x%02X descriptor: %w", cmd, err)
	}
	if desc[0] != 0xA5 || desc[1] != 0x5A {
		return nil, fmt.Errorf("cmd 0x%02X: bad descriptor % X", cmd, desc)
	}
	l := int(binary.LittleEndian.Uint32(desc[2:6]) & 0x3FFFFFFF)
	if l != wantLen || desc[6] != wantType {
		return nil, fmt.Errorf("cmd 0x%02X: unexpected descriptor % X", cmd, desc)
	}
	if cmd == cmdScan {
		return nil, nil // data follows as a stream
	}
	data := make([]byte, l)
	if err := d.readFull(data, time.Second); err != nil {
		return nil, fmt.Errorf("cmd 0x%02X data: %w", cmd, err)
	}
	return data, nil
}

func (d *device) stopAndFlush() error {
	if err := d.send(cmdStop); err != nil {
		return err
	}
	time.Sleep(100 * time.Millisecond)
	return d.p.ResetInputBuffer()
}

func (d *device) start() (Info, error) {
	if err := d.stopAndFlush(); err != nil {
		return Info{}, err
	}
	raw, err := d.request(cmdGetInfo, 20, 0x04)
	if err != nil {
		return Info{}, err
	}
	info := Info{
		Model: raw[0], FirmwareMinor: raw[1], FirmwareMajor: raw[2], Hardware: raw[3],
		SerialNumberHex: fmt.Sprintf("%X", raw[4:20]),
	}
	health, err := d.request(cmdGetHealth, 3, 0x06)
	if err != nil {
		return info, err
	}
	if health[0] == 2 {
		code := binary.LittleEndian.Uint16(health[1:3])
		log.Printf("lidar: health error (code 0x%04X), resetting", code)
		_ = d.send(cmdReset)
		time.Sleep(time.Second)
		return info, fmt.Errorf("lidar reported health error 0x%04X", code)
	}
	if _, err := d.request(cmdScan, 5, 0x81); err != nil {
		return info, err
	}
	return info, nil
}
