package lidar

import (
	"encoding/binary"
	"math"
	"testing"
	"time"
)

func encode(start bool, quality int, angleDeg, distMM float64) []byte {
	b := make([]byte, 5)
	b[0] = byte(quality << 2)
	if start {
		b[0] |= 0x01
	} else {
		b[0] |= 0x02
	}
	q6 := uint16(angleDeg * 64)
	b[1] = byte(q6<<1) | 1
	b[2] = byte(q6 >> 7)
	binary.LittleEndian.PutUint16(b[3:], uint16(distMM*4))
	return b
}

func TestDecode(t *testing.T) {
	var buf []byte
	buf = append(buf, 0x00, 0xFF) // garbage to resync over
	buf = append(buf, encode(true, 33, 356.8, 2309)...)
	buf = append(buf, encode(false, 0, 146.8, 0)...)
	buf = append(buf, encode(false, 38, 26.8, 2096.5)[:3]...) // partial sample

	rest, s := decode(buf, time.Now())
	if len(s) != 2 {
		t.Fatalf("got %d samples, want 2: %+v", len(s), s)
	}
	if !s[0].Start || s[0].Quality != 33 || math.Abs(s[0].AngleDeg-356.8) > 0.02 || math.Abs(s[0].DistM-2.309) > 1e-6 {
		t.Fatalf("sample 0: %+v", s[0])
	}
	if s[1].Start || s[1].Valid() {
		t.Fatalf("sample 1: %+v", s[1])
	}
	if len(rest) != 3 {
		t.Fatalf("rest = %d bytes, want 3", len(rest))
	}
}
