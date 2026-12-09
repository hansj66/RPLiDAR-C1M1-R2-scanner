// Package geom contains small 3D math helpers.
package geom

import "math"

// Vec3 is a 3D vector.
type Vec3 struct{ X, Y, Z float64 }

func (v Vec3) Add(o Vec3) Vec3      { return Vec3{v.X + o.X, v.Y + o.Y, v.Z + o.Z} }
func (v Vec3) Scale(s float64) Vec3 { return Vec3{v.X * s, v.Y * s, v.Z * s} }
func (v Vec3) Dot(o Vec3) float64   { return v.X*o.X + v.Y*o.Y + v.Z*o.Z }
func (v Vec3) Len() float64         { return math.Sqrt(v.Dot(v)) }
func (v Vec3) Cross(o Vec3) Vec3 {
	return Vec3{v.Y*o.Z - v.Z*o.Y, v.Z*o.X - v.X*o.Z, v.X*o.Y - v.Y*o.X}
}

// Quat is a unit quaternion (W + Xi + Yj + Zk).
type Quat struct{ W, X, Y, Z float64 }

// Identity is the identity rotation.
var Identity = Quat{W: 1}

// Normalize returns q scaled to unit length.
func (q Quat) Normalize() Quat {
	n := math.Sqrt(q.W*q.W + q.X*q.X + q.Y*q.Y + q.Z*q.Z)
	if n == 0 {
		return Identity
	}
	return Quat{q.W / n, q.X / n, q.Y / n, q.Z / n}
}

// Rotate rotates v by q (q * v * q^-1), i.e. maps a body-frame vector into the world frame.
func (q Quat) Rotate(v Vec3) Vec3 {
	u := Vec3{q.X, q.Y, q.Z}
	t := u.Cross(v).Scale(2)
	return v.Add(t.Scale(q.W)).Add(u.Cross(t))
}

// Dot returns the 4D dot product of two quaternions.
func (q Quat) Dot(o Quat) float64 { return q.W*o.W + q.X*o.X + q.Y*o.Y + q.Z*o.Z }

// Slerp interpolates between unit quaternions a (t=0) and b (t=1) along the shortest arc.
func Slerp(a, b Quat, t float64) Quat {
	d := a.Dot(b)
	if d < 0 { // take the short way round
		b, d = Quat{-b.W, -b.X, -b.Y, -b.Z}, -d
	}
	if d > 0.9995 { // nearly identical: linear interpolation is accurate and stable
		return Quat{
			a.W + t*(b.W-a.W), a.X + t*(b.X-a.X), a.Y + t*(b.Y-a.Y), a.Z + t*(b.Z-a.Z),
		}.Normalize()
	}
	th := math.Acos(d)
	s := math.Sin(th)
	wa, wb := math.Sin((1-t)*th)/s, math.Sin(t*th)/s
	return Quat{wa*a.W + wb*b.W, wa*a.X + wb*b.X, wa*a.Y + wb*b.Y, wa*a.Z + wb*b.Z}
}

// Mul composes rotations: (q.Mul(o)).Rotate(v) == q.Rotate(o.Rotate(v)).
func (q Quat) Mul(o Quat) Quat {
	return Quat{
		W: q.W*o.W - q.X*o.X - q.Y*o.Y - q.Z*o.Z,
		X: q.W*o.X + q.X*o.W + q.Y*o.Z - q.Z*o.Y,
		Y: q.W*o.Y - q.X*o.Z + q.Y*o.W + q.Z*o.X,
		Z: q.W*o.Z + q.X*o.Y - q.Y*o.X + q.Z*o.W,
	}
}

// AxisAngle returns the rotation by angle (radians) about the unit vector axis.
func AxisAngle(axis Vec3, angle float64) Quat {
	s, c := math.Sincos(angle / 2)
	return Quat{W: c, X: axis.X * s, Y: axis.Y * s, Z: axis.Z * s}
}

// QuatFromColumns returns the rotation whose matrix has the given columns, i.e. the
// rotation mapping the X, Y and Z axes to cx, cy and cz.
func QuatFromColumns(cx, cy, cz Vec3) Quat {
	m00, m11, m22 := cx.X, cy.Y, cz.Z
	var q Quat
	switch tr := m00 + m11 + m22; {
	case tr > 0:
		s := math.Sqrt(tr+1) * 2
		q = Quat{W: s / 4, X: (cy.Z - cz.Y) / s, Y: (cz.X - cx.Z) / s, Z: (cx.Y - cy.X) / s}
	case m00 > m11 && m00 > m22:
		s := math.Sqrt(1+m00-m11-m22) * 2
		q = Quat{W: (cy.Z - cz.Y) / s, X: s / 4, Y: (cy.X + cx.Y) / s, Z: (cz.X + cx.Z) / s}
	case m11 > m22:
		s := math.Sqrt(1+m11-m00-m22) * 2
		q = Quat{W: (cz.X - cx.Z) / s, X: (cy.X + cx.Y) / s, Y: s / 4, Z: (cz.Y + cy.Z) / s}
	default:
		s := math.Sqrt(1+m22-m00-m11) * 2
		q = Quat{W: (cx.Y - cy.X) / s, X: (cz.X + cx.Z) / s, Y: (cz.Y + cy.Z) / s, Z: s / 4}
	}
	return q.Normalize()
}
