package realman

import (
	"math"
	"testing"

	"go.viam.com/rdk/referenceframe"
)

func TestModelLimitsMatchController(t *testing.T) {
	m, err := makeModel("rm65", 20)
	if err != nil {
		t.Fatal(err)
	}
	// get_joint_max_pos / get_joint_min_pos on our arm, 2026-11-25 (degrees).
	want := []float64{178, 130, 135, 178, 128, 360}
	dof := m.DoF()
	if len(dof) != 6 {
		t.Fatalf("want 6 DoF, got %d", len(dof))
	}
	for i, l := range dof {
		maxDeg := l.Max * 180 / math.Pi
		minDeg := l.Min * 180 / math.Pi
		// RealMan's URDF writes J6 as +-6.28 rad (359.82 deg): 0.2 deg tighter than the controller.
		if math.Abs(maxDeg-want[i]) > 0.2 || math.Abs(minDeg+want[i]) > 0.2 {
			t.Errorf("joint %d: limits [%.2f, %.2f] deg, want +-%v", i+1, minDeg, maxDeg, want[i])
		}
	}
}

func TestForwardKinematicsAtZero(t *testing.T) {
	m, err := makeModel("rm65", 20)
	if err != nil {
		t.Fatal(err)
	}
	p, err := m.Transform(make([]referenceframe.Input, 6))
	if err != nil {
		t.Fatal(err)
	}
	pt := p.Point()
	// 0.2405 + 0.256 + 0.21 + 0.1725 m straight up (the arm reported 878.6 mm near zero).
	if math.Abs(pt.X) > 0.5 || math.Abs(pt.Y) > 0.5 || math.Abs(pt.Z-879) > 0.5 {
		t.Errorf("flange at zero = %v mm, want (0, 0, 879)", pt)
	}
}

func TestProbePoseMatchesFK(t *testing.T) {
	// The 2026-11-25 probe: joints in 0.001 deg and the controller's own flange pose
	// (x, y, z in 0.000001 m). Our FK must land within a few mm of it.
	joints := []int{273, -157, 189, -280, 4042, 71}
	in := make([]referenceframe.Input, 6)
	for i, v := range joints {
		in[i] = mdegToRad(float64(v))
	}
	m, err := makeModel("rm65", 20)
	if err != nil {
		t.Fatal(err)
	}
	p, err := m.Transform(in)
	if err != nil {
		t.Fatal(err)
	}
	pt := p.Point()
	want := [3]float64{-11.667, 0.003, 878.563}
	got := [3]float64{pt.X, pt.Y, pt.Z}
	for i := range want {
		if math.Abs(got[i]-want[i]) > 2 {
			t.Errorf("FK %v mm, controller pose %v mm", got, want)
			break
		}
	}
}

func TestModelGeometries(t *testing.T) {
	m, err := makeModel("rm65", 20)
	if err != nil {
		t.Fatal(err)
	}
	g, err := m.Geometries(make([]referenceframe.Input, 6))
	if err != nil {
		t.Fatal(err)
	}
	if n := len(g.Geometries()); n != 7 {
		t.Errorf("want one collision geometry per link (7), got %d", n)
	}
}

func TestSpeedToV(t *testing.T) {
	for _, c := range []struct {
		degs float64
		v    int
	}{{20, 8}, {22.5, 10}, {22.4, 9}, {0.1, 1}, {225, 100}, {500, 100}} {
		if got := speedToV(c.degs, 225); got != c.v {
			t.Errorf("speedToV(%v) = %d, want %d", c.degs, got, c.v)
		}
	}
}
