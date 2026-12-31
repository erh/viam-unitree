package main

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"
)

// The cloud is published turned half way round x when the lidar hangs upside
// down. The IMU has to be turned the same way, so gravity that the unit feels
// along its own -z comes out along +z, the way it would for a lidar the right
// way up.
func TestMountCorrected(t *testing.T) {
	inUnit := r3.Vector{X: 0.1, Y: 0.2, Z: -1}
	near(t, "inverted", mountCorrected(inUnit, true), r3.Vector{X: 0.1, Y: -0.2, Z: 1})
	near(t, "not inverted", mountCorrected(inUnit, false), inUnit)

	// a half turn about x is a rotation, so it must not change the length
	if got, want := mountCorrected(inUnit, true).Norm(), inUnit.Norm(); math.Abs(got-want) > 1e-12 {
		t.Fatalf("length changed from %v to %v", want, got)
	}
}

func TestRadPerSecToAngularVelocity(t *testing.T) {
	av := radPerSecToAngularVelocity(r3.Vector{X: math.Pi, Y: -math.Pi / 2, Z: 0})
	near(t, "deg/s", r3.Vector{X: av.X, Y: av.Y, Z: av.Z}, r3.Vector{X: 180, Y: -90, Z: 0})
}

func TestG1LidarIMUConfigValidate(t *testing.T) {
	bad := []G1LidarIMUConfig{
		{},                              // livox by default, which needs the lidar
		{Lidar: "lidar", MaxAgeMs: -1},  // negative age
		{Lidar: "lidar", Source: "ros"}, // no such source
		{Source: "dds", AccelerationUnit: "ft/s2"}, // no such unit
	}
	for _, c := range bad {
		if _, _, err := c.Validate("components.0"); err == nil {
			t.Fatalf("%+v passed", c)
		}
	}

	deps, _, err := (&G1LidarIMUConfig{Lidar: "lidar"}).Validate("components.0")
	if err != nil {
		t.Fatal(err)
	}
	if len(deps) != 1 || deps[0] != "lidar" {
		t.Fatalf("livox mode depends on %v, want the lidar", deps)
	}

	// in dds mode the readings come from Unitree's driver, not from our lidar component
	deps, _, err = (&G1LidarIMUConfig{Source: "DDS", AccelerationUnit: "g"}).Validate("components.0")
	if err != nil {
		t.Fatal(err)
	}
	if len(deps) != 0 {
		t.Fatalf("dds mode depends on %v, want nothing", deps)
	}
}

func TestAccelUnitScale(t *testing.T) {
	cases := []struct {
		name string
		acc  r3.Vector
		want float64
	}{
		{"at rest in g", r3.Vector{X: 0.02, Y: -0.01, Z: 1.0}, standardGravity},
		{"tilted in g", r3.Vector{X: 0.6, Y: 0, Z: 0.8}, standardGravity},
		{"at rest in m/s2", r3.Vector{X: 0.2, Y: -0.1, Z: 9.8}, 1},
		{"free fall says nothing", r3.Vector{}, 0},
		{"between the two says nothing", r3.Vector{Z: 3.5}, 0},
	}
	for _, c := range cases {
		if got := accelUnitScale(c.acc); got != c.want {
			t.Fatalf("%s: got %v, want %v", c.name, got, c.want)
		}
	}
}
