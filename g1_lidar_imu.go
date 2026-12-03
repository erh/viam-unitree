package main

import (
	"context"
	"fmt"
	"math"
	"strings"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	geo "github.com/kellydunn/golang-geo"

	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var g1LidarIMUModel = resource.NewModel("erh", "viam-unitree", "g1-lidar-imu")

const (
	standardGravity         = 9.80665
	defaultLidarIMUMaxAgeMs = 500
	defaultLidarIMUTopic    = "rt/utlidar/imu_livox_mid360"
)

// G1LidarIMUConfig configures the movement sensor for the IMU inside the
// Mid-360.
type G1LidarIMUConfig struct {
	// Source selects where the readings come from, and should be the same as
	// the lidar component's, since only one of the two can talk to the unit:
	//   "livox" (default) — the Livox SDK connection the lidar component opens
	//   "dds"             — a sensor_msgs Imu DDS topic from Unitree's lidar driver
	Source string `json:"source"`

	// Lidar is the name of the g1-lidar component. Required when Source is
	// "livox", where that component has to run in "livox" mode too.
	Lidar string `json:"lidar"`

	// Topic is used when Source is "dds". Defaults to
	// "rt/utlidar/imu_livox_mid360".
	Topic string `json:"topic"`

	// NetworkInterface is the interface DDS runs on when Source is "dds".
	// Defaults to "eth0".
	NetworkInterface string `json:"network_interface"`

	// AccelerationUnit says what the DDS topic's linear_acceleration is in:
	// "g", "m/s2", or "auto" (default), which tells the two apart by the
	// size of gravity in the first samples. The Livox SDK always sends g.
	AccelerationUnit string `json:"acceleration_unit"`

	// MaxAgeMs is how old the newest sample may be before a read fails
	// instead of returning it. Defaults to 500. The unit sends at 200 Hz, so
	// a sample older than this means the stream has stopped.
	MaxAgeMs int `json:"max_age_ms"`
}

func (c *G1LidarIMUConfig) source() string {
	if s := strings.ToLower(c.Source); s != "" {
		return s
	}
	return "livox"
}

func (c *G1LidarIMUConfig) Validate(path string) ([]string, []string, error) {
	if c.MaxAgeMs < 0 {
		return nil, nil, fmt.Errorf("%s: max_age_ms cannot be negative", path)
	}
	switch strings.ToLower(c.AccelerationUnit) {
	case "", "auto", "g", "m/s2":
	default:
		return nil, nil, fmt.Errorf("%s: acceleration_unit %q (want \"auto\", \"g\" or \"m/s2\")", path, c.AccelerationUnit)
	}
	switch c.source() {
	case "livox":
		if c.Lidar == "" {
			return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "lidar")
		}
		return []string{c.Lidar}, nil, nil
	case "dds":
		return nil, nil, nil
	default:
		return nil, nil, fmt.Errorf("%s: unknown source %q (want \"livox\" or \"dds\")", path, c.Source)
	}
}

func init() {
	resource.RegisterComponent(movementsensor.API, g1LidarIMUModel,
		resource.Registration[movementsensor.MovementSensor, *G1LidarIMUConfig]{
			Constructor: newG1LidarIMU,
		})
}

// g1LidarIMU reports the Mid-360's own IMU. It sits inside the lidar, so it
// moves with the lidar whatever the head does, which the IMU in the torso
// does not. It gives rates and acceleration only. The unit does not compute
// an orientation, and we do not make one up here.
type g1LidarIMU struct {
	resource.Named
	resource.AlwaysRebuild

	logger logging.Logger
	maxAge time.Duration

	// set in dds mode, nil in livox mode
	dds *LidarIMUClient

	mu sync.Mutex
	// what one unit of the topic's acceleration is in m/s^2. Zero until it is
	// known, which in "auto" is after the first sample that settles it.
	accelScale float64
}

func newG1LidarIMU(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (movementsensor.MovementSensor, error) {
	cfg, err := resource.NativeConfig[*G1LidarIMUConfig](conf)
	if err != nil {
		return nil, err
	}
	maxAgeMs := defaultLidarIMUMaxAgeMs
	if cfg.MaxAgeMs > 0 {
		maxAgeMs = cfg.MaxAgeMs
	}
	out := &g1LidarIMU{
		Named:  conf.ResourceName().AsNamed(),
		logger: logger,
		maxAge: time.Duration(maxAgeMs) * time.Millisecond,
	}

	switch cfg.source() {
	case "livox":
		// we only need the lidar to exist, since it is what starts the SDK
		if _, err := camera.FromDependencies(deps, cfg.Lidar); err != nil {
			return nil, fmt.Errorf("lidar %q: %w", cfg.Lidar, err)
		}
		if currentLivox() == nil {
			return nil, fmt.Errorf("lidar %q is not running in livox mode, so its IMU has to come from source \"dds\"", cfg.Lidar)
		}
		out.accelScale = standardGravity
		logger.Infof("G1LidarIMU: reading the Mid-360's IMU over the Livox SDK (lidar=%s)", cfg.Lidar)

	case "dds":
		networkInterface := "eth0"
		if cfg.NetworkInterface != "" {
			networkInterface = cfg.NetworkInterface
		}
		topic := defaultLidarIMUTopic
		if cfg.Topic != "" {
			topic = cfg.Topic
		}
		if err := InitDDS(0, networkInterface); err != nil {
			return nil, fmt.Errorf("DDS init: %w", err)
		}
		client, err := NewLidarIMUClient(topic)
		if err != nil {
			ShutdownDDS()
			return nil, fmt.Errorf("imu subscribe: %w", err)
		}
		out.dds = client
		switch strings.ToLower(cfg.AccelerationUnit) {
		case "g":
			out.accelScale = standardGravity
		case "m/s2":
			out.accelScale = 1
		}
		logger.Infof("G1LidarIMU: reading the Mid-360's IMU from DDS (interface=%s topic=%s)", networkInterface, topic)
	}
	return out, nil
}

// accelUnitScale works out from one sample what the acceleration is measured
// in. A unit that is not in free fall or being knocked reads about 1 if the
// numbers are g and about 9.8 if they are m/s^2, and nothing in between. It
// returns how many m/s^2 one unit is, or 0 when the sample does not say.
func accelUnitScale(acc r3.Vector) float64 {
	switch n := acc.Norm(); {
	case n > 0.5 && n < 2:
		return standardGravity
	case n > 5 && n < 20:
		return 1
	default:
		return 0
	}
}

// latest returns the newest sample: the rates in rad/s and the acceleration
// in m/s^2, and how long ago it arrived.
func (s *g1LidarIMU) latest() (gyro, acc r3.Vector, age time.Duration, err error) {
	var raw r3.Vector
	if s.dds != nil {
		st, err := s.dds.Latest()
		if err != nil {
			return r3.Vector{}, r3.Vector{}, 0, err
		}
		gyro, raw, age = st.Gyro, st.Accel, time.Since(st.Arrived)
	} else {
		livox := currentLivox()
		if livox == nil {
			return r3.Vector{}, r3.Vector{}, 0, fmt.Errorf("the lidar is not running in livox mode")
		}
		if gyro, raw, age, err = livox.LatestIMU(); err != nil {
			return r3.Vector{}, r3.Vector{}, 0, err
		}
	}
	if age > s.maxAge {
		return r3.Vector{}, r3.Vector{}, age, fmt.Errorf("the newest IMU sample from the lidar is %s old", age)
	}

	s.mu.Lock()
	defer s.mu.Unlock()
	if s.accelScale == 0 {
		// once it is known it stays, so a hard knock later cannot flip it
		if s.accelScale = accelUnitScale(raw); s.accelScale == 0 {
			return r3.Vector{}, r3.Vector{}, age, fmt.Errorf(
				"cannot tell the unit of the acceleration from a sample of size %.2f, set acceleration_unit", raw.Norm())
		}
		s.logger.Infof("G1LidarIMU: taking the topic's acceleration as %s", map[bool]string{true: "g", false: "m/s^2"}[s.accelScale != 1])
	}
	return gyro, raw.Mul(s.accelScale), age, nil
}

func (s *g1LidarIMU) AngularVelocity(ctx context.Context, extra map[string]interface{}) (spatialmath.AngularVelocity, error) {
	gyro, _, _, err := s.latest()
	if err != nil {
		return spatialmath.AngularVelocity{}, err
	}
	return radPerSecToAngularVelocity(gyro), nil
}

func (s *g1LidarIMU) LinearAcceleration(ctx context.Context, extra map[string]interface{}) (r3.Vector, error) {
	_, acc, _, err := s.latest()
	if err != nil {
		return r3.Vector{}, err
	}
	return acc, nil
}

// radPerSecToAngularVelocity converts to the degrees a second Viam uses.
func radPerSecToAngularVelocity(v r3.Vector) spatialmath.AngularVelocity {
	const toDeg = 180.0 / math.Pi
	return spatialmath.AngularVelocity{X: v.X * toDeg, Y: v.Y * toDeg, Z: v.Z * toDeg}
}

func (s *g1LidarIMU) Position(ctx context.Context, extra map[string]interface{}) (*geo.Point, float64, error) {
	return nil, 0, movementsensor.ErrMethodUnimplementedPosition
}

func (s *g1LidarIMU) LinearVelocity(ctx context.Context, extra map[string]interface{}) (r3.Vector, error) {
	return r3.Vector{}, movementsensor.ErrMethodUnimplementedLinearVelocity
}

func (s *g1LidarIMU) CompassHeading(ctx context.Context, extra map[string]interface{}) (float64, error) {
	return 0, movementsensor.ErrMethodUnimplementedCompassHeading
}

func (s *g1LidarIMU) Orientation(ctx context.Context, extra map[string]interface{}) (spatialmath.Orientation, error) {
	return nil, movementsensor.ErrMethodUnimplementedOrientation
}

func (s *g1LidarIMU) Properties(ctx context.Context, extra map[string]interface{}) (*movementsensor.Properties, error) {
	return &movementsensor.Properties{
		AngularVelocitySupported:    true,
		LinearAccelerationSupported: true,
	}, nil
}

func (s *g1LidarIMU) Accuracy(ctx context.Context, extra map[string]interface{}) (*movementsensor.Accuracy, error) {
	return movementsensor.UnimplementedOptionalAccuracies(), nil
}

func (s *g1LidarIMU) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	readings, err := movementsensor.DefaultAPIReadings(ctx, s, extra)
	if err != nil {
		return nil, err
	}
	if _, _, age, err := s.latest(); err == nil {
		readings["sample_age_ms"] = age.Milliseconds()
	}
	return readings, nil
}

func (s *g1LidarIMU) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

// Close releases the DDS subscription in dds mode. In livox mode there is
// nothing to release, since the lidar component owns the SDK.
func (s *g1LidarIMU) Close(ctx context.Context) error {
	s.mu.Lock()
	client := s.dds
	s.dds = nil
	s.mu.Unlock()

	if client == nil {
		return nil
	}
	client.Close()
	ShutdownDDS()
	return nil
}
