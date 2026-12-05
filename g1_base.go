package main

import (
	"context"
	"fmt"

	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var g1BaseModel = resource.NewModel("erh", "viam-unitree", "g1-base")

type G1BaseConfig struct {
	NetworkInterface string `json:"network_interface"`
}

func (c *G1BaseConfig) Validate(path string) ([]string, []string, error) {
	return nil, nil, nil
}

func init() {
	resource.RegisterComponent(base.API, g1BaseModel, resource.Registration[base.Base, *G1BaseConfig]{
		Constructor: newG1Base,
	})
}

type g1Base struct {
	resource.Named
	resource.AlwaysRebuild
	*velocityBase

	loco *LocoClient
}

func newG1Base(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (base.Base, error) {
	cfg, err := resource.NativeConfig[*G1BaseConfig](conf)
	if err != nil {
		return nil, err
	}

	networkInterface := "eth0"
	if cfg.NetworkInterface != "" {
		networkInterface = cfg.NetworkInterface
	}

	logger.Infof("Initializing G1Base with network interface: %s", networkInterface)

	if err := InitDDS(0, networkInterface); err != nil {
		return nil, fmt.Errorf("DDS init: %w", err)
	}

	loco, err := NewLocoClient()
	if err != nil {
		return nil, fmt.Errorf("loco client: %w", err)
	}

	logger.Info("G1Base initialized successfully")

	return &g1Base{
		Named: conf.ResourceName().AsNamed(),
		// 2.0 rad/s at full angular power; 1.0 felt dead below ~full stick.
		velocityBase: newVelocityBase(logger, loco, 1.5, 2.0, moveError),
		loco:         loco,
	}, nil
}

func (b *g1Base) Properties(ctx context.Context, extra map[string]interface{}) (base.Properties, error) {
	return base.Properties{
		WidthMeters: 0.45,
	}, nil
}

func (b *g1Base) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil
}

func (b *g1Base) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	cmdStr, ok := cmd["command"].(string)
	if !ok {
		return map[string]interface{}{}, nil
	}

	var err error
	switch cmdStr {
	case "stand_up":
		_, err = b.loco.StandUp()
	case "sit":
		_, err = b.loco.Sit()
	case "squat":
		_, err = b.loco.Squat()
	case "high_stand":
		_, err = b.loco.HighStand()
	case "low_stand":
		_, err = b.loco.LowStand()
	case "balance_stand":
		_, err = b.loco.BalanceStand()
	case "damp":
		_, err = b.loco.Damp()
	case "zero_torque":
		_, err = b.loco.ZeroTorque()
	case "wave_hand":
		_, err = b.loco.WaveHand()
	case "start":
		_, err = b.loco.Start()
	case "stop_move":
		err = b.loco.StopMove()
	default:
		return map[string]interface{}{"error": "unknown command: " + cmdStr}, nil
	}

	result := map[string]interface{}{"rc": 0.0}
	if err != nil {
		result["rc"] = -1.0
		result["error"] = err.Error()
	}
	return result, nil
}

func (b *g1Base) Close(ctx context.Context) error {
	b.halt()
	b.loco.Close()
	ShutdownDDS()
	return nil
}

// moveError explains a refused walk command when arm_sdk is engaged: Running
// mode (FSM 802) doesn't walk while arm_sdk holds the arms.
func moveError(err error) error {
	if armSDKEngaged() {
		return fmt.Errorf("walk command failed while the arms are engaged through arm_sdk. "+
			"Walking with the arms engaged needs Regular mode (FSM 200, which ready_to_move enters), "+
			"not Running mode (802); or release the arms with an arm component's \"release\" command: %w", err)
	}
	return err
}
