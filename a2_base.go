package main

import (
	"context"
	"fmt"
	"math"

	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var a2BaseModel = resource.NewModel("erh", "viam-unitree", "a2-base")

// A2BaseConfig configures the Unitree A2 / A2-W base.
type A2BaseConfig struct {
	NetworkInterface string `json:"network_interface"`
	// MaxLinearMps and MaxAngularRadps scale SetPower's -1..1 (defaults 1.0 m/s
	// and 2.0 rad/s).
	MaxLinearMps    float64 `json:"max_linear_mps,omitempty"`
	MaxAngularRadps float64 `json:"max_angular_radps,omitempty"`
	// WidthMeters is reported in Properties (default 0.45).
	WidthMeters float64 `json:"width_meters,omitempty"`
}

func (c *A2BaseConfig) Validate(path string) ([]string, []string, error) {
	if c.MaxLinearMps < 0 || c.MaxAngularRadps < 0 || c.WidthMeters < 0 {
		return nil, nil, fmt.Errorf("%s: max_linear_mps, max_angular_radps and width_meters must not be negative", path)
	}
	return nil, nil, nil
}

func init() {
	resource.RegisterComponent(base.API, a2BaseModel, resource.Registration[base.Base, *A2BaseConfig]{
		Constructor: newA2Base,
	})
}

type a2Base struct {
	resource.Named
	resource.AlwaysRebuild
	*velocityBase

	sport *A2SportClient
	width float64
}

func newA2Base(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (base.Base, error) {
	cfg, err := resource.NativeConfig[*A2BaseConfig](conf)
	if err != nil {
		return nil, err
	}

	networkInterface := "eth0"
	if cfg.NetworkInterface != "" {
		networkInterface = cfg.NetworkInterface
	}
	maxLin, maxAng, width := 1.0, 2.0, 0.45
	if cfg.MaxLinearMps > 0 {
		maxLin = cfg.MaxLinearMps
	}
	if cfg.MaxAngularRadps > 0 {
		maxAng = cfg.MaxAngularRadps
	}
	if cfg.WidthMeters > 0 {
		width = cfg.WidthMeters
	}

	logger.Infof("Initializing A2Base with network interface: %s", networkInterface)

	if err := InitDDS(0, networkInterface); err != nil {
		return nil, fmt.Errorf("DDS init: %w", err)
	}

	sport, err := NewA2SportClient()
	if err != nil {
		ShutdownDDS()
		return nil, fmt.Errorf("sport client: %w", err)
	}

	return &a2Base{
		Named:        conf.ResourceName().AsNamed(),
		velocityBase: newVelocityBase(logger, sport, maxLin, maxAng, nil),
		sport:        sport,
		width:        width,
	}, nil
}

func (b *a2Base) Properties(ctx context.Context, extra map[string]interface{}) (base.Properties, error) {
	return base.Properties{WidthMeters: b.width}, nil
}

func (b *a2Base) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil
}

// DoCommand exposes the A2 sport service. {"command": "<name>", ...}; see
// erh_viam-unitree_a2-base.md for the list and arguments.
func (b *a2Base) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	cmdStr, ok := cmd["command"].(string)
	if !ok {
		return nil, fmt.Errorf(`DoCommand needs a "command" string`)
	}

	s := b.sport
	var err error
	switch cmdStr {
	case "damp":
		err = s.Damp()
	case "balance_stand":
		err = s.BalanceStand()
	case "stop_move":
		err = b.Stop(ctx, nil)
	case "stand_up":
		err = s.StandUp()
	case "stand_down":
		err = s.StandDown()
	case "recovery_stand":
		err = s.RecoveryStand()
	case "reset_estimator":
		err = s.ResetEstimator()
	case "front_flip":
		err = s.FrontFlip()
	case "back_flip":
		err = s.BackFlip()
	case "euler":
		err = s.Euler(floatArg(cmd, "roll"), floatArg(cmd, "pitch"), floatArg(cmd, "yaw"))
	case "body_position", "pose":
		err = s.BodyPosition(floatArg(cmd, "x"), floatArg(cmd, "y"), floatArg(cmd, "z"), floatArg(cmd, "yaw"))
	case "body_height":
		h, ok := cmd["height"].(float64)
		if !ok {
			return nil, fmt.Errorf(`body_height needs a numeric "height"`)
		}
		err = s.BodyHeight(float32(h))
	case "switch_gait":
		g, ok := cmd["gait"].(float64)
		if !ok {
			return nil, fmt.Errorf(`switch_gait needs a numeric "gait"`)
		}
		err = s.SwitchGait(int(g))
	case "speed_level":
		l, ok := cmd["level"].(float64)
		if !ok {
			return nil, fmt.Errorf(`speed_level needs a numeric "level"`)
		}
		err = s.SpeedLevel(int(l))
	case "auto_recovery":
		err = s.SetAutoRecovery(boolArg(cmd, "enable", true))
	case "left_side_gait":
		err = s.LeftSideGait(boolArg(cmd, "enter", true))
	case "right_side_gait":
		err = s.RightSideGait(boolArg(cmd, "enter", true))
	case "handstand":
		err = s.HandStand(boolArg(cmd, "enter", true))
	case "biped_stand":
		err = s.BipedStand(boolArg(cmd, "enter", true))
	case "trajectory":
		path, perr := parseA2Path(cmd["path"])
		if perr != nil {
			return nil, perr
		}
		feedback := 1
		if f, ok := cmd["feedback_mode"].(float64); ok {
			feedback = int(f)
		}
		err = s.Trajectory(path, feedback)
	case "get_state":
		state, serr := s.GetState()
		if serr != nil {
			return nil, serr
		}
		return state, nil
	default:
		return nil, fmt.Errorf("unknown command: %s", cmdStr)
	}
	if err != nil {
		return nil, fmt.Errorf("%s: %w", cmdStr, err)
	}
	return map[string]interface{}{"rc": 0.0}, nil
}

// parseA2Path reads [{"t":s,"x":m,"y":m,"yaw":rad}, ...]; "t_from_start" may
// stand for "t". Yaw is optional.
func parseA2Path(v interface{}) ([]A2PathPoint, error) {
	raw, ok := v.([]interface{})
	if !ok || len(raw) == 0 {
		return nil, fmt.Errorf(`trajectory needs a non-empty "path" list of {"t", "x", "y", "yaw"}`)
	}
	path := make([]A2PathPoint, 0, len(raw))
	last := math.Inf(-1)
	for i, p := range raw {
		m, ok := p.(map[string]interface{})
		if !ok {
			return nil, fmt.Errorf("path[%d] is not an object", i)
		}
		t, ok := m["t"].(float64)
		if !ok {
			t, ok = m["t_from_start"].(float64)
		}
		if !ok {
			return nil, fmt.Errorf(`path[%d] needs a numeric "t" (seconds from start)`, i)
		}
		if t < last {
			return nil, fmt.Errorf("path[%d]: times must not decrease", i)
		}
		last = t
		path = append(path, A2PathPoint{
			TFromStart: float32(t),
			X:          floatArg(m, "x"),
			Y:          floatArg(m, "y"),
			Yaw:        floatArg(m, "yaw"),
		})
	}
	return path, nil
}

func floatArg(m map[string]interface{}, key string) float32 {
	f, _ := m[key].(float64)
	return float32(f)
}

func boolArg(m map[string]interface{}, key string, def bool) bool {
	if b, ok := m[key].(bool); ok {
		return b
	}
	return def
}

func (b *a2Base) Close(ctx context.Context) error {
	b.halt()
	b.sport.Close()
	ShutdownDDS()
	return nil
}
