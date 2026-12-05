package main

import (
	"encoding/json"
	"fmt"
	"strconv"
)

// Unitree A2 / A2-W sport service API IDs, from unitree_sdk2
// include/unitree/robot/a2/sport/sport_api.hpp (service "sport", API 1.0.0.1).
// The A2 shares the "sport" service name with the G1, but its IDs and JSON
// shapes follow the Go2 family, not the G1 loco client's 7xxx IDs.
const (
	a2ApiDamp           int64 = 1001
	a2ApiBalanceStand   int64 = 1002
	a2ApiStopMove       int64 = 1003
	a2ApiStandUp        int64 = 1004
	a2ApiStandDown      int64 = 1005
	a2ApiRecoveryStand  int64 = 1006
	a2ApiEuler          int64 = 1007
	a2ApiMove           int64 = 1008
	a2ApiBodyPosition   int64 = 1009
	a2ApiSwitchGait     int64 = 1011
	a2ApiBodyHeight     int64 = 1013
	a2ApiSpeedLevel     int64 = 1015
	a2ApiLeftSideGait   int64 = 1016
	a2ApiRightSideGait  int64 = 1017
	a2ApiHandStand      int64 = 1018
	a2ApiBipedStand     int64 = 1019
	a2ApiFrontFlip      int64 = 1020
	a2ApiBackFlip       int64 = 1021
	a2ApiGetState       int64 = 1034
	a2ApiTrajectory     int64 = 1035
	a2ApiSetAutoRecover int64 = 1040
	a2ApiResetEstimator int64 = 1111
)

// a2FsmNames maps the A2 sport FSM ids (SportModeState.mode, and fsm_id from
// GetState) to names, from unitree_sdk2 a2/sport/sport_client.hpp.
var a2FsmNames = map[int]string{
	0:  "passive",
	1:  "stand_down",
	2:  "stand_up",
	3:  "default",
	4:  "running",
	5:  "climb",
	6:  "left_side_gait",
	7:  "right_side_gait",
	8:  "handstand",
	9:  "biped_stand",
	10: "front_flip",
	11: "back_flip",
	12: "recovery",
	13: "base_height_ctrl",
	14: "pose",
	15: "euler",
}

func a2FsmName(id int) string {
	if n, ok := a2FsmNames[id]; ok {
		return n
	}
	return "unknown_" + strconv.Itoa(id)
}

// A2PathPoint is one point of an A2 Trajectory, in the odometry frame:
// meters, radians, seconds from the start of the path.
type A2PathPoint struct {
	TFromStart float32 `json:"t_from_start"`
	X          float32 `json:"x"`
	Y          float32 `json:"y"`
	Yaw        float32 `json:"yaw"`
}

// A2SportClient wraps the Unitree A2 (and A2-W) sport service.
type A2SportClient struct {
	rpc *RPCClient
}

// a2CallTimeoutMs covers stance changes, which answer only once done; the
// SDK example uses 25 s.
const a2CallTimeoutMs = 25000

func NewA2SportClient() (*A2SportClient, error) {
	rpc, err := NewRPCClient("sport", true)
	if err != nil {
		return nil, err
	}
	return &A2SportClient{rpc: rpc}, nil
}

func (a *A2SportClient) call(apiID int64, params interface{}, timeoutMs int) (string, error) {
	p := ""
	if params != nil {
		b, err := json.Marshal(params)
		if err != nil {
			return "", err
		}
		p = string(b)
	}
	data, _, err := a.rpc.Call(apiID, p, timeoutMs)
	return data, err
}

func (a *A2SportClient) callData(apiID int64, v interface{}) error {
	_, err := a.call(apiID, map[string]interface{}{"data": v}, a2CallTimeoutMs)
	return err
}

func (a *A2SportClient) callEmpty(apiID int64) error {
	_, err := a.call(apiID, nil, a2CallTimeoutMs)
	return err
}

// Move sets body velocity: vx forward and vy left in m/s, vyaw
// counterclockwise in rad/s. Re-send at ~10 Hz to keep moving.
func (a *A2SportClient) Move(vx, vy, vyaw float32) error {
	_, err := a.call(a2ApiMove, map[string]float32{"x": vx, "y": vy, "z": vyaw}, 1000)
	return err
}

func (a *A2SportClient) StopMove() error {
	_, err := a.call(a2ApiStopMove, nil, 1000)
	return err
}

func (a *A2SportClient) Damp() error          { return a.callEmpty(a2ApiDamp) }
func (a *A2SportClient) BalanceStand() error  { return a.callEmpty(a2ApiBalanceStand) }
func (a *A2SportClient) StandUp() error       { return a.callEmpty(a2ApiStandUp) }
func (a *A2SportClient) StandDown() error     { return a.callEmpty(a2ApiStandDown) }
func (a *A2SportClient) RecoveryStand() error { return a.callEmpty(a2ApiRecoveryStand) }
func (a *A2SportClient) FrontFlip() error     { return a.callEmpty(a2ApiFrontFlip) }
func (a *A2SportClient) BackFlip() error      { return a.callEmpty(a2ApiBackFlip) }
func (a *A2SportClient) ResetEstimator() error {
	return a.callEmpty(a2ApiResetEstimator)
}

// Euler sets the standing body attitude in radians.
func (a *A2SportClient) Euler(roll, pitch, yaw float32) error {
	_, err := a.call(a2ApiEuler, map[string]float32{"x": roll, "y": pitch, "z": yaw}, a2CallTimeoutMs)
	return err
}

// BodyPosition offsets the standing body: x, y, z in meters, yaw in radians.
func (a *A2SportClient) BodyPosition(x, y, z, yaw float32) error {
	_, err := a.call(a2ApiBodyPosition, map[string]float32{"x": x, "y": y, "z": z, "yaw": yaw}, a2CallTimeoutMs)
	return err
}

func (a *A2SportClient) SwitchGait(gait int) error  { return a.callData(a2ApiSwitchGait, gait) }
func (a *A2SportClient) BodyHeight(h float32) error { return a.callData(a2ApiBodyHeight, h) }
func (a *A2SportClient) SpeedLevel(level int) error { return a.callData(a2ApiSpeedLevel, level) }
func (a *A2SportClient) LeftSideGait(enter bool) error {
	return a.callData(a2ApiLeftSideGait, boolInt(enter))
}
func (a *A2SportClient) RightSideGait(enter bool) error {
	return a.callData(a2ApiRightSideGait, boolInt(enter))
}
func (a *A2SportClient) HandStand(enter bool) error {
	return a.callData(a2ApiHandStand, boolInt(enter))
}
func (a *A2SportClient) BipedStand(enter bool) error {
	return a.callData(a2ApiBipedStand, boolInt(enter))
}
func (a *A2SportClient) SetAutoRecovery(on bool) error {
	return a.callData(a2ApiSetAutoRecover, boolInt(on))
}

// Trajectory follows a timed path. feedbackMode 1 closes the loop on the
// robot's odometry, as the SDK example does.
func (a *A2SportClient) Trajectory(path []A2PathPoint, feedbackMode int) error {
	_, err := a.call(a2ApiTrajectory, map[string]interface{}{
		"path":          path,
		"feedback_mode": feedbackMode,
		"external_x":    0,
		"external_y":    0,
		"external_yaw":  0,
	}, a2CallTimeoutMs)
	return err
}

// GetState returns the sport service's state map: fsm_id, fsm_name,
// speed_level, auto_recovery_switch, process_state. Values arrive as strings
// or numbers depending on firmware, so they are kept as decoded.
func (a *A2SportClient) GetState() (map[string]interface{}, error) {
	data, err := a.call(a2ApiGetState, nil, 5000)
	if err != nil {
		return nil, err
	}
	state := map[string]interface{}{}
	if data == "" {
		return state, nil
	}
	if err := json.Unmarshal([]byte(data), &state); err != nil {
		return nil, fmt.Errorf("parse sport state %q: %w", data, err)
	}
	return state, nil
}

func (a *A2SportClient) Close() {
	a.rpc.Close()
}

func boolInt(b bool) int {
	if b {
		return 1
	}
	return 0
}
