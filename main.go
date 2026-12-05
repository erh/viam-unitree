// Package main implements the viam-unitree module for Unitree robots: the G1 humanoid and the A2 / A2-W quadruped.
package main

import (
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/audioout"
	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/components/generic"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/components/powersensor"
	toggleswitch "go.viam.com/rdk/components/switch"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
)

func main() {
	module.ModularMain(
		resource.APIModel{API: base.API, Model: g1BaseModel},
		resource.APIModel{API: camera.API, Model: g1CameraModel},
		resource.APIModel{API: camera.API, Model: g1LidarModel},
		resource.APIModel{API: camera.API, Model: g1DepthModel},
		resource.APIModel{API: generic.API, Model: g1Model},
		resource.APIModel{API: toggleswitch.API, Model: g1SwitchModel},
		resource.APIModel{API: powersensor.API, Model: g1BatteryModel},
		resource.APIModel{API: arm.API, Model: g1LeftArmModel},
		resource.APIModel{API: arm.API, Model: g1RightArmModel},
		resource.APIModel{API: arm.API, Model: g1BodyModel},
		resource.APIModel{API: movementsensor.API, Model: g1MovementSensorModel},
		resource.APIModel{API: gripper.API, Model: g1HandModel},
		resource.APIModel{API: audioout.API, Model: g1SpeakerModel},
		resource.APIModel{API: base.API, Model: a2BaseModel},
		resource.APIModel{API: movementsensor.API, Model: a2MovementSensorModel},
	)
}
