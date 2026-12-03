package main

import (
	arm "go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
	"viamfairino"
)

func main() {
	module.ModularMain(
		resource.APIModel{API: arm.API, Model: viamfairino.Fairino},
		resource.APIModel{API: gripper.API, Model: viamfairino.Gripper},
	)
}
