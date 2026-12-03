package viamfairino

import (
	"math"
	"testing"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

// Must cover every model in modelRegistry.
var testModels = []string{ModelFR5, ModelFR5WML, ModelFR20}

func buildBothModels(t *testing.T, model string) (referenceframe.Model, referenceframe.Model) {
	t.Helper()
	t.Setenv("VIAM_MODULE_ROOT", ".")

	jsonModel, err := makeModelFrame("fairino", model, false, nil)
	if err != nil {
		t.Fatalf("makeModelFrame (json, %s): %v", model, err)
	}
	urdfModel, err := makeModelFrame("fairino", model, true, nil)
	if err != nil {
		t.Fatalf("makeModelFrame (urdf, %s): %v", model, err)
	}
	return jsonModel, urdfModel
}

func degToInputs(deg []float64) []referenceframe.Input {
	inputs := make([]referenceframe.Input, len(deg))
	for i, d := range deg {
		inputs[i] = d * math.Pi / 180
	}
	return inputs
}

// Catches the generated JSON drifting from its URDF when cmd/gen-kinematics-json isn't rerun.
func TestJSONURDFJointLimitsAgree(t *testing.T) {
	for _, model := range testModels {
		t.Run(model, func(t *testing.T) {
			jsonModel, urdfModel := buildBothModels(t, model)

			jsonLimits := jsonModel.DoF()
			urdfLimits := urdfModel.DoF()
			if len(jsonLimits) != len(urdfLimits) {
				t.Fatalf("DoF count mismatch: json=%d urdf=%d", len(jsonLimits), len(urdfLimits))
			}

			const epsilon = 1e-4 // radians; JSON round-trips through degrees, so allow float rounding
			for i := range jsonLimits {
				if math.Abs(jsonLimits[i].Min-urdfLimits[i].Min) > epsilon {
					t.Errorf("joint %d: Min mismatch: json=%.6f urdf=%.6f", i, jsonLimits[i].Min, urdfLimits[i].Min)
				}
				if math.Abs(jsonLimits[i].Max-urdfLimits[i].Max) > epsilon {
					t.Errorf("joint %d: Max mismatch: json=%.6f urdf=%.6f", i, jsonLimits[i].Max, urdfLimits[i].Max)
				}
			}
		})
	}
}

func TestJSONURDFForwardKinematicsAgree(t *testing.T) {
	poses := [][]float64{
		{0, 0, 0, 0, 0, 0},
		{20, -15, 10, -20, 15, -10},
		{-20, 15, -10, 20, -15, 10},
	}

	for _, model := range testModels {
		t.Run(model, func(t *testing.T) {
			jsonModel, urdfModel := buildBothModels(t, model)

			for _, deg := range poses {
				inputs := degToInputs(deg)
				jsonPose, err := jsonModel.Transform(inputs)
				if err != nil {
					t.Fatalf("json model Transform(%v): %v", deg, err)
				}
				urdfPose, err := urdfModel.Transform(inputs)
				if err != nil {
					t.Fatalf("urdf model Transform(%v): %v", deg, err)
				}
				if !spatialmath.PoseAlmostEqual(jsonPose, urdfPose) {
					t.Errorf("pose mismatch at %v deg:\n  json: %v\n  urdf: %v", deg, jsonPose, urdfPose)
				}
			}
		})
	}
}
