package viamfairino

import (
	"fmt"

	"go.viam.com/rdk/referenceframe"
)

// AG-105-145 total finger travel, both fingers combined.
const gripperStrokeMM = 145.0

// Approximate AG-105-145 dimensions in mm, not from CAD; collision checks against them are rough.
const (
	gripperBodyX = 90.0
	gripperBodyY = 146.0
	gripperBodyZ = 100.0

	gripperFingerX = 25.0
	gripperFingerY = 15.0
	gripperFingerZ = 90.0

	gripperFingerZOffset = 145.0

	gripperFingerYRest = 10.0
)

// RDK models allow only one leaf frame, so right_slide hangs off left_finger instead of the base.
func makeGripperModel(name string, strokeMM float64) (referenceframe.Model, error) {
	half := strokeMM / 2

	jsonStr := fmt.Sprintf(`{
  "name": %q,
  "kinematic_param_type": "SVA",
  "links": [
    {
      "id": "gripper_base",
      "parent": "world",
      "translation": {"X": 0, "Y": 0, "Z": 0},
      "geometry": {"type": "box", "x": %g, "y": %g, "z": %g, "translation": {"X": 0, "Y": 0, "Z": %g}, "label": "gripper_body"}
    },
    {
      "id": "left_finger",
      "parent": "left_slide",
      "translation": {"X": 0, "Y": 0, "Z": 0},
      "geometry": {"type": "box", "x": %g, "y": %g, "z": %g, "translation": {"X": 0, "Y": %g, "Z": %g}, "label": "left_finger"}
    },
    {
      "id": "right_finger",
      "parent": "right_slide",
      "translation": {"X": 0, "Y": 0, "Z": 0},
      "geometry": {"type": "box", "x": %g, "y": %g, "z": %g, "translation": {"X": 0, "Y": %g, "Z": %g}, "label": "right_finger"}
    }
  ],
  "joints": [
    {"id": "left_slide",  "type": "prismatic", "parent": "gripper_base", "axis": {"X": 0, "Y": 1,  "Z": 0}, "min": 0, "max": %g},
    {"id": "right_slide", "type": "prismatic", "parent": "left_finger",  "axis": {"X": 0, "Y": -1, "Z": 0}, "min": 0, "max": %g}
  ]
}`,
		name,
		gripperBodyX, gripperBodyY, gripperBodyZ, gripperBodyZ/2,
		gripperFingerX, gripperFingerY, gripperFingerZ, gripperFingerYRest, gripperFingerZOffset,
		gripperFingerX, gripperFingerY, gripperFingerZ, -gripperFingerYRest, gripperFingerZOffset,
		half, strokeMM,
	)

	model, err := referenceframe.UnmarshalModelJSON([]byte(jsonStr), name)
	if err != nil {
		return nil, fmt.Errorf("building gripper kinematic model: %w", err)
	}
	return model, nil
}

// 0% is closed, 100% fully open. [d, 2d] puts the fingers at +d and -d since right_slide rides on left_slide.
func positionToInputs(percent float64, strokeMM float64) []referenceframe.Input {
	if percent < 0 {
		percent = 0
	}
	if percent > 100 {
		percent = 100
	}
	d := percent / 100 * (strokeMM / 2)
	return []referenceframe.Input{referenceframe.Input(d), referenceframe.Input(2 * d)}
}

func inputsToPercent(inputs []referenceframe.Input, strokeMM float64) float64 {
	if len(inputs) == 0 || strokeMM <= 0 {
		return 0
	}
	percent := float64(inputs[0]) / (strokeMM / 2) * 100
	if percent < 0 {
		percent = 0
	}
	if percent > 100 {
		percent = 100
	}
	return percent
}
