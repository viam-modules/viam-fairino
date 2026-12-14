package viamfairino

import (
	_ "embed"
	"fmt"
	"os"
	"path/filepath"
	"sort"
	"strings"

	"go.viam.com/rdk/referenceframe"
)

const (
	ModelFR5    = "fr5"
	ModelFR5WML = "fr5-wml"
	ModelFR20   = "fr20"
)

// Generated from the URDFs by cmd/gen-kinematics-json, not at build time.
//
//go:embed arm/fr5wml_kinematics.json
var fr5wmlKinematicsJSON []byte

//go:embed arm/fr5_kinematics.json
var fr5KinematicsJSON []byte

//go:embed arm/fr20_kinematics.json
var fr20KinematicsJSON []byte

type modelAssets struct {
	urdfRelPath        string
	kinematicsJSON     []byte
	meshVisualDir      string
	numCollisionMeshes int
	// Each joint's rated top speed (°/s), from the vendor's spec listings.
	ratedJointSpeedDeg [6]float64
}

var modelRegistry = map[string]modelAssets{
	ModelFR5WML: {
		urdfRelPath:        "arm/fr5wml.urdf",
		kinematicsJSON:     fr5wmlKinematicsJSON,
		meshVisualDir:      "arm/meshes/fr5wml/visual",
		numCollisionMeshes: 7,
		// The catalogue lists 150 and 180°/s for this model; the lower is assumed for J1-J3.
		ratedJointSpeedDeg: [6]float64{150, 150, 150, 180, 180, 180},
	},
	ModelFR5: {
		urdfRelPath:        "arm/fr5.urdf",
		kinematicsJSON:     fr5KinematicsJSON,
		meshVisualDir:      "arm/meshes/fr5/visual",
		numCollisionMeshes: 7,
		ratedJointSpeedDeg: [6]float64{180, 180, 180, 180, 180, 180},
	},
	ModelFR20: {
		urdfRelPath:        "arm/fr20.urdf",
		kinematicsJSON:     fr20KinematicsJSON,
		meshVisualDir:      "arm/meshes/fr20/visual",
		numCollisionMeshes: 7,
		ratedJointSpeedDeg: [6]float64{120, 120, 120, 180, 180, 180},
	},
}

// Controller robotModel strings look like "FR5-V1-002(V6.0)", "FRCustom(8)-V1-002(FR5-WML)", "FR20-V1-001(V6.0)".
func modelFromRobotModel(robotModel string) (string, bool) {
	u := strings.ToUpper(robotModel)
	mainModel, _, _ := strings.Cut(u, "-")
	switch {
	case mainModel == "FR20":
		return ModelFR20, true
	case strings.Contains(u, "FR5") && strings.Contains(u, "WML"):
		return ModelFR5WML, true
	case strings.Contains(u, "FR5"):
		return ModelFR5, true
	default:
		return "", false
	}
}

func supportedModels() string {
	names := make([]string, 0, len(modelRegistry))
	for name := range modelRegistry {
		names = append(names, name)
	}
	sort.Strings(names)
	return strings.Join(names, ", ")
}

func makeModelFrame(name, model string, useURDF bool, meshDecimationRatios []float64) (referenceframe.Model, error) {
	assets, ok := modelRegistry[model]
	if !ok {
		return nil, fmt.Errorf("unsupported model %q; supported models: %s", model, supportedModels())
	}

	if !useURDF {
		m, err := referenceframe.UnmarshalModelJSON(assets.kinematicsJSON, name)
		if err != nil {
			return nil, fmt.Errorf("failed to parse embedded kinematics JSON for model %q: %w", model, err)
		}
		return m, nil
	}

	root := os.Getenv("VIAM_MODULE_ROOT")
	if root == "" {
		return nil, fmt.Errorf("VIAM_MODULE_ROOT is unset; can't locate %s", assets.urdfRelPath)
	}
	path := filepath.Join(root, assets.urdfRelPath)
	m, err := referenceframe.ParseModelXMLFile(path, name, meshDecimationRatios)
	if err != nil {
		return nil, fmt.Errorf("failed to parse kinematics URDF %s: %w", path, err)
	}
	return m, nil
}
