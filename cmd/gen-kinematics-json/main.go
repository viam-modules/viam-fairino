// gen-kinematics-json regenerates each model's embedded kinematics JSON from its URDF; commit the output.
//
// Run from the repo root: go run ./cmd/gen-kinematics-json
package main

import (
	"encoding/json"
	"fmt"
	"os"

	"go.viam.com/rdk/referenceframe"
)

// numCollisionMeshes counts the URDF's <collision><mesh> elements: ParseModelXMLFile wants one ratio per mesh, not per joint.
type genModel struct {
	urdfPath           string
	jsonPath           string
	numCollisionMeshes int
	decimationRatio    float64
}

// Must stay in sync with modelRegistry (kinematics.go).
var models = []genModel{
	{"arm/fr5wml.urdf", "arm/fr5wml_kinematics.json", 7, vendorCADDecimationRatio},
	{"arm/fr5.urdf", "arm/fr5_kinematics.json", 7, vendorCADDecimationRatio},
	// Already small convex hulls; decimating them would only distort them.
	{"arm/fr20.urdf", "arm/fr20_kinematics.json", 7, 1},
}

// Fraction of triangles kept: the JSON is embedded in the binary, and undecimated FR5-WML came to 21.5MB.
const vendorCADDecimationRatio = 0.1

func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func run() error {
	for _, m := range models {
		if err := genOne(m); err != nil {
			return err
		}
	}
	return nil
}

func genOne(m genModel) error {
	ratios := make([]float64, m.numCollisionMeshes)
	for i := range ratios {
		ratios[i] = m.decimationRatio
	}

	model, err := referenceframe.ParseModelXMLFile(m.urdfPath, "fairino", ratios)
	if err != nil {
		return fmt.Errorf("parsing %s: %w", m.urdfPath, err)
	}

	cfg := model.ModelConfig()
	// Left set, "original_file" overrides the JSON extension on load and GetKinematics reports URDF, not SVA.
	cfg.OriginalFile = nil

	data, err := json.MarshalIndent(cfg, "", "  ")
	if err != nil {
		return fmt.Errorf("marshaling kinematics config: %w", err)
	}
	data = append(data, '\n')

	if err := os.WriteFile(m.jsonPath, data, 0o644); err != nil {
		return fmt.Errorf("writing %s: %w", m.jsonPath, err)
	}
	fmt.Printf("wrote %s (%d bytes)\n", m.jsonPath, len(data))
	return nil
}
