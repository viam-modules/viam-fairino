//go:build !windows && cgo

package viamfairino

import (
	"context"
	"errors"
	"slices"

	trajex "github.com/viam-modules/trajex/go"
	"github.com/viam-modules/trajex/go/totg"
)

// timeOptimalPath runs trajex's TOTG, as the UR and Yaskawa drivers do. Units are radians and seconds;
// configs holds six joints per sample time.
func timeOptimalPath(
	ctx context.Context, waypoints [][]float64, vel, acc [6]float64, tolerance, sampleHz float64,
) (times, configs []float64, err error) {
	in, err := trajex.NewTensorMap()
	if err != nil {
		return nil, nil, err
	}
	defer in.Close()
	out, err := trajex.NewTensorMap()
	if err != nil {
		return nil, nil, err
	}
	defer out.Close()

	flat := make([]float64, 0, 6*len(waypoints))
	for _, w := range waypoints {
		flat = append(flat, w...)
	}
	if err := in.InsertFloat64s(totg.KeyWaypointsRads, []uint64{uint64(len(waypoints)), 6}, flat); err != nil {
		return nil, nil, err
	}
	if err := in.InsertFloat64s(totg.KeyVelocityLimitsRadsPerSec, []uint64{6}, vel[:]); err != nil {
		return nil, nil, err
	}
	if err := in.InsertFloat64s(totg.KeyAccelerationLimitsRadsPerSec2, []uint64{6}, acc[:]); err != nil {
		return nil, nil, err
	}
	if err := in.InsertScalarFloat64(totg.KeyPathToleranceDeltaRads, tolerance); err != nil {
		return nil, nil, err
	}
	if err := in.InsertScalarFloat64(totg.KeyTrajectorySamplingFreqHz, sampleHz); err != nil {
		return nil, nil, err
	}
	if err := totg.Generate(ctx, in, out); err != nil {
		return nil, nil, err
	}

	// The views alias the map's storage, which Close frees.
	_, t, ok, err := out.ViewFloat64s(totg.KeySampleTimesSec)
	if err != nil {
		return nil, nil, err
	}
	if !ok {
		return nil, nil, errors.New("trajex returned no sample times")
	}
	_, c, ok, err := out.ViewFloat64s(totg.KeyConfigurationsRads)
	if err != nil {
		return nil, nil, err
	}
	if !ok {
		return nil, nil, errors.New("trajex returned no configurations")
	}
	return slices.Clone(t), slices.Clone(c), nil
}
