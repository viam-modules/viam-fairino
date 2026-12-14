//go:build windows || !cgo

package viamfairino

import (
	"context"
	"errors"
)

func timeOptimalPath(context.Context, [][]float64, [6]float64, [6]float64, float64, float64) ([]float64, []float64, error) {
	return nil, nil, errors.New("this build has no trajex, which needs cgo")
}
