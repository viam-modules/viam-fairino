package viamfairino

import (
	"context"
	"errors"
	"math"
	"strconv"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	rdkutils "go.viam.com/rdk/utils"
)

func servoJTarget(t *testing.T, data string) [6]float64 {
	t.Helper()
	fields := strings.Split(strings.TrimPrefix(data, "ServoJ("), ",")
	var deg [6]float64
	for i := range deg {
		v, err := strconv.ParseFloat(fields[i], 64)
		if err != nil {
			t.Fatalf("parsing %q: %v", data, err)
		}
		deg[i] = v
	}
	return deg
}

// smoothTestArm reports the arm at final once the first ServoJ goes out, so the stream can settle.
func smoothTestArm(t *testing.T, f *fakeCommandPort, cfg Config, final [6]float64) *fairinoArm {
	t.Helper()
	cfg.SmoothJointPaths = true
	s := newMotionTestArm(t, f, atRestFrame, cfg)
	tickStatus(t, s.status, func(fr *statusFrame) {
		if f.count(cmdIDServoJ) > 0 {
			fr.JointDegs = final
		}
	})
	return s
}

func TestSmoothPathStreamsServoJThroughEveryWaypointWithinSpeedLimits(t *testing.T) {
	f := newFakeCommandPort(t)
	corner := [6]float64{10, 0, 0, 0, 0, 0}
	final := [6]float64{10, 10, 0, 0, 0, 10}
	s := smoothTestArm(t, f, Config{JointSpeedPercent: 50}, final)

	positions := [][]referenceframe.Input{inputsFromDeg(corner), inputsFromDeg(final)}
	if err := s.MoveThroughJointPositions(context.Background(), positions, nil, nil); err != nil {
		t.Fatalf("MoveThroughJointPositions: %v", err)
	}

	for _, id := range f.commands() {
		if id != cmdIDServoJ {
			t.Fatalf("controller received %v, want only ServoJ", f.commands())
		}
	}
	data, _ := f.servoJs()
	prev := [6]float64{}
	closest := math.Inf(1)
	for _, d := range data {
		// One ServoJ per path point: a gap split in two would send them every 4ms.
		if cmdT := strings.Split(d, ",")[12]; cmdT < "0.0070" || cmdT > "0.0080" {
			t.Fatalf("ServoJ interval %ss, want one 8ms servo step per path point: %s", cmdT, d)
		}
		target := servoJTarget(t, d)
		for i := range target {
			// One ServoJ step at half the rated speed, plus rounding in the ServoJ text.
			limit := s.ratedSpeedDeg[i]*0.5*maxServoInterval.Seconds()*1.01 + 1e-3
			if step := math.Abs(target[i] - prev[i]); step > limit {
				t.Fatalf("joint %d moved %.4f° in one ServoJ, more than %.4f°", i+1, step, limit)
			}
		}
		closest = min(closest, maxAbsDiff(target[:], corner[:]))
		prev = target
	}
	if closest > defaultPathToleranceDeg {
		t.Errorf("path came no closer than %.3f° to the corner waypoint, want within %v°", closest, defaultPathToleranceDeg)
	}
	if d := maxAbsDiff(prev[:], final[:]); d > 1e-3 {
		t.Errorf("last ServoJ was %v, %.4f° from the final waypoint %v", prev, d, final)
	}
}

func TestSmoothPathSendsNothingWhenTheArmIsAlreadyThere(t *testing.T) {
	f := newFakeCommandPort(t)
	s := smoothTestArm(t, f, Config{}, [6]float64{})

	if err := s.MoveThroughJointPositions(context.Background(), [][]referenceframe.Input{zeroJoints(), zeroJoints()}, nil, nil); err != nil {
		t.Fatalf("MoveThroughJointPositions: %v", err)
	}
	if got := f.commands(); len(got) != 0 {
		t.Errorf("controller received %v, want nothing", got)
	}
}

func TestSmoothPathFallsBackToMoveJWhileTheArmIsMoving(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, movingFrame, Config{SmoothJointPaths: true})

	ctx, cancel := context.WithCancel(context.Background())
	errCh := make(chan error, 1)
	go func() {
		errCh <- s.MoveThroughJointPositions(ctx, [][]referenceframe.Input{inputsFromDeg([6]float64{10})}, nil, nil)
	}()
	f.waitFor(t, cmdIDMoveJ)
	cancel()
	if err := waitErr(t, errCh); !errors.Is(err, context.Canceled) {
		t.Errorf("MoveThroughJointPositions returned %v, want context.Canceled", err)
	}
	if n := f.count(cmdIDServoJ); n != 0 {
		t.Errorf("controller received %d ServoJs, want none", n)
	}
}

func TestValidatePathToleranceDeltaDeg(t *testing.T) {
	for _, v := range []float64{0, 0.1, 12} {
		if _, _, err := (&Config{PathToleranceDeltaDeg: v}).Validate("path"); err != nil {
			t.Errorf("path_tolerance_delta_deg=%v: expected no error, got %v", v, err)
		}
	}
	for _, v := range []float64{-0.1, 12.5} {
		if _, _, err := (&Config{PathToleranceDeltaDeg: v}).Validate("path"); err == nil {
			t.Errorf("path_tolerance_delta_deg=%v: expected an error, got nil", v)
		}
	}
}

func pathTestLimits(pct float64) (vel, acc [6]float64) {
	for i, deg := range modelRegistry[ModelFR20].ratedJointSpeedDeg {
		vel[i] = rdkutils.DegToRad(deg * pct)
		acc[i] = vel[i] / pathRampTime.Seconds()
	}
	return vel, acc
}

// Straight-line stretches of two motion plans that trajex v0.101.0 turned into joint positions tens of
// radians off the path (fixed in v0.102.1, RSDK-15000). The exact values matter: the corner between two
// colinear steps only went wrong for some roundings.
func TestTimeOptimalPathStaysOnStraightPlanStretches(t *testing.T) {
	model, err := makeModelFrame("test", ModelFR20, false, nil)
	if err != nil {
		t.Fatal(err)
	}
	s := &fairinoArm{model: model}
	vel, acc := pathTestLimits(0.2)
	for _, waypoints := range [][][]float64{
		{
			{2.885959819089798, -1.8871921066986783, -1.7975904382418915, -4.404915579962054, -1.4419626572558097, -1.7369459043430417},
			{2.88317229027435, -1.8865603342397612, -1.7955212846360145, -4.404688944463138, -1.4398239111567965, -1.7365763327348522},
			{2.880384761458902, -1.8859285617808441, -1.7934521310301372, -4.404462308964222, -1.4376851650577833, -1.736206761126663},
		},
		{
			{2.882274689539927, -1.8779483232762217, -1.7829306781267058, -4.395960716314831, -1.442613690131079, -1.7378787661474016},
			{2.881521057239211, -1.8769253139491404, -1.7811769321242108, -4.395033964340882, -1.4423573575895192, -1.7379201623484146},
			{2.880767424938495, -1.875902304622059, -1.7794231861217158, -4.394107212366931, -1.4421010250479596, -1.7379615585494277},
		},
	} {
		times, configs, err := timeOptimalPath(context.Background(), waypoints, vel, acc, rdkutils.DegToRad(defaultPathToleranceDeg), 125)
		if err != nil {
			t.Fatalf("timeOptimalPath: %v", err)
		}
		points := make([]arm.TrajectoryPoint, len(times))
		for k, sec := range times {
			points[k] = arm.TrajectoryPoint{Time: time.Duration(sec * float64(time.Second)), Positions: configs[6*k : 6*k+6]}
		}
		if err := s.checkPath(points, vel); err != nil {
			t.Error(err)
		}
	}
}

func TestCheckPathRefusesPointsOutsideTheLimitsOrTooFast(t *testing.T) {
	model, err := makeModelFrame("test", ModelFR20, false, nil)
	if err != nil {
		t.Fatal(err)
	}
	s := &fairinoArm{model: model}
	vel, _ := pathTestLimits(0.2)
	at := func(ms int, j1 float64) arm.TrajectoryPoint {
		return arm.TrajectoryPoint{Time: time.Duration(ms) * time.Millisecond, Positions: []float64{j1, 0, 0, 0, 0, 0}}
	}
	step := vel[0] * 0.008
	if err := s.checkPath([]arm.TrajectoryPoint{at(0, 0), at(8, step), at(16, 2*step)}, vel); err != nil {
		t.Errorf("a path at the speed limit was refused: %v", err)
	}
	for name, points := range map[string][]arm.TrajectoryPoint{
		"too fast":       {at(0, 0), at(8, 2*step)},
		"outside limits": {at(0, 0), at(8, -44.68)},
		"NaN":            {at(0, 0), at(8, math.NaN())},
	} {
		if err := s.checkPath(points, vel); err == nil {
			t.Errorf("%s: path was accepted", name)
		}
	}
}
