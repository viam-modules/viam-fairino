package viamfairino

import (
	"context"
	"errors"
	"fmt"
	"math"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	rdkutils "go.viam.com/rdk/utils"
)

const (
	// How long each joint takes to reach its speed limit.
	pathRampTime = 500 * time.Millisecond
	// A path passes each waypoint as closely as a MoveJ is held to reaching it.
	defaultPathToleranceDeg = jointToleranceDeg
	// The UR driver's bound on the same setting.
	maxPathToleranceDeg = 12.0
	// Waypoints closer than this are merged, as in the UR driver.
	pathDedupRad = 1e-3
	// Room over a joint's speed limit for trajex's rounding before a path is refused.
	pathSpeedMargin = 1.1
)

// smoothPath times a path from where the arm is through positions, keeping each joint within
// joint_speed_percent of its rated speed, with one point per ServoJ. It returns no points if the arm is
// already at every waypoint.
func (s *fairinoArm) smoothPath(ctx context.Context, positions [][]referenceframe.Input) ([]arm.TrajectoryPoint, error) {
	fr, err := s.latestFrame(ctx)
	if err != nil {
		return nil, fmt.Errorf("reading current joints: %w", err)
	}
	// The path starts from this reading, so an arm still moving would be pulled back to it.
	if !fr.MotionDone {
		return nil, errors.New("the arm is still moving")
	}
	waypoints := [][]float64{inputsFromDeg(fr.JointDegs)}
	for i, p := range positions {
		if len(p) != 6 {
			return nil, fmt.Errorf("waypoint %d/%d has %d joint positions, arm has 6", i+1, len(positions), len(p))
		}
		if maxAbsDiff(p, waypoints[len(waypoints)-1]) > pathDedupRad {
			waypoints = append(waypoints, p)
		}
	}
	if len(waypoints) < 2 {
		return nil, nil
	}

	pct := float64(orDefaultInt(s.cfg.JointSpeedPercent, defaultJointSpeedPercent)) / 100
	var vel, acc [6]float64
	for i := range vel {
		vel[i] = rdkutils.DegToRad(s.ratedSpeedDeg[i] * pct)
		acc[i] = vel[i] / pathRampTime.Seconds()
	}
	tolDeg := s.cfg.PathToleranceDeltaDeg
	if tolDeg == 0 {
		tolDeg = defaultPathToleranceDeg
	}
	sampleHz := float64(time.Second / maxServoInterval)
	times, configs, err := timeOptimalPath(ctx, waypoints, vel, acc, rdkutils.DegToRad(tolDeg), sampleHz)
	if err != nil {
		return nil, err
	}
	if len(times) < 2 || len(configs) != 6*len(times) || times[0] != 0 {
		return nil, fmt.Errorf("trajex returned %d sample times and %d joint values", len(times), len(configs))
	}

	points := make([]arm.TrajectoryPoint, 0, len(times))
	for k, sec := range times {
		t := time.Duration(math.Round(sec * float64(time.Second)))
		if k > 0 {
			prev := points[len(points)-1].Time
			if t <= prev {
				continue
			}
			// The stream would split a longer gap into several ServoJs, sending them faster than the controller has kept up with.
			if t-prev > maxServoInterval {
				return nil, fmt.Errorf("trajex spaced samples %v apart, more than one ServoJ", t-prev)
			}
		}
		points = append(points, arm.TrajectoryPoint{Time: t, Positions: configs[6*k : 6*k+6]})
	}
	// The stream checks each point only as it goes, so a bad one would stop the arm partway along.
	if err := s.checkPath(points, vel); err != nil {
		return nil, err
	}
	s.logger.CInfow(ctx, "following a smooth path", "waypoints", len(positions), "duration", points[len(points)-1].Time.String())
	return points, nil
}

func (s *fairinoArm) checkPath(points []arm.TrajectoryPoint, vel [6]float64) error {
	limits := s.model.DoF()
	for k, p := range points {
		for i, v := range p.Positions {
			if math.IsNaN(v) || v < limits[i].Min || v > limits[i].Max {
				return fmt.Errorf("trajex put joint %d at %v rad at %v, outside its limits", i+1, v, p.Time)
			}
			if k == 0 {
				continue
			}
			prev := points[k-1]
			speed := math.Abs(v-prev.Positions[i]) / (p.Time - prev.Time).Seconds()
			if speed > vel[i]*pathSpeedMargin {
				return fmt.Errorf("trajex moved joint %d at %.1f°/s at %v, over its %.1f°/s limit",
					i+1, rdkutils.RadToDeg(speed), p.Time, rdkutils.RadToDeg(vel[i]))
			}
		}
	}
	return nil
}

func (s *fairinoArm) followPath(ctx context.Context, points []arm.TrajectoryPoint) error {
	if len(points) == 0 {
		return nil
	}
	batches := make(chan []arm.TrajectoryPoint, 1)
	batches <- points
	close(batches)
	return s.MoveThroughJointPositionsStreamed(ctx, batches, make(chan arm.Response, 1), nil)
}

func inputsFromDeg(deg [6]float64) []referenceframe.Input {
	in := make([]referenceframe.Input, len(deg))
	for i, d := range deg {
		in[i] = rdkutils.DegToRad(d)
	}
	return in
}

func maxAbsDiff(a, b []float64) float64 {
	var m float64
	for i := range a {
		m = max(m, math.Abs(a[i]-b[i]))
	}
	return m
}
