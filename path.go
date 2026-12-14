package viamfairino

import (
	"errors"
	"fmt"
	"math"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	rdkutils "go.viam.com/rdk/utils"
)

const (
	// The ramp the dual-arm sanding strokes run without visible jerk (10°/s at 20°/s²).
	pathRampTime = 500 * time.Millisecond
	// A waypoint closer than this to the one before it adds nothing to the path.
	pathDedupDeg = 1e-3
	// A joint's speed jumps at a corner, by at most this fraction of what its acceleration limit allows in
	// a servo step, so the step at the corner accelerates it at most 1+f times the limit.
	cornerStepFraction = 0.5
)

// pathLimits returns each joint's speed (°/s) and acceleration (°/s²) limit for a path move.
// Unset options default to joint_speed_percent of the model's rated speeds, reached in pathRampTime.
func (s *viamFairinoFairino) pathLimits(opts *arm.MoveOptions) (vel, acc [6]float64, err error) {
	pct := float64(orDefaultInt(s.cfg.JointSpeedPercent, defaultJointSpeedPercent)) / 100
	for i := range vel {
		vel[i] = s.ratedJointSpeedDeg[i] * pct
	}
	if opts != nil {
		if opts.MaxTCPSpeedMPerSec != nil {
			return vel, acc, errors.New("a maximum TCP speed is not supported; limit joint speeds instead")
		}
		if err := overrideLimits(&vel, opts.MaxVelRads, opts.MaxVelRadsJoints, "speed"); err != nil {
			return vel, acc, err
		}
	}
	for i := range vel {
		if vel[i] > maxServoJointSpeedDegPerSec {
			return vel, acc, fmt.Errorf("joint %d speed limit %.0f°/s is faster than %.0f°/s", i+1, vel[i], maxServoJointSpeedDegPerSec)
		}
		acc[i] = vel[i] / pathRampTime.Seconds()
	}
	if opts != nil {
		if err := overrideLimits(&acc, opts.MaxAccRads, opts.MaxAccRadsJoints, "acceleration"); err != nil {
			return vel, acc, err
		}
	}
	return vel, acc, nil
}

// overrideLimits replaces limits with perJoint if set, otherwise with all if set. Both are in radians.
func overrideLimits(limits *[6]float64, all float64, perJoint []float64, what string) error {
	if len(perJoint) > 0 {
		if len(perJoint) != len(limits) {
			return fmt.Errorf("got %d per-joint %s limits, arm has %d joints", len(perJoint), what, len(limits))
		}
		for i, v := range perJoint {
			if v <= 0 {
				return fmt.Errorf("joint %d %s limit must be positive, got %v", i+1, what, v)
			}
			limits[i] = rdkutils.RadToDeg(v)
		}
		return nil
	}
	if all > 0 {
		for i := range limits {
			limits[i] = rdkutils.RadToDeg(all)
		}
	}
	return nil
}

// pathSegment is one straight piece of a joint-space path, in degrees. Speeds and accelerations are
// along the path, so a joint moves at speed*|dir[i]|.
type pathSegment struct {
	from, to [6]float64
	dir      [6]float64
	length   float64
	maxSpeed float64
	accel    float64

	entry, cruise, exit  float64
	tAccel, tCruise, dur float64
}

// timePath times a path through waypoints (degrees) that starts and ends at rest, passes through every
// waypoint, and moves in a straight line between them, keeping each joint within vel and acc. It slows
// only where the path bends, enough to turn there within a servo step. Returns nil if the waypoints
// never leave the first.
func timePath(waypoints [][6]float64, vel, acc [6]float64) []arm.TrajectoryPoint {
	segs := pathSegments(waypoints, vel, acc)
	if len(segs) == 0 {
		return nil
	}
	planSpeeds(segs, acc)

	var total float64
	for _, sg := range segs {
		total += sg.dur
	}
	n := int(math.Ceil(total / maxServoInterval.Seconds()))
	points := make([]arm.TrajectoryPoint, 0, n+1)
	k, segStart := 0, 0.0
	for j := 0; j <= n; j++ {
		t := total * float64(j) / float64(n)
		for k < len(segs)-1 && t > segStart+segs[k].dur {
			segStart += segs[k].dur
			k++
		}
		pos := segs[k].at(t - segStart)
		if j == n {
			pos = segs[len(segs)-1].to
		}
		points = append(points, arm.TrajectoryPoint{
			Time:      time.Duration(float64(time.Second) * t),
			Positions: inputsFromDeg(pos),
		})
	}
	return points
}

func pathSegments(waypoints [][6]float64, vel, acc [6]float64) []pathSegment {
	var segs []pathSegment
	from := waypoints[0]
	for _, to := range waypoints[1:] {
		var d [6]float64
		var maxAbs, length float64
		for i := range d {
			d[i] = to[i] - from[i]
			maxAbs = max(maxAbs, math.Abs(d[i]))
			length += d[i] * d[i]
		}
		if maxAbs < pathDedupDeg {
			continue
		}
		sg := pathSegment{from: from, to: to, length: math.Sqrt(length), maxSpeed: math.Inf(1), accel: math.Inf(1)}
		for i := range d {
			sg.dir[i] = d[i] / sg.length
			if c := math.Abs(sg.dir[i]); c > 0 {
				sg.maxSpeed = min(sg.maxSpeed, vel[i]/c)
				sg.accel = min(sg.accel, acc[i]/c)
			}
		}
		segs = append(segs, sg)
		from = to
	}
	return segs
}

// planSpeeds sets each segment's trapezoidal speed profile: the fastest that starts and ends at rest
// and never exceeds a segment's speed or acceleration or a corner's speed (see cornerStepFraction).
func planSpeeds(segs []pathSegment, acc [6]float64) {
	// junction[k] is the speed entering segs[k]; the last is the final stop.
	junction := make([]float64, len(segs)+1)
	for k := 1; k < len(segs); k++ {
		v := min(segs[k-1].maxSpeed, segs[k].maxSpeed)
		for i := range acc {
			if turn := math.Abs(segs[k].dir[i] - segs[k-1].dir[i]); turn > 0 {
				v = min(v, cornerStepFraction*acc[i]*maxServoInterval.Seconds()/turn)
			}
		}
		junction[k] = v
	}
	for k := len(segs) - 1; k >= 0; k-- {
		junction[k] = min(junction[k], math.Sqrt(junction[k+1]*junction[k+1]+2*segs[k].accel*segs[k].length))
	}
	for k := range segs {
		junction[k+1] = min(junction[k+1], math.Sqrt(junction[k]*junction[k]+2*segs[k].accel*segs[k].length))
	}

	for k := range segs {
		sg := &segs[k]
		a, l := sg.accel, sg.length
		sg.entry, sg.exit = junction[k], junction[k+1]
		sg.cruise = min(sg.maxSpeed, math.Sqrt((2*a*l+sg.entry*sg.entry+sg.exit*sg.exit)/2))
		dAccel := (sg.cruise*sg.cruise - sg.entry*sg.entry) / (2 * a)
		dDecel := (sg.cruise*sg.cruise - sg.exit*sg.exit) / (2 * a)
		sg.tAccel = (sg.cruise - sg.entry) / a
		sg.tCruise = max(0, l-dAccel-dDecel) / sg.cruise
		sg.dur = sg.tAccel + sg.tCruise + (sg.cruise-sg.exit)/a
	}
}

// at returns the segment's position t seconds after it starts.
func (sg pathSegment) at(t float64) [6]float64 {
	var d float64
	switch {
	case t < sg.tAccel:
		d = sg.entry*t + sg.accel*t*t/2
	case t < sg.tAccel+sg.tCruise:
		d = (sg.cruise*sg.cruise-sg.entry*sg.entry)/(2*sg.accel) + sg.cruise*(t-sg.tAccel)
	default:
		u := min(t, sg.dur) - sg.tAccel - sg.tCruise
		d = (sg.cruise*sg.cruise-sg.entry*sg.entry)/(2*sg.accel) + sg.cruise*sg.tCruise + sg.cruise*u - sg.accel*u*u/2
	}
	d = min(max(d, 0), sg.length)
	var pos [6]float64
	for i := range pos {
		pos[i] = sg.from[i] + sg.dir[i]*d
	}
	return pos
}

func inputsFromDeg(deg [6]float64) []referenceframe.Input {
	in := make([]referenceframe.Input, len(deg))
	for i, d := range deg {
		in[i] = rdkutils.DegToRad(d)
	}
	return in
}
