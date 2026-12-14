package viamfairino

import (
	"context"
	"math"
	"math/rand"
	"strconv"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	rdkutils "go.viam.com/rdk/utils"
)

func uniform(v float64) [6]float64 {
	return [6]float64{v, v, v, v, v, v}
}

func pointDeg(p arm.TrajectoryPoint) [6]float64 {
	return inputsToDeg(p.Positions)
}

// line returns n+1 waypoints evenly spaced from a to b.
func line(a, b [6]float64, n int) [][6]float64 {
	out := make([][6]float64, 0, n+1)
	for k := 0; k <= n; k++ {
		var p [6]float64
		for i := range p {
			p[i] = a[i] + (b[i]-a[i])*float64(k)/float64(n)
		}
		out = append(out, p)
	}
	return out
}

func closeDeg(a, b [6]float64) bool {
	return jointsCloseDeg(a, b, 1e-9)
}

// distToPath is how far p is from the polyline through waypoints, in degrees.
func distToPath(p [6]float64, waypoints [][6]float64) float64 {
	best := math.Inf(1)
	for k := 1; k < len(waypoints); k++ {
		a, b := waypoints[k-1], waypoints[k]
		var ab, ap float64
		for i := range p {
			ab += (b[i] - a[i]) * (b[i] - a[i])
			ap += (p[i] - a[i]) * (b[i] - a[i])
		}
		u := 0.0
		if ab > 0 {
			u = min(max(ap/ab, 0), 1)
		}
		var d float64
		for i := range p {
			c := a[i] + (b[i]-a[i])*u - p[i]
			d += c * c
		}
		best = min(best, math.Sqrt(d))
	}
	return best
}

// corners returns the waypoints where the path changes direction.
func corners(waypoints [][6]float64) [][6]float64 {
	var out [][6]float64
	for k := 1; k < len(waypoints)-1; k++ {
		a, b, c := waypoints[k-1], waypoints[k], waypoints[k+1]
		if distToPath(b, [][6]float64{a, c}) > 1e-9 {
			out = append(out, b)
		}
	}
	return out
}

func checkTrajectory(t *testing.T, points []arm.TrajectoryPoint, waypoints [][6]float64, vel, acc [6]float64) {
	t.Helper()
	bends := corners(waypoints)
	if len(points) < 2 {
		t.Fatalf("got %d points", len(points))
	}
	if points[0].Time != 0 || !closeDeg(pointDeg(points[0]), waypoints[0]) {
		t.Errorf("starts at %v %v, want 0s %v", points[0].Time, pointDeg(points[0]), waypoints[0])
	}
	if end := waypoints[len(waypoints)-1]; !closeDeg(pointDeg(points[len(points)-1]), end) {
		t.Errorf("ends at %v, want %v", pointDeg(points[len(points)-1]), end)
	}
	var prevVel [6]float64
	for k := 1; k < len(points); k++ {
		dt := points[k].Time - points[k-1].Time
		if dt <= 0 || dt > maxServoInterval {
			t.Fatalf("gap %v before point %d, want (0, %v]", dt, k, maxServoInterval)
		}
		p := pointDeg(points[k])
		if d := distToPath(p, waypoints); d > 1e-6 {
			t.Fatalf("point %d at %v is %g° off the path", k, p, d)
		}
		q := pointDeg(points[k-1])
		accTol := 1.01
		if k > 1 {
			// Samples cut inside a corner, so a corner is near when it's within the two steps' travel.
			reach := distToPath(pointDeg(points[k-2]), [][6]float64{p, p})
			for _, c := range bends {
				if distToPath(c, [][6]float64{q, q}) <= reach+1e-9 {
					accTol *= 1 + cornerStepFraction
				}
			}
		}
		var v [6]float64
		for i := range v {
			v[i] = (p[i] - q[i]) / dt.Seconds()
			if math.Abs(v[i]) > vel[i]*1.001 {
				t.Fatalf("joint %d moves at %.3f°/s before point %d, limit %.3f", i+1, v[i], k, vel[i])
			}
			// The first and last steps start from and stop at rest.
			if a := (v[i] - prevVel[i]) / dt.Seconds(); math.Abs(a) > acc[i]*accTol+1e-6 {
				t.Fatalf("joint %d accelerates at %.3f°/s² at point %d, limit %.3f", i+1, a, k, acc[i])
			}
		}
		prevVel = v
	}
	for i, v := range prevVel {
		if a := v / maxServoInterval.Seconds(); math.Abs(a) > acc[i]*1.01+1e-6 {
			t.Errorf("joint %d is still moving at %.3f°/s at the end", i+1, v)
		}
	}
}

func TestTimePathStaysOnPathWithinLimits(t *testing.T) {
	vel := [6]float64{30, 30, 30, 45, 45, 45}
	acc := [6]float64{60, 60, 60, 90, 90, 90}
	corner := [6]float64{20, -10, 5, 0, 0, 0}
	waypoints := append(line([6]float64{}, corner, 10), line(corner, [6]float64{20, 10, 5, 30, 0, 0}, 10)[1:]...)

	checkTrajectory(t, timePath(waypoints, vel, acc), waypoints, vel, acc)
}

func TestTimePathDoesNotSlowAtCollinearWaypoints(t *testing.T) {
	vel, acc := uniform(30), uniform(60)
	end := [6]float64{40, -20, 10, 0, 0, 0}

	one := timePath([][6]float64{{}, end}, vel, acc)
	many := timePath(line([6]float64{}, end, 200), vel, acc)
	if d := many[len(many)-1].Time - one[len(one)-1].Time; d.Abs() > maxServoInterval {
		t.Errorf("200 collinear waypoints took %v longer than one segment", d)
	}
}

func TestTimePathNearlyStopsAtASharpCorner(t *testing.T) {
	vel, acc := uniform(30), uniform(60)
	corner := [6]float64{20, 0, 0, 0, 0, 0}
	waypoints := [][6]float64{{}, corner, {20, 20, 0, 0, 0, 0}}
	points := timePath(waypoints, vel, acc)
	checkTrajectory(t, points, waypoints, vel, acc)

	slowest := math.Inf(1)
	for k := 1; k < len(points)-1; k++ {
		p, q := pointDeg(points[k]), pointDeg(points[k-1])
		if distToPath(p, [][6]float64{corner, corner}) < 1 {
			var v float64
			for i := range p {
				v = max(v, math.Abs(p[i]-q[i])/(points[k].Time-points[k-1].Time).Seconds())
			}
			slowest = min(slowest, v)
		}
	}
	if slowest > 1 {
		t.Errorf("turned a 90° corner at %.2f°/s, want under 1°/s", slowest)
	}
}

func TestTimePathNothingToDo(t *testing.T) {
	start := [6]float64{1, 2, 3, 4, 5, 6}
	if points := timePath([][6]float64{start, start, {1, 2, 3, 4, 5, 6.0001}}, uniform(30), uniform(60)); points != nil {
		t.Errorf("got %d points for waypoints that never leave the start", len(points))
	}
}

func TestPathLimits(t *testing.T) {
	rad := rdkutils.DegToRad
	tcp := 0.5
	for _, tc := range []struct {
		name     string
		pct      int
		opts     *arm.MoveOptions
		vel, acc [6]float64
		err      string
	}{
		{name: "default percent", vel: [6]float64{24, 24, 24, 36, 36, 36}, acc: [6]float64{48, 48, 48, 72, 72, 72}},
		{name: "configured percent", pct: 10, vel: [6]float64{12, 12, 12, 18, 18, 18}, acc: [6]float64{24, 24, 24, 36, 36, 36}},
		{name: "speed for all joints", opts: &arm.MoveOptions{MaxVelRads: rad(10)}, vel: uniform(10), acc: uniform(20)},
		{
			name: "per-joint over all",
			opts: &arm.MoveOptions{MaxVelRads: rad(10), MaxVelRadsJoints: []float64{rad(1), rad(2), rad(3), rad(4), rad(5), rad(6)}, MaxAccRads: rad(50)},
			vel:  [6]float64{1, 2, 3, 4, 5, 6}, acc: uniform(50),
		},
		{name: "wrong joint count", opts: &arm.MoveOptions{MaxAccRadsJoints: []float64{1, 2}}, err: "got 2 per-joint acceleration limits"},
		{name: "non-positive joint", opts: &arm.MoveOptions{MaxVelRadsJoints: []float64{1, 1, 0, 1, 1, 1}}, err: "joint 3 speed limit must be positive"},
		{name: "too fast", opts: &arm.MoveOptions{MaxVelRads: rad(200)}, err: "faster than 180°/s"},
		{name: "TCP speed", opts: &arm.MoveOptions{MaxTCPSpeedMPerSec: &tcp}, err: "TCP speed"},
	} {
		t.Run(tc.name, func(t *testing.T) {
			s := &viamFairinoFairino{cfg: &Config{JointSpeedPercent: tc.pct}, ratedJointSpeedDeg: modelRegistry[ModelFR20].ratedJointSpeedDeg}
			vel, acc, err := s.pathLimits(tc.opts)
			if tc.err != "" {
				if err == nil || !strings.Contains(err.Error(), tc.err) {
					t.Fatalf("got %v, want an error containing %q", err, tc.err)
				}
				return
			}
			if err != nil {
				t.Fatal(err)
			}
			for i := range vel {
				if math.Abs(vel[i]-tc.vel[i]) > 1e-9 || math.Abs(acc[i]-tc.acc[i]) > 1e-9 {
					t.Fatalf("got speed %v acceleration %v, want %v %v", vel, acc, tc.vel, tc.acc)
				}
			}
		})
	}
}

// followServoJ makes the status feed report each joint at the last ServoJ target.
func followServoJ(t *testing.T, s *viamFairinoFairino, f *fakeCommandPort) {
	t.Helper()
	tickStatus(t, s.status, func(fr *statusFrame) {
		data, _ := f.servoJs()
		if len(data) == 0 {
			return
		}
		fields := strings.Split(strings.TrimPrefix(data[len(data)-1], "ServoJ("), ",")
		for i := range fr.JointDegs {
			fr.JointDegs[i], _ = strconv.ParseFloat(fields[i], 64)
		}
	})
}

func TestMoveThroughJointPositionsStreamsWithoutStopping(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{JointSpeedPercent: 50})
	followServoJ(t, s, f)

	path := line([6]float64{}, [6]float64{3, 0, 0, 0, 0, 0}, 30)[1:]
	positions := make([][]referenceframe.Input, len(path))
	for k, p := range path {
		positions[k] = inputsFromDeg(p)
	}
	if err := s.MoveThroughJointPositions(context.Background(), positions, nil, nil); err != nil {
		t.Fatalf("MoveThroughJointPositions: %v", err)
	}

	if n := f.count(cmdIDMoveJ); n != 0 {
		t.Errorf("sent %d MoveJs, want none", n)
	}
	// 60°/s and 120°/s² cover 3° in 2*sqrt(3/120) s, about 316 ms: 40 ServoJs.
	_, at := f.servoJs()
	if span := at[len(at)-1].Sub(at[0]); len(at) != 40 || span < 280*time.Millisecond || span > 450*time.Millisecond {
		t.Errorf("sent %d ServoJs over %v, want 40 over about 310 ms", len(at), span)
	}
	if f.count(cmdIDStop) != 0 {
		t.Errorf("a clean move sent STOP: %v", f.commands())
	}
}

func TestMoveThroughJointPositionsRejectsWaypointOutsideLimits(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})

	err := s.MoveThroughJointPositions(context.Background(),
		[][]referenceframe.Input{zeroJoints(), degToInputs([]float64{180, 0, 0, 0, 0, 0})}, nil, nil)
	if err == nil || !strings.Contains(err.Error(), "waypoint 2/2") {
		t.Fatalf("got %v, want waypoint 2 rejected", err)
	}
	if cmds := f.commands(); len(cmds) != 0 {
		t.Errorf("sent %v before rejecting the waypoint", cmds)
	}
}

func TestTimePathRandomPaths(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	for n := 0; n < 200; n++ {
		var vel, acc [6]float64
		for i := range vel {
			vel[i] = 5 + rng.Float64()*100
			acc[i] = 10 + rng.Float64()*200
		}
		waypoints := make([][6]float64, 2+rng.Intn(30))
		for k := range waypoints {
			for i := range waypoints[k] {
				waypoints[k][i] = rng.Float64()*120 - 60
			}
		}
		checkTrajectory(t, timePath(waypoints, vel, acc), waypoints, vel, acc)
	}
}

func TestMoveThroughJointPositionsStartsFromRest(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, movingFrame, Config{})
	start := time.Now()
	const coast = 200 * time.Millisecond
	tickStatus(t, s.status, func(fr *statusFrame) {
		fr.JointDegs[0] = min(1, float64(time.Since(start))/float64(coast))
		fr.MotionDone = time.Since(start) > coast
	})

	errCh := make(chan error, 1)
	go func() {
		errCh <- s.MoveThroughJointPositions(context.Background(), [][]referenceframe.Input{degToInputs([]float64{1, 1, 0, 0, 0, 0})}, nil, nil)
	}()
	f.waitFor(t, cmdIDServoJ)
	data, at := f.servoJs()
	if at[0].Sub(start) < coast {
		t.Errorf("first ServoJ went out %v after the move began, before the arm came to rest at %v", at[0].Sub(start), coast)
	}
	if !strings.HasPrefix(data[0], "ServoJ(1.0000,") {
		t.Errorf("first ServoJ %q does not start from where the arm came to rest", data[0])
	}
	if err := s.Stop(context.Background(), nil); err != nil {
		t.Fatalf("Stop: %v", err)
	}
	_ = waitErr(t, errCh)
}
