package viamfairino

import (
	"context"
	"errors"
	"math"
	"strconv"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
)

// gripperSim drives the status frame toward the last MoveGripper target, one step per 10ms tick.
type gripperSim struct {
	f    *fakeCommandPort
	pos  int
	step int
}

func (s *gripperSim) lastTarget() (int, bool) {
	s.f.mu.Lock()
	defer s.f.mu.Unlock()
	for i := len(s.f.received) - 1; i >= 0; i-- {
		if s.f.received[i] == cmdIDMoveGripper {
			return moveGripperPos(s.f.data[i]), true
		}
	}
	return 0, false
}

func (s *gripperSim) update(fr *statusFrame) {
	fr.ReceivedAt = time.Now()
	fr.GripperMotionDone = gripperMotionStopped
	if target, ok := s.lastTarget(); ok {
		switch {
		case s.pos < target:
			s.pos = min(s.pos+s.step, target)
			fr.GripperMotionDone = gripperMotionMoving
		case s.pos > target:
			s.pos = max(s.pos-s.step, target)
			fr.GripperMotionDone = gripperMotionMoving
		}
	}
	fr.GripperPosition = uint8(s.pos)
}

func moveGripperPos(data string) int {
	parts := strings.Split(strings.TrimPrefix(data, "MoveGripper("), ",")
	pos, _ := strconv.Atoi(parts[1])
	return pos
}

func newSimGripper(t *testing.T, start, step int) (*fairinoGripper, *fakeCommandPort) {
	t.Helper()
	f := newFakeCommandPort(t)
	g := newTestGripper(t, frameWith(t, gripperMotionStopped, uint8(start)))
	g.cmd = newCommandClient("127.0.0.1", f.port(), g.logger)
	t.Cleanup(func() { _ = g.cmd.close() })
	g.speed, g.force, g.maxTime, g.openPos, g.grabPos = 50, 50, 30000, 100, 0
	sim := &gripperSim{f: f, pos: start, step: step}
	tickStatus(t, g.status, sim.update)
	return g, f
}

func lastMoveGripperTarget(t *testing.T, f *fakeCommandPort) int {
	t.Helper()
	target, ok := (&gripperSim{f: f}).lastTarget()
	if !ok {
		t.Fatalf("no MoveGripper sent; got %v", f.commands())
	}
	return target
}

func TestSetPercentOpenMapping(t *testing.T) {
	for _, tc := range []struct {
		open, grab int
		percent    float64
		want       int
	}{
		{100, 0, 0, 0},
		{100, 0, 0.5, 50},
		{100, 0, 1, 100},
		{90, 10, 0, 10},
		{90, 10, 0.25, 30},
		{90, 10, 1, 90},
	} {
		g, f := newSimGripper(t, 50, 10)
		g.openPos, g.grabPos = tc.open, tc.grab
		if err := g.SetPercentOpen(context.Background(), tc.percent, nil); err != nil {
			t.Fatalf("%+v: %v", tc, err)
		}
		if got := lastMoveGripperTarget(t, f); got != tc.want {
			t.Errorf("%+v: commanded %d, want %d", tc, got, tc.want)
		}
	}
}

func TestPercentOpenReadback(t *testing.T) {
	for _, tc := range []struct {
		open, grab int
		position   uint8
		want       float64
	}{
		{100, 0, 0, 0},
		{100, 0, 50, 0.5},
		{100, 0, 100, 1},
		{90, 10, 5, 0},
		{90, 10, 50, 0.5},
		{90, 10, 95, 1},
	} {
		g := newTestGripper(t, frameWith(t, gripperMotionStopped, tc.position))
		g.openPos, g.grabPos = tc.open, tc.grab
		got, err := g.PercentOpen(context.Background(), nil)
		if err != nil {
			t.Fatal(err)
		}
		if math.Abs(got-tc.want) > 1e-9 {
			t.Errorf("%+v: got %v", tc, got)
		}
	}
}

func TestSetPercentOpenRejectsOutOfRange(t *testing.T) {
	g, f := newSimGripper(t, 0, 10)
	for _, v := range []float64{math.NaN(), -0.01, 1.01} {
		if err := g.SetPercentOpen(context.Background(), v, nil); err == nil {
			t.Errorf("%v: expected an error", v)
		}
	}
	if cmds := f.commands(); len(cmds) != 0 {
		t.Errorf("sent %v for out-of-range targets", cmds)
	}
}

func TestGripperProperties(t *testing.T) {
	g := newTestGripper(t, frameWith(t, gripperMotionStopped, 0))
	props, err := g.Properties(context.Background(), nil)
	if err != nil || !props.PercentOpenSupported {
		t.Errorf("got %+v, %v; want PercentOpenSupported", props, err)
	}
}

func TestGripperConfigRejectsEqualOpenAndGrab(t *testing.T) {
	fifty := 50
	if _, _, err := (&GripperConfig{OpenPosition: &fifty, GrabPosition: &fifty}).Validate("g"); err == nil {
		t.Error("expected an error when open_position equals grab_position")
	}
}

func TestStopCancelsSetPercentOpen(t *testing.T) {
	g, f := newSimGripper(t, 0, 1)
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)

	start := time.Now()
	if err := g.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	if err := waitErr(t, errCh); !errors.Is(err, context.Canceled) {
		t.Errorf("got %v, want context.Canceled", err)
	}
	if d := time.Since(start); d > 200*time.Millisecond {
		t.Errorf("Stop took %v to end the wait", d)
	}
}

func TestContextCancelsSetPercentOpen(t *testing.T) {
	g, f := newSimGripper(t, 0, 1)
	ctx, cancel := context.WithCancel(context.Background())
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(ctx, 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	cancel()
	if err := waitErr(t, errCh); !errors.Is(err, context.Canceled) {
		t.Errorf("got %v, want context.Canceled", err)
	}
}

func TestNewMoveSupersedesWaitingMove(t *testing.T) {
	g, f := newSimGripper(t, 0, 1)
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)

	if err := g.SetPercentOpen(context.Background(), 0.03, nil); err != nil {
		t.Fatalf("superseding move: %v", err)
	}
	if err := waitErr(t, errCh); !errors.Is(err, context.Canceled) {
		t.Errorf("superseded move returned %v, want context.Canceled", err)
	}
	if got := lastMoveGripperTarget(t, f); got != 3 {
		t.Errorf("last commanded target %d, want 3", got)
	}
	if n := f.count(cmdIDMoveGripper); n != 2 {
		t.Errorf("sent %d MoveGrippers, want 2; got %v", n, f.commands())
	}
	if n := f.count(cmdIDStop); n != 0 {
		t.Errorf("sent STOP while superseding; got %v", f.commands())
	}
}

func isMoving(t *testing.T, g *fairinoGripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	if err != nil {
		t.Fatal(err)
	}
	return moving
}

func TestIsMovingDuringAndAfterMove(t *testing.T) {
	g, f := newSimGripper(t, 0, 5)
	if isMoving(t, g) {
		t.Fatal("IsMoving true before any move")
	}
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	if !isMoving(t, g) {
		t.Error("IsMoving false during a move")
	}
	if err := waitErr(t, errCh); err != nil {
		t.Fatal(err)
	}
	if isMoving(t, g) {
		t.Error("IsMoving true after the move settled")
	}
}

func lastMoveGripperFrame(t *testing.T, f *fakeCommandPort) string {
	t.Helper()
	sent := f.sent(cmdIDMoveGripper)
	if len(sent) == 0 {
		t.Fatal("no MoveGripper sent")
	}
	return sent[len(sent)-1]
}

// The deprecated move sends the same frame as SetPercentOpen, warns once per instance and
// marks every response as deprecated.
func TestDeprecatedMoveDoCommand(t *testing.T) {
	for range 2 {
		g, f := newSimGripper(t, 25, 10)
		logger, logs := logging.NewObservedTestLogger(t)
		g.logger = logger
		for _, p := range []float64{0, 0.5, 1} {
			if err := g.SetPercentOpen(context.Background(), p, nil); err != nil {
				t.Fatal(err)
			}
			want := lastMoveGripperFrame(t, f)
			resp, err := g.DoCommand(context.Background(), map[string]any{"command": "move", "position": 100 * p})
			if err != nil {
				t.Fatal(err)
			}
			if got := lastMoveGripperFrame(t, f); got != want {
				t.Errorf("p=%v: move sent %q, SetPercentOpen sent %q", p, got, want)
			}
			if resp["ok"] != true || resp["position"] != int(100*p) || resp["deprecated"] != moveDeprecation {
				t.Errorf("p=%v: response %v", p, resp)
			}
		}
		warnings := logs.FilterMessageSnippet("will be removed").All()
		if len(warnings) != 1 || !strings.Contains(warnings[0].Message, `"move"`) {
			t.Fatalf("got deprecation warnings %v, want one naming \"move\"", warnings)
		}
		resp, err := g.DoCommand(context.Background(), map[string]any{"command": "status"})
		if err != nil {
			t.Fatal(err)
		}
		if _, ok := resp["deprecated"]; ok {
			t.Error("status response carries the deprecation")
		}
	}
}

var _ resource.Resource = (*fairinoGripper)(nil)

type gripperReading struct {
	motionDone, position uint8
}

func setGripperFrame(t *testing.T, g *fairinoGripper, r gripperReading) {
	t.Helper()
	fr := frameWith(t, r.motionDone, r.position)
	fr.ReceivedAt = time.Now()
	g.status.mu.Lock()
	g.status.frame = fr
	g.status.mu.Unlock()
}

func newPlaceholderTestGripper(t *testing.T, first gripperReading) *fairinoGripper {
	t.Helper()
	g := newTestGripper(t, frameWith(t, first.motionDone, first.position))
	g.maxTime, g.openPos, g.grabPos = 30000, 100, 0
	return g
}

func percentOpen(t *testing.T, g *fairinoGripper) float64 {
	t.Helper()
	got, err := g.PercentOpen(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	return got
}

// Sequences recorded on a real controller; the first reading is the one at send time.
func TestPercentOpenIgnoresMoveStartPlaceholder(t *testing.T) {
	const m, s, c = gripperMotionMoving, gripperMotionStopped, gripperMotionClamped
	for _, tc := range []struct {
		name     string
		target   int
		readings []gripperReading
		want     []float64
	}{
		{
			"1 to 100",
			100,
			[]gripperReading{{c, 1}, {m, 0}, {s, 0}, {s, 100}},
			[]float64{0.01, 0.01, 0.01, 1},
		},
		{
			"100 to 50",
			50,
			[]gripperReading{{s, 100}, {m, 0}, {m, 93}, {m, 61}, {s, 61}, {s, 50}},
			[]float64{1, 1, 0.93, 0.61, 0.61, 0.5},
		},
		{
			"1 to 100 slow",
			100,
			[]gripperReading{{c, 1}, {m, 0}, {m, 3}, {m, 20}, {m, 50}, {m, 93}, {s, 93}, {s, 100}},
			[]float64{0.01, 0.01, 0.03, 0.2, 0.5, 0.93, 0.93, 1},
		},
		{
			"50 to 0",
			0,
			[]gripperReading{{s, 50}, {m, 0}, {m, 43}, {m, 11}, {m, 1}, {c, 1}},
			[]float64{0.5, 0.5, 0.43, 0.11, 0.01, 0.01},
		},
	} {
		t.Run(tc.name, func(t *testing.T) {
			g := newPlaceholderTestGripper(t, tc.readings[0])
			g.recordPreMove(time.Now(), tc.target)
			for i, r := range tc.readings {
				setGripperFrame(t, g, r)
				if got := percentOpen(t, g); math.Abs(got-tc.want[i]) > 1e-9 {
					t.Errorf("reading %d %+v: got %v, want %v", i, r, got, tc.want[i])
				}
			}
		})
	}
}

func TestPercentOpenPlaceholderWithoutFreshRecordIsRaw(t *testing.T) {
	for _, r := range []gripperReading{{gripperMotionMoving, 0}, {gripperMotionStopped, 0}} {
		g := newPlaceholderTestGripper(t, r)
		if got := percentOpen(t, g); got != 0 {
			t.Errorf("%+v no record: got %v, want 0", r, got)
		}

		g.preMove = preMovePosition{pos: 80, target: 100, sentAt: time.Now().Add(-time.Hour), ok: true}
		if got := percentOpen(t, g); got != 0 {
			t.Errorf("%+v stale record: got %v, want 0", r, got)
		}
	}

	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionMoving, 0})
	g.preMove = preMovePosition{pos: 80, target: 100, sentAt: time.Now().Add(-time.Hour), ok: true}
	g.recordPreMove(time.Now(), 100)
	if got := percentOpen(t, g); got != 0 {
		t.Errorf("stale record refreshed by a placeholder send: got %v, want 0", got)
	}
}

func TestPercentOpenStoppedAtZeroWithTargetZeroIsReal(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 50})
	g.recordPreMove(time.Now(), 0)
	setGripperFrame(t, g, gripperReading{gripperMotionStopped, 0})
	if got := percentOpen(t, g); got != 0 {
		t.Errorf("got %v, want 0", got)
	}
}

func TestPercentOpenSupersedeDuringPlaceholderKeepsPreMove(t *testing.T) {
	for _, r := range []gripperReading{{gripperMotionMoving, 0}, {gripperMotionStopped, 0}} {
		g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 100})
		g.recordPreMove(time.Now().Add(-500*time.Millisecond), 50)
		setGripperFrame(t, g, r)
		sentAt := time.Now()
		g.recordPreMove(sentAt, 30)
		if want := (preMovePosition{pos: 100, target: 30, sentAt: sentAt, ok: true}); g.preMove != want {
			t.Errorf("%+v: recorded %+v, want %+v", r, g.preMove, want)
		}
		if got := percentOpen(t, g); got != 1 {
			t.Errorf("%+v: got %v, want 1", r, got)
		}
	}
}

func TestPercentOpenGenuineArrivalAtZero(t *testing.T) {
	for _, r := range []gripperReading{
		{gripperMotionStopped, 0},
		{gripperMotionStopped, 1},
		{gripperMotionClamped, 0},
		{gripperMotionClamped, 1},
	} {
		g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 50})
		g.recordPreMove(time.Now(), 0)
		setGripperFrame(t, g, r)
		if got, want := percentOpen(t, g), float64(r.position)/100; got != want {
			t.Errorf("%+v: got %v, want %v", r, got, want)
		}
	}
}

// The wait polls every motionPollInterval; these timings leave several polls of margin.
func startWait(t *testing.T, g *fairinoGripper, target int) (time.Time, chan error) {
	t.Helper()
	sentAt := time.Now()
	g.recordPreMove(sentAt, target)
	errCh := make(chan error, 1)
	go func() { errCh <- g.waitForGripperMove(context.Background(), target, sentAt) }()
	time.Sleep(5 * time.Millisecond)
	setGripperFrame(t, g, gripperReading{gripperMotionMoving, 0})
	time.Sleep(50 * time.Millisecond)
	return sentAt, errCh
}

func assertWaiting(t *testing.T, errCh chan error, what string) {
	t.Helper()
	select {
	case err := <-errCh:
		t.Fatalf("returned (%v) %s", err, what)
	default:
	}
}

func TestWaitForGripperMoveWaitsForPositionAfterStoppedFlag(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 100})
	_, errCh := startWait(t, g, 50)
	setGripperFrame(t, g, gripperReading{gripperMotionStopped, 61})
	time.Sleep(150 * time.Millisecond)
	assertWaiting(t, errCh, "on the stale stopped frame")
	setGripperFrame(t, g, gripperReading{gripperMotionStopped, 50})
	if err := waitErr(t, errCh); err != nil {
		t.Fatal(err)
	}
	if g.preMove.ok {
		t.Errorf("record not cleared after the wait: %+v", g.preMove)
	}
}

func TestWaitForGripperMoveSettleBound(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 100})
	_, errCh := startWait(t, g, 50)
	setGripperFrame(t, g, gripperReading{gripperMotionStopped, 61})
	ended := time.Now()
	if err := waitErr(t, errCh); err != nil {
		t.Fatal(err)
	}
	if d := time.Since(ended); d < gripperSettleTimeout || d > gripperSettleTimeout+300*time.Millisecond {
		t.Errorf("returned %v after motion ended, want about %v", d, gripperSettleTimeout)
	}
}

func TestWaitForGripperMoveClampedShortOfTargetReturnsImmediately(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 100})
	_, errCh := startWait(t, g, 0)
	setGripperFrame(t, g, gripperReading{gripperMotionClamped, 40})
	select {
	case err := <-errCh:
		if err != nil {
			t.Fatal(err)
		}
	case <-time.After(150 * time.Millisecond):
		t.Fatal("did not return on a clamped frame")
	}
}

func TestWaitForGripperMoveKeepsSupersedingRecord(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionStopped, 100})
	_, errCh := startWait(t, g, 50)
	newer := time.Now()
	g.recordPreMove(newer, 30)
	setGripperFrame(t, g, gripperReading{gripperMotionStopped, 50})
	if err := waitErr(t, errCh); err != nil {
		t.Fatal(err)
	}
	g.preMoveMu.Lock()
	defer g.preMoveMu.Unlock()
	if !g.preMove.ok || !g.preMove.sentAt.Equal(newer) || g.preMove.pos != 100 {
		t.Errorf("superseding record lost: %+v", g.preMove)
	}
}

func TestMoveGripperRecordsThenClearsPreMovePosition(t *testing.T) {
	g, f := newSimGripper(t, 50, 1)
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	g.preMoveMu.Lock()
	rec := g.preMove
	g.preMoveMu.Unlock()
	if !rec.ok || rec.pos != 50 || rec.target != 100 {
		t.Errorf("recorded %+v, want pre-move 50 target 100", rec)
	}
	if err := waitErr(t, errCh); err != nil {
		t.Fatal(err)
	}
	g.preMoveMu.Lock()
	defer g.preMoveMu.Unlock()
	if g.preMove.ok {
		t.Errorf("record %+v not cleared after the move settled", g.preMove)
	}
}
