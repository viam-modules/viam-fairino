package viamfairino

import (
	"context"
	"errors"
	"math"
	"runtime"
	"slices"
	"strconv"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
)

// gripperSim drives the status frame toward the last MoveGripper target, one step per 10ms tick.
type gripperSim struct {
	f        *fakeCommandPort
	pos      int
	step     int
	objectAt int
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
		stop := target
		if s.objectAt >= 0 && target < s.objectAt && s.pos >= s.objectAt {
			stop = s.objectAt
		}
		switch {
		case s.pos < stop:
			s.pos = min(s.pos+s.step, stop)
			fr.GripperMotionDone = gripperMotionMoving
		case s.pos > stop:
			s.pos = max(s.pos-s.step, stop)
			fr.GripperMotionDone = gripperMotionMoving
		case stop != target:
			fr.GripperMotionDone = gripperMotionClamped
		}
	}
	fr.GripperPosition = uint8(s.pos)
}

func moveGripperPos(data string) int {
	parts := strings.Split(strings.TrimPrefix(data, "MoveGripper("), ",")
	pos, _ := strconv.Atoi(parts[1])
	return pos
}

func newSimGripper(t *testing.T, start, step, objectAt int) (*fairinoGripper, *fakeCommandPort) {
	t.Helper()
	f := newFakeCommandPort(t)
	g := newTestGripper(t, frameWith(t, gripperMotionStopped, uint8(start)))
	g.cmd = newCommandClient("127.0.0.1", f.port(), g.logger)
	t.Cleanup(func() { _ = g.cmd.close() })
	g.speed, g.force, g.maxTime, g.openPos, g.grabPos = 50, 50, 30000, 100, 0
	sim := &gripperSim{f: f, pos: start, step: step, objectAt: objectAt}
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
		g, f := newSimGripper(t, 50, 10, -1)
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
	g, f := newSimGripper(t, 0, 10, -1)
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

func TestSetPercentOpenBlocksUntilSettled(t *testing.T) {
	g, _ := newSimGripper(t, 0, 4, -1)
	if err := g.SetPercentOpen(context.Background(), 1, nil); err != nil {
		t.Fatal(err)
	}
	got, err := g.PercentOpen(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	if got != 1 {
		t.Errorf("returned at %v open, want 1", got)
	}
}

func TestSetPercentOpenStallOnObjectEndsWithoutError(t *testing.T) {
	g, _ := newSimGripper(t, 100, 10, 40)
	if err := g.SetPercentOpen(context.Background(), 0, nil); err != nil {
		t.Fatal(err)
	}
	st, err := g.IsHoldingSomething(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	if !st.IsHoldingSomething || st.Meta["position"] != uint8(40) {
		t.Errorf("got %+v, want holding at 40", st)
	}
}

func TestStopCancelsSetPercentOpen(t *testing.T) {
	g, f := newSimGripper(t, 0, 1, -1)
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
	g, f := newSimGripper(t, 0, 1, -1)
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
	g, f := newSimGripper(t, 0, 1, -1)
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

func TestDeprecatedMoveDoCommandIsSuperseded(t *testing.T) {
	g, f := newSimGripper(t, 0, 1, -1)
	errCh := make(chan error, 1)
	go func() {
		_, err := g.DoCommand(context.Background(), map[string]any{"command": "move", "position": 100})
		errCh <- err
	}()
	f.waitFor(t, cmdIDMoveGripper)

	if _, err := g.Grab(context.Background(), nil); err != nil {
		t.Fatalf("Grab: %v", err)
	}
	if err := waitErr(t, errCh); !errors.Is(err, context.Canceled) {
		t.Errorf("move returned %v, want context.Canceled", err)
	}
	if got := lastMoveGripperTarget(t, f); got != 0 {
		t.Errorf("last commanded target %d, want 0", got)
	}
}

func TestWaitingGripperMoveLeavesCommandSocketFree(t *testing.T) {
	g, f := newSimGripper(t, 0, 1, -1)
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)

	ctx, cancel := context.WithTimeout(context.Background(), 200*time.Millisecond)
	defer cancel()
	if err := g.cmd.dragTeachSwitch(ctx, false); err != nil {
		t.Errorf("arm command blocked behind the gripper wait: %v", err)
	}
	if err := g.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	_ = waitErr(t, errCh)
}

func lastMoveGripperFrame(t *testing.T, f *fakeCommandPort) string {
	t.Helper()
	f.mu.Lock()
	defer f.mu.Unlock()
	for i := len(f.received) - 1; i >= 0; i-- {
		if f.received[i] == cmdIDMoveGripper {
			return f.data[i]
		}
	}
	t.Fatal("no MoveGripper sent")
	return ""
}

func TestMoveDoCommandSendsSameFrameAsSetPercentOpen(t *testing.T) {
	for _, p := range []float64{0, 0.5, 1} {
		g, f := newSimGripper(t, 25, 10, -1)
		if err := g.SetPercentOpen(context.Background(), p, nil); err != nil {
			t.Fatal(err)
		}
		want := lastMoveGripperFrame(t, f)
		resp, err := g.DoCommand(context.Background(), map[string]any{"command": "move", "position": float64(100 * p)})
		if err != nil {
			t.Fatal(err)
		}
		if got := lastMoveGripperFrame(t, f); got != want {
			t.Errorf("p=%v: move sent %q, SetPercentOpen sent %q", p, got, want)
		}
		if resp["ok"] != true || resp["position"] != int(100*p) || len(resp) != 3 {
			t.Errorf("p=%v: response %v", p, resp)
		}
	}
}

func TestMoveDoCommandWarnsOncePerInstance(t *testing.T) {
	for range 2 {
		g, _ := newSimGripper(t, 0, 10, -1)
		logger, logs := logging.NewObservedTestLogger(t)
		g.logger = logger
		for range 3 {
			if _, err := g.DoCommand(context.Background(), map[string]any{"command": "move", "position": 0}); err != nil {
				t.Fatal(err)
			}
		}
		warnings := logs.FilterMessageSnippet("will be removed").All()
		if len(warnings) != 1 {
			t.Fatalf("got %d deprecation warnings, want 1", len(warnings))
		}
		if !strings.Contains(warnings[0].Message, `"move"`) {
			t.Errorf("warning does not name the key: %q", warnings[0].Message)
		}
	}
}

func waitEntered(t *testing.T, g *fairinoGripper, n uint64) {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for g.moveSeq.Load() < n {
		if time.Now().After(deadline) {
			t.Fatalf("only %d moves entered, want %d", g.moveSeq.Load(), n)
		}
		time.Sleep(time.Millisecond)
	}
}

func TestOlderWaitingMoveDoesNotOverwriteNewer(t *testing.T) {
	g, f := newSimGripper(t, 50, 5, -1)
	hold := make(chan struct{})
	f.mu.Lock()
	f.holdGripper = hold
	f.mu.Unlock()

	errA, errB, errC := make(chan error, 1), make(chan error, 1), make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	waitEntered(t, g, 1)
	go func() { errB <- g.SetPercentOpen(context.Background(), 0, nil) }()
	waitEntered(t, g, 2)
	go func() { errC <- g.SetPercentOpen(context.Background(), 0.3, nil) }()
	waitEntered(t, g, 3)
	close(hold)

	if err := waitErr(t, errA); !errors.Is(err, context.Canceled) {
		t.Errorf("A returned %v, want context.Canceled", err)
	}
	if err := waitErr(t, errB); !errors.Is(err, context.Canceled) {
		t.Errorf("B returned %v, want context.Canceled", err)
	}
	if err := waitErr(t, errC); err != nil {
		t.Errorf("C returned %v", err)
	}
	if got := lastMoveGripperTarget(t, f); got != 30 {
		t.Errorf("last commanded target %d, want C's 30", got)
	}
	for _, data := range func() []string { f.mu.Lock(); defer f.mu.Unlock(); return slices.Clone(f.data) }() {
		if strings.HasPrefix(data, "MoveGripper(") && moveGripperPos(data) == 0 {
			t.Errorf("B's stale target was sent: %q", data)
		}
	}
	waitNotMoving(t, g)
}

func TestConcurrentBurstLastEnteredWins(t *testing.T) {
	g, f := newSimGripper(t, 100, 5, -1)
	hold := make(chan struct{})
	f.mu.Lock()
	f.holdGripper = hold
	f.mu.Unlock()

	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	waitEntered(t, g, 1)

	const n = 50
	errs := make(chan error, n)
	for i := range n {
		go func() { errs <- g.SetPercentOpen(context.Background(), float64(i+1)/100, nil) }()
		waitEntered(t, g, uint64(i+2))
	}
	close(hold)

	_ = waitErr(t, errA)
	for range n {
		if err := waitErr(t, errs); err != nil && !errors.Is(err, context.Canceled) {
			t.Errorf("call returned %v", err)
		}
	}
	if got := lastMoveGripperTarget(t, f); got != n {
		t.Errorf("last commanded target %d, want the last-entered call's %d", got, n)
	}
	waitNotMoving(t, g)
}

func TestMoveDoCommandResponseCarriesDeprecation(t *testing.T) {
	g, _ := newSimGripper(t, 0, 10, -1)
	for i := range 2 {
		resp, err := g.DoCommand(context.Background(), map[string]any{"command": "move", "position": 0})
		if err != nil {
			t.Fatal(err)
		}
		msg, _ := resp["deprecated"].(string)
		if !strings.Contains(msg, "will be removed") || !strings.Contains(msg, `"move"`) {
			t.Errorf("call %d: deprecated = %q", i, msg)
		}
		if resp["ok"] != true || resp["position"] != 0 {
			t.Errorf("call %d: response %v", i, resp)
		}
	}
	for _, command := range []string{"status", "activate", "deactivate", "set_config"} {
		resp, err := g.DoCommand(context.Background(), map[string]any{"command": command})
		if err != nil {
			t.Fatalf("%s: %v", command, err)
		}
		if _, ok := resp["deprecated"]; ok {
			t.Errorf("%s response carries the deprecation", command)
		}
	}
}

func TestCancelledWaiterHoldsSlotUntilPredecessorExits(t *testing.T) {
	g, f := newSimGripper(t, 50, 5, -1)
	hold := make(chan struct{})
	f.mu.Lock()
	f.holdGripper = hold
	f.mu.Unlock()

	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	waitEntered(t, g, 1)

	ctxB, cancelB := context.WithCancel(context.Background())
	errB := make(chan error, 1)
	go func() { errB <- g.SetPercentOpen(ctxB, 0, nil) }()
	waitEntered(t, g, 2)
	cancelB()
	if err := waitErr(t, errB); !errors.Is(err, context.Canceled) {
		t.Fatalf("B returned %v, want context.Canceled", err)
	}
	g.moveMu.Lock()
	held := g.curMove != nil
	g.moveMu.Unlock()
	if !held {
		t.Error("B released the move slot while A was still in flight")
	}

	errC := make(chan error, 1)
	go func() { errC <- g.SetPercentOpen(context.Background(), 0.3, nil) }()
	waitEntered(t, g, 3)
	time.Sleep(50 * time.Millisecond)
	if n := f.count(cmdIDMoveGripper); n != 1 {
		t.Errorf("C sent while A was still in flight; %d MoveGrippers", n)
	}
	close(hold)

	if err := waitErr(t, errA); !errors.Is(err, context.Canceled) {
		t.Errorf("A returned %v, want context.Canceled", err)
	}
	if err := waitErr(t, errC); err != nil {
		t.Errorf("C returned %v", err)
	}
	if got := lastMoveGripperTarget(t, f); got != 30 {
		t.Errorf("last commanded target %d, want C's 30", got)
	}
	waitNotMoving(t, g)
}

func TestCloseWaitsForHeldSlotRelease(t *testing.T) {
	g, f := newSimGripper(t, 50, 5, -1)
	hold := make(chan struct{})
	f.mu.Lock()
	f.holdGripper = hold
	f.mu.Unlock()

	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	waitEntered(t, g, 1)
	ctxB, cancelB := context.WithCancel(context.Background())
	errB := make(chan error, 1)
	go func() { errB <- g.SetPercentOpen(ctxB, 0, nil) }()
	waitEntered(t, g, 2)
	cancelB()
	_ = waitErr(t, errB)

	time.AfterFunc(50*time.Millisecond, func() { close(hold) })
	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	if err := g.Close(ctx); err != nil {
		t.Fatal(err)
	}
	if n := g.movesInFlight.Load(); n != 0 {
		t.Errorf("%d moves still in flight after Close", n)
	}
	_ = waitErr(t, errA)
}

func isMoving(t *testing.T, g *fairinoGripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	if err != nil {
		t.Fatal(err)
	}
	return moving
}

func waitNotMoving(t *testing.T, g *fairinoGripper) {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for isMoving(t, g) {
		if time.Now().After(deadline) {
			t.Fatal("IsMoving stuck true")
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func TestIsMovingAcrossMoveSupersedeAndSettle(t *testing.T) {
	g, f := newSimGripper(t, 0, 2, -1)
	if isMoving(t, g) {
		t.Fatal("IsMoving true before any move")
	}
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	if !isMoving(t, g) {
		t.Error("IsMoving false during a move")
	}

	stopSampling := make(chan struct{})
	sawStill := make(chan bool, 1)
	go func() {
		still := false
		for {
			select {
			case <-stopSampling:
				sawStill <- still
				return
			default:
			}
			if m, _ := g.IsMoving(context.Background()); !m {
				still = true
			}
		}
	}()
	errB := make(chan error, 1)
	go func() { errB <- g.SetPercentOpen(context.Background(), 0.9, nil) }()
	if err := waitErr(t, errCh); !errors.Is(err, context.Canceled) {
		t.Errorf("superseded move returned %v", err)
	}
	for f.count(cmdIDMoveGripper) < 2 {
		time.Sleep(time.Millisecond)
	}
	time.Sleep(50 * time.Millisecond)
	close(stopSampling)
	if <-sawStill {
		t.Error("IsMoving went false while one move superseded another")
	}
	if err := waitErr(t, errB); err != nil {
		t.Fatal(err)
	}
	if isMoving(t, g) {
		t.Error("IsMoving true after the move settled")
	}
}

func TestIsMovingClearsAfterStopAndCancel(t *testing.T) {
	g, f := newSimGripper(t, 0, 5, -1)
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	if err := g.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	_ = waitErr(t, errCh)
	if g.movesInFlight.Load() != 0 {
		t.Error("operation still registered after Stop")
	}
	waitNotMoving(t, g)

	ctx, cancel := context.WithCancel(context.Background())
	go func() { errCh <- g.SetPercentOpen(ctx, 0, nil) }()
	for f.count(cmdIDMoveGripper) < 2 {
		time.Sleep(time.Millisecond)
	}
	cancel()
	_ = waitErr(t, errCh)
	if g.movesInFlight.Load() != 0 {
		t.Error("operation still registered after ctx cancel")
	}
	waitNotMoving(t, g)
}

func TestStreamedSetPercentOpenLatestWins(t *testing.T) {
	g, f := newSimGripper(t, 50, 5, -1)
	before := runtime.NumGoroutine()

	const n = 300
	errs := make([]chan error, n)
	for i := range n {
		errs[i] = make(chan error, 1)
		go func() { errs[i] <- g.SetPercentOpen(context.Background(), float64(i%2), nil) }()
		// Most calls are superseded at the send gate and never sent, so wait for entry, not the send.
		waitEntered(t, g, uint64(i+1))
	}
	for i := range n - 1 {
		if err := waitErr(t, errs[i]); !errors.Is(err, context.Canceled) {
			t.Fatalf("call %d returned %v, want context.Canceled", i, err)
		}
	}
	if err := waitErr(t, errs[n-1]); err != nil {
		t.Fatalf("last call: %v", err)
	}
	if got := lastMoveGripperTarget(t, f); got != 100*((n-1)%2) {
		t.Errorf("last commanded target %d, want %d", got, 100*((n-1)%2))
	}
	if f.count(cmdIDStop) != 0 {
		t.Error("STOP sent during streaming")
	}
	waitNotMoving(t, g)
	time.Sleep(50 * time.Millisecond)
	if after := runtime.NumGoroutine(); after > before+2 {
		t.Errorf("goroutines grew from %d to %d", before, after)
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
	g, f := newSimGripper(t, 50, 1, -1)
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
