package viamfairino

import (
	"context"
	"errors"
	"sync"
	"testing"
	"time"
)

func TestGripperControllerFree(t *testing.T) {
	const bound = 10 * time.Second
	send := time.Now()
	frame := func(md uint8, after time.Duration) statusFrame {
		return statusFrame{GripperValid: true, GripperMotionDone: md, ReceivedAt: send.Add(after)}
	}
	for _, tc := range []struct {
		name     string
		fr       statusFrame
		frameOK  bool
		lastSend time.Time
		now      time.Time
		want     bool
	}{
		{"no previous send", frame(gripperMotionMoving, 0), true, time.Time{}, send, true},
		{"no valid frame", statusFrame{}, false, send, send.Add(time.Millisecond), true},
		{"frame at the send", frame(gripperMotionStopped, 0), true, send, send.Add(time.Second), false},
		{"frame before the send", frame(gripperMotionStopped, -time.Second), true, send, send.Add(time.Second), false},
		{"frame before the send, bound passed", frame(gripperMotionStopped, -time.Second), true, send, send.Add(bound), true},
		{"moving", frame(gripperMotionMoving, time.Second), true, send, send.Add(time.Second), false},
		{"moving, bound passed", frame(gripperMotionMoving, bound), true, send, send.Add(bound), true},
		{"stale stopped", frame(gripperMotionStopped, 100*time.Millisecond), true, send, send.Add(100 * time.Millisecond), false},
		{"stopped after settle", frame(gripperMotionStopped, gripperSendSettle), true, send, send.Add(gripperSendSettle), true},
		{"stale clamped", frame(gripperMotionClamped, 100*time.Millisecond), true, send, send.Add(100 * time.Millisecond), false},
		{"clamped after settle", frame(gripperMotionClamped, 400*time.Millisecond), true, send, send.Add(400 * time.Millisecond), true},
		{"dropped after settle", frame(gripperMotionDropped, 350*time.Millisecond), true, send, send.Add(350 * time.Millisecond), true},
	} {
		if got := gripperControllerFree(tc.fr, tc.frameOK, tc.lastSend, tc.now, bound); got != tc.want {
			t.Errorf("%s: got %v, want %v", tc.name, got, tc.want)
		}
	}
}

// sendWatch flags a MoveGripper that reached the sim while its last frame reported moving.
type sendWatch struct {
	mu          sync.Mutex
	sends       int
	prevMD      uint8
	havePrev    bool
	whileMoving int
}

func newWatchedSimGripper(t *testing.T, start, step int) (*fairinoGripper, *fakeCommandPort, *sendWatch) {
	t.Helper()
	f := newFakeCommandPort(t)
	g := newTestGripper(t, frameWith(t, gripperMotionStopped, uint8(start)))
	g.cmd = newCommandClient("127.0.0.1", f.port(), g.logger)
	t.Cleanup(func() { _ = g.cmd.close() })
	g.speed, g.force, g.maxTime, g.openPos, g.grabPos = 50, 50, 30000, 100, 0
	sim := &gripperSim{f: f, pos: start, step: step}
	w := &sendWatch{}
	tickStatus(t, g.status, func(fr *statusFrame) {
		n := f.count(cmdIDMoveGripper)
		w.mu.Lock()
		defer w.mu.Unlock()
		if n > w.sends && w.havePrev && w.prevMD == gripperMotionMoving {
			w.whileMoving++
		}
		w.sends = n
		sim.update(fr)
		w.prevMD, w.havePrev = fr.GripperMotionDone, true
	})
	return g, f, w
}

func sentTargets(f *fakeCommandPort) []int {
	var out []int
	for _, data := range f.sent(cmdIDMoveGripper) {
		out = append(out, moveGripperPos(data))
	}
	return out
}

func TestSendGateCollapsesBurstToNewestTarget(t *testing.T) {
	g, f, w := newWatchedSimGripper(t, 50, 1)
	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)

	// Each call cancels the one before it, which is parked at the gate behind A's move. The next
	// call starts only once this one holds the operation, or opMgr could let the older one win.
	const n = 20
	prev := errA
	for i := range n {
		errCh := make(chan error, 1)
		go func() { errCh <- g.SetPercentOpen(context.Background(), float64(i+1)/100, nil) }()
		if err := waitErr(t, prev); !errors.Is(err, context.Canceled) {
			t.Errorf("call superseded by call %d returned %v, want context.Canceled", i, err)
		}
		waitOpRunning(t, g)
		prev = errCh
	}
	if err := waitErr(t, prev); err != nil {
		t.Fatalf("last call: %v", err)
	}
	if got := sentTargets(f); len(got) != 2 || got[0] != 100 || got[1] != n {
		t.Errorf("sent targets %v, want [100 %d]", got, n)
	}
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.whileMoving != 0 {
		t.Errorf("%d MoveGrippers sent while the controller reported moving", w.whileMoving)
	}
}

// A call superseding another holds no operation between the older call's exit and its own start.
func waitOpRunning(t *testing.T, g *fairinoGripper) {
	t.Helper()
	for deadline := time.Now().Add(5 * time.Second); !g.opMgr.OpRunning(); time.Sleep(time.Millisecond) {
		if time.Now().After(deadline) {
			t.Fatal("no gripper operation started")
		}
	}
}

// parkAtGate leaves call B waiting at the gate behind A's 1 s move, which is still in flight.
func parkAtGate(t *testing.T, ctxB context.Context) (*fairinoGripper, *fakeCommandPort, chan error) {
	t.Helper()
	g, f := newSimGripper(t, 0, 1)
	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	errB := make(chan error, 1)
	go func() { errB <- g.SetPercentOpen(ctxB, 0.5, nil) }()
	if err := waitErr(t, errA); !errors.Is(err, context.Canceled) {
		t.Fatalf("A returned %v, want context.Canceled", err)
	}
	time.Sleep(60 * time.Millisecond)
	assertWaiting(t, errB, "while A's move was in flight")
	if n := f.count(cmdIDMoveGripper); n != 1 {
		t.Fatalf("B sent while A's move was in flight; %d MoveGrippers", n)
	}
	return g, f, errB
}

func assertPromptCancel(t *testing.T, errB chan error, start time.Time, f *fakeCommandPort) {
	t.Helper()
	if err := waitErr(t, errB); !errors.Is(err, context.Canceled) {
		t.Errorf("parked call returned %v, want context.Canceled", err)
	}
	if d := time.Since(start); d > 200*time.Millisecond {
		t.Errorf("parked call took %v to return", d)
	}
	if got := sentTargets(f); len(got) != 1 || got[0] != 100 {
		t.Errorf("sent targets %v, want only A's [100]", got)
	}
}

func TestSendGateParkedCallSuperseded(t *testing.T) {
	g, f, errB := parkAtGate(t, context.Background())
	errC := make(chan error, 1)
	start := time.Now()
	go func() { errC <- g.SetPercentOpen(context.Background(), 0.3, nil) }()
	assertPromptCancel(t, errB, start, f)
	waitOpRunning(t, g)
	if err := g.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	if err := waitErr(t, errC); !errors.Is(err, context.Canceled) {
		t.Errorf("C returned %v, want context.Canceled", err)
	}
}

func TestSendGateParkedCallStopped(t *testing.T) {
	g, f, errB := parkAtGate(t, context.Background())
	start := time.Now()
	if err := g.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	assertPromptCancel(t, errB, start, f)
}

func TestSendGateParkedCallContextCancelled(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	_, f, errB := parkAtGate(t, ctx)
	start := time.Now()
	cancel()
	assertPromptCancel(t, errB, start, f)
}

func TestSendGateParkedCallClosed(t *testing.T) {
	g, f, errB := parkAtGate(t, context.Background())
	start := time.Now()
	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	if err := g.Close(ctx); err != nil {
		t.Fatal(err)
	}
	if d := time.Since(start); d > 200*time.Millisecond {
		t.Errorf("Close took %v with a call parked at the gate", d)
	}
	assertPromptCancel(t, errB, start, f)
}

func TestSendGateNoDelayWithoutPriorSend(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionMoving, 50})
	start := time.Now()
	if err := g.waitControllerFree(context.Background()); err != nil {
		t.Fatal(err)
	}
	if d := time.Since(start); d >= motionPollInterval {
		t.Errorf("gate took %v with no prior send", d)
	}

	g2, f := newSimGripper(t, 50, 5)
	start = time.Now()
	errCh := make(chan error, 1)
	go func() { errCh <- g2.SetPercentOpen(context.Background(), 1, nil) }()
	f.waitFor(t, cmdIDMoveGripper)
	f.mu.Lock()
	sentAt := f.at[0]
	f.mu.Unlock()
	if d := sentAt.Sub(start); d >= motionPollInterval {
		t.Errorf("first MoveGripper reached the controller %v after the call", d)
	}
	if err := waitErr(t, errCh); err != nil {
		t.Fatal(err)
	}
}

func TestSendGateHardBound(t *testing.T) {
	g := newPlaceholderTestGripper(t, gripperReading{gripperMotionMoving, 50})
	g.maxTime = 100
	bound := time.Duration(g.maxTime)*time.Millisecond + moveAckMargin
	const left = 200 * time.Millisecond
	g.noteSend(time.Now().Add(-bound + left))
	tickStatus(t, g.status, func(fr *statusFrame) {
		fr.ReceivedAt = time.Now()
		fr.GripperMotionDone = gripperMotionMoving
	})
	start := time.Now()
	if err := g.waitControllerFree(context.Background()); err != nil {
		t.Fatal(err)
	}
	if d := time.Since(start); d < left-motionPollInterval || d > left+300*time.Millisecond {
		t.Errorf("gate released after %v, want about %v", d, left)
	}
}
