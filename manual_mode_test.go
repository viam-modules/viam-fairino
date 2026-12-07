package viamfairino

import (
	"context"
	"slices"
	"testing"
	"time"
)

const (
	enterDrag = "DragTeachSwitch(1)"
	exitDrag  = "DragTeachSwitch(0)"
)

func waitForDragSwitches(t *testing.T, f *fakeCommandPort, want ...string) {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for !slices.Equal(f.sent(cmdIDDragTeachSwitch), want) {
		if time.Now().After(deadline) {
			t.Fatalf("drag switches = %q, want %q", f.sent(cmdIDDragTeachSwitch), want)
		}
		time.Sleep(5 * time.Millisecond)
	}
}

func TestSetManualModeTogglesDragTeach(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})
	ctx := context.Background()

	if err := s.SetManualMode(ctx, true, 0, nil); err != nil {
		t.Fatal(err)
	}
	if err := s.SetManualMode(ctx, false, 0, nil); err != nil {
		t.Fatal(err)
	}
	waitForDragSwitches(t, f, enterDrag, exitDrag)
}

func TestManualModeReadsTheControllersMode(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})
	ctx := context.Background()

	if on, err := s.ManualMode(ctx, nil); err != nil || on {
		t.Errorf("ManualMode = %v, %v outside drag mode; want false", on, err)
	}
	s.status.mu.Lock()
	s.status.frame.RobotMode = robotModeDrag
	s.status.mu.Unlock()
	if on, err := s.ManualMode(ctx, nil); err != nil || !on {
		t.Errorf("ManualMode = %v, %v in drag mode; want true", on, err)
	}
}

func TestSetManualModeRefusesWhileMoving(t *testing.T) {
	ctx := context.Background()

	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})
	_, done := s.opMgr.New(ctx)
	if err := s.SetManualMode(ctx, true, 0, nil); err == nil {
		t.Error("SetManualMode(true) succeeded with a move in progress")
	}
	done()

	f = newFakeCommandPort(t)
	s = newMotionTestArm(t, f, movingFrame, Config{})
	if err := s.SetManualMode(ctx, true, 0, nil); err == nil {
		t.Error("SetManualMode(true) succeeded while the controller reports motion")
	}
	if _, err := s.DoCommand(ctx, map[string]interface{}{"command": "enter_drag_mode"}); err == nil {
		t.Error("enter_drag_mode succeeded while the controller reports motion")
	}
	if got := f.sent(cmdIDDragTeachSwitch); len(got) != 0 {
		t.Errorf("drag switches = %q while moving, want none", got)
	}
	if err := s.SetManualMode(ctx, false, 0, nil); err != nil {
		t.Errorf("SetManualMode(false) while moving: %v", err)
	}
}

func TestSetManualModeReentersWhileBeingDragged(t *testing.T) {
	f := newFakeCommandPort(t)
	dragged := movingFrame
	dragged.RobotMode = robotModeDrag
	s := newMotionTestArm(t, f, dragged, Config{})

	if err := s.SetManualMode(context.Background(), true, 0, nil); err != nil {
		t.Fatalf("re-entering manual mode while being dragged: %v", err)
	}
	waitForDragSwitches(t, f, enterDrag)
}

func TestManualModeEndsAfterEnabledFor(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})

	if err := s.SetManualMode(context.Background(), true, 30*time.Millisecond, nil); err != nil {
		t.Fatal(err)
	}
	waitForDragSwitches(t, f, enterDrag, exitDrag)
}

func TestLeavingManualModeCancelsTheTimedExit(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})
	ctx := context.Background()

	if err := s.SetManualMode(ctx, true, 50*time.Millisecond, nil); err != nil {
		t.Fatal(err)
	}
	if err := s.SetManualMode(ctx, false, 0, nil); err != nil {
		t.Fatal(err)
	}
	if err := s.SetManualMode(ctx, true, 0, nil); err != nil {
		t.Fatal(err)
	}
	time.Sleep(150 * time.Millisecond)
	waitForDragSwitches(t, f, enterDrag, exitDrag, enterDrag)
}

func TestClosingEndsATimedManualMode(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})

	if err := s.SetManualMode(context.Background(), true, time.Hour, nil); err != nil {
		t.Fatal(err)
	}
	s.closeManualMode()
	waitForDragSwitches(t, f, enterDrag, exitDrag)

	untimed := newFakeCommandPort(t)
	s = newMotionTestArm(t, untimed, atRestFrame, Config{})
	if err := s.SetManualMode(context.Background(), true, 0, nil); err != nil {
		t.Fatal(err)
	}
	s.closeManualMode()
	time.Sleep(50 * time.Millisecond)
	waitForDragSwitches(t, untimed, enterDrag)
}

func TestPropertiesReportManualMode(t *testing.T) {
	s := newMotionTestArm(t, newFakeCommandPort(t), atRestFrame, Config{})
	props, err := s.Properties(context.Background(), nil)
	if err != nil || !props.SupportManualMode {
		t.Errorf("Properties = %+v, %v; want SupportManualMode", props, err)
	}
}
