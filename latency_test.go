package viamfairino

import (
	"context"
	"strings"
	"testing"
	"time"
)

func TestMeasureCommandLatencySendsOnlyGetForwardKin(t *testing.T) {
	f := newFakeCommandPort(t)
	s := newMotionTestArm(t, f, atRestFrame, Config{})

	got, err := s.DoCommand(context.Background(), map[string]interface{}{"command": "measure_command_latency", "count": 25.0})
	if err != nil {
		t.Fatalf("measure_command_latency: %v", err)
	}
	cmds := f.commands()
	if len(cmds) != 25 {
		t.Fatalf("sent %d commands, want 25", len(cmds))
	}
	for i, id := range cmds {
		if id != cmdIDGetForwardKin {
			t.Fatalf("command %d was %d, want only GetForwardKin (%d); got %v", i, id, cmdIDGetForwardKin, cmds)
		}
	}
	for _, data := range f.sent(cmdIDGetForwardKin) {
		if !strings.HasPrefix(data, "GetForwardKin(") {
			t.Fatalf("sent %q, want GetForwardKin", data)
		}
	}
	if got["count"] != 25.0 || got["replies_slower_than_8ms"] != 0.0 {
		t.Errorf("got %v, want 25 replies and none slow", got)
	}
}

func TestMeasureCommandLatencyCountsSlowReplies(t *testing.T) {
	f := newFakeCommandPort(t)
	f.slow = map[int]time.Duration{cmdIDGetForwardKin: 10 * time.Millisecond}
	s := newMotionTestArm(t, f, atRestFrame, Config{})

	got, err := s.measureCommandLatency(context.Background(), 5)
	if err != nil {
		t.Fatalf("measureCommandLatency: %v", err)
	}
	if got["replies_slower_than_8ms"] != 5.0 || got["longest_run_slower_than_8ms"] != 5.0 {
		t.Errorf("got %v, want all 5 replies slow in one run", got)
	}
	if late, _ := got["max_late_ms"].(float64); late < 5 {
		t.Errorf("max_late_ms is %v, want the 10ms replies to have pushed the sends late", late)
	}
}

func TestMeasureCommandLatencyRefusesDuringAMoveOrBadCount(t *testing.T) {
	for _, tc := range []struct {
		name  string
		count float64
		busy  func(*fairinoArm) func()
	}{
		{"joint move running", 10, func(s *fairinoArm) func() { _, done := s.opMgr.New(context.Background()); return done }},
		{"MoveToPosition planning", 10, func(s *fairinoArm) func() { _, done := s.moveToPosOps.New(context.Background()); return done }},
		{"count of 0", 0, nil},
		{"count over the max", maxLatencyCount + 1, nil},
	} {
		t.Run(tc.name, func(t *testing.T) {
			f := newFakeCommandPort(t)
			s := newMotionTestArm(t, f, atRestFrame, Config{})
			if tc.busy != nil {
				defer tc.busy(s)()
			}
			_, err := s.DoCommand(context.Background(), map[string]interface{}{"command": "measure_command_latency", "count": tc.count})
			if err == nil {
				t.Fatal("measure_command_latency succeeded, want an error")
			}
			if cmds := f.commands(); len(cmds) != 0 {
				t.Errorf("sent %v, want nothing", cmds)
			}
		})
	}
}
