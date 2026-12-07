package viamfairino

import (
	"context"
	"slices"
	"testing"
)

func TestApplyEStopRecovery(t *testing.T) {
	on, off := true, false
	for _, tc := range []struct {
		name    string
		setting *bool
		want    []int
	}{
		{"unset", nil, []int{cmdIDSetEmergencyStopParam, cmdIDSetEStopAutoEnable}},
		{"true", &on, []int{cmdIDSetEmergencyStopParam, cmdIDSetEStopAutoEnable}},
		{"false", &off, nil},
	} {
		t.Run(tc.name, func(t *testing.T) {
			f := newFakeCommandPort(t)
			s := newMotionTestArm(t, f, atRestFrame, Config{EStopAutoRecovery: tc.setting})
			if err := s.applyEStopRecovery(context.Background()); err != nil {
				t.Fatal(err)
			}
			if got := f.commands(); !slices.Equal(got, tc.want) {
				t.Fatalf("sent %v, want %v", got, tc.want)
			}
			if tc.want == nil {
				return
			}
			if got, want := f.sent(cmdIDSetEmergencyStopParam), []string{"SetEmergencyStopParam(2,200,10)"}; !slices.Equal(got, want) {
				t.Errorf("sent %q, want %q", got, want)
			}
			if got, want := f.sent(cmdIDSetEStopAutoEnable), []string{"SetEStopAutoEnable(1)"}; !slices.Equal(got, want) {
				t.Errorf("sent %q, want %q", got, want)
			}
		})
	}
}

func TestApplyEStopRecoveryStopsOnControllerError(t *testing.T) {
	f := newFakeCommandPort(t)
	f.errcode = map[int]int{cmdIDSetEmergencyStopParam: 14}
	s := newMotionTestArm(t, f, atRestFrame, Config{})
	if err := s.applyEStopRecovery(context.Background()); !isControllerErrcode(err, 14) {
		t.Errorf("got %v, want controller errcode 14", err)
	}
	if n := f.count(cmdIDSetEStopAutoEnable); n != 0 {
		t.Errorf("sent SetEStopAutoEnable %d times after SetEmergencyStopParam failed, want 0", n)
	}
}

func TestApplyEStopRecoverySkipsUnlessKnownNotEStopped(t *testing.T) {
	for _, tc := range []struct {
		name  string
		frame statusFrame
		have  bool
	}{
		{"e-stopped", statusFrame{EmergencyStop: true}, true},
		{"no status frame", atRestFrame, false},
	} {
		t.Run(tc.name, func(t *testing.T) {
			f := newFakeCommandPort(t)
			s := newMotionTestArm(t, f, tc.frame, Config{})
			s.status.mu.Lock()
			s.status.have = tc.have
			s.status.mu.Unlock()
			if err := s.applyEStopRecovery(context.Background()); err == nil {
				t.Error("expected an error, got nil")
			}
			if got := f.commands(); len(got) != 0 {
				t.Errorf("sent %v, want nothing", got)
			}
		})
	}
}
