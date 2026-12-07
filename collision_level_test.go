package viamfairino

import (
	"context"
	"testing"

	"go.viam.com/rdk/logging"
)

func TestValidateCollisionLevel(t *testing.T) {
	for _, v := range []int{1, 5, 10} {
		if _, _, err := (&Config{CollisionLevel: &v}).Validate("path"); err != nil {
			t.Errorf("collision_level=%d: expected no error, got %v", v, err)
		}
	}
	for _, v := range []int{0, 11} {
		if _, _, err := (&Config{CollisionLevel: &v}).Validate("path"); err == nil {
			t.Errorf("collision_level=%d: expected an error, got nil", v)
		}
	}
}

// The manual's example (Table 5-4-4) is SetAnticollision(1,{5,5,5,5,5,5},1), in percentage mode.
func TestFormatSetAnticollisionUsesLevelModeAndSaves(t *testing.T) {
	if got, want := formatSetAnticollision(3), "SetAnticollision(0,{3,3,3,3,3,3},1)"; got != want {
		t.Errorf("formatSetAnticollision(3) = %q, want %q", got, want)
	}
}

func TestApplyCollisionLevelOnlyWhenSet(t *testing.T) {
	f := newFakeCommandPort(t)
	cmd := newCommandClient("127.0.0.1", f.port(), logging.NewTestLogger(t))
	t.Cleanup(func() { _ = cmd.close() })
	ctx := context.Background()

	if err := applyCollisionLevel(ctx, cmd, nil); err != nil {
		t.Fatal(err)
	}
	if n := f.count(cmdIDSetAnticollision); n != 0 {
		t.Fatalf("sent SetAnticollision %d times with collision_level unset, want 0", n)
	}
	level := 2
	if err := applyCollisionLevel(ctx, cmd, &level); err != nil {
		t.Fatal(err)
	}
	if n := f.count(cmdIDSetAnticollision); n != 1 {
		t.Errorf("sent SetAnticollision %d times with collision_level set, want 1", n)
	}
}
