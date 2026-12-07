package viamfairino

import (
	"context"
	"errors"
	"fmt"
	"time"
)

// Bounds the exit sent by the enabledFor timer or Close, which have no caller ctx.
const manualExitTimeout = 5 * time.Second

func (s *fairinoArm) SetManualMode(ctx context.Context, manualMode bool, enabledFor time.Duration, extra map[string]interface{}) error {
	if manualMode {
		if err := s.checkCanEnterManualMode(ctx); err != nil {
			return err
		}
	}
	gen, _ := s.cancelManualExit()
	if err := s.cmd.dragTeachSwitch(ctx, manualMode); err != nil {
		return err
	}
	if manualMode && enabledFor > 0 {
		s.scheduleManualExit(gen, enabledFor)
	}
	return nil
}

// ManualMode reads the controller's mode, so drag mode entered from the WebApp counts too.
func (s *fairinoArm) ManualMode(ctx context.Context, extra map[string]interface{}) (bool, error) {
	fr, err := s.latestFrame(ctx)
	if err != nil {
		return false, err
	}
	return fr.RobotMode == robotModeDrag, nil
}

// Entering mid-move would leave the arm compliant while it is still moving. Re-entering
// while already being dragged is allowed, e.g. to restart enabledFor.
func (s *fairinoArm) checkCanEnterManualMode(ctx context.Context) error {
	if s.opMgr.OpRunning() {
		return errors.New("cannot enter manual mode: a move is in progress")
	}
	fr, err := s.latestFrame(ctx)
	if err != nil {
		return fmt.Errorf("cannot enter manual mode: %w", err)
	}
	if fr.RobotMode != robotModeDrag && !fr.MotionDone {
		return errors.New("cannot enter manual mode: the arm is moving")
	}
	return nil
}

// cancelManualExit stops any pending enabledFor exit and reports whether there was one.
// Bumping the generation also stops a timer that has already fired from exiting.
func (s *fairinoArm) cancelManualExit() (gen uint64, pending bool) {
	s.manualMu.Lock()
	defer s.manualMu.Unlock()
	s.manualGen++
	if s.manualExit != nil {
		s.manualExit.Stop()
		s.manualExit = nil
		pending = true
	}
	return s.manualGen, pending
}

func (s *fairinoArm) scheduleManualExit(gen uint64, after time.Duration) {
	s.manualMu.Lock()
	defer s.manualMu.Unlock()
	if gen != s.manualGen {
		return
	}
	s.manualExit = time.AfterFunc(after, func() { s.exitManualModeIfCurrent(gen) })
}

func (s *fairinoArm) exitManualModeIfCurrent(gen uint64) {
	s.manualMu.Lock()
	if gen != s.manualGen {
		s.manualMu.Unlock()
		return
	}
	s.manualExit = nil
	s.manualMu.Unlock()
	ctx, cancel := context.WithTimeout(context.Background(), manualExitTimeout)
	defer cancel()
	if err := s.cmd.dragTeachSwitch(ctx, false); err != nil {
		s.logger.Errorw("failed to leave manual mode after enabled_for elapsed", "err", err)
	}
}

// closeManualMode ends a timed manual mode now, since nothing would end it after Close.
func (s *fairinoArm) closeManualMode() {
	if gen, pending := s.cancelManualExit(); pending {
		s.exitManualModeIfCurrent(gen)
	}
}
