// Gripper state comes from the status feed (8083, Table 2-2); the command port (8080) has no gripper readback.
package viamfairino

import (
	"context"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/utils"
)

var Gripper = resource.NewModel("viam-soleng", "viam-fairino", "gripper")

func init() {
	resource.RegisterComponent(gripper.API, Gripper,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newFairinoGripper,
		},
	)
}

type GripperConfig struct {
	Host string `json:"host,omitempty"`

	// Codes from the controller WebApp's gripper dropdown; only applied when Configure is true.
	Company         int `json:"company,omitempty"`
	Device          int `json:"device,omitempty"`
	SoftwareVersion int `json:"software_version,omitempty"`
	Bus             int `json:"bus,omitempty"`

	Configure bool `json:"configure,omitempty"`

	Activate *bool `json:"activate,omitempty"`

	// Activation homing takes seconds; moving before it finishes fails with errcode 73.
	ActivateWaitMs int `json:"activate_wait_ms,omitempty"`

	SpeedPercent int `json:"speed_percent,omitempty"`
	ForcePercent int `json:"force_percent,omitempty"`

	MaxTimeMs int `json:"max_time_ms,omitempty"`

	OpenPosition *int `json:"open_position,omitempty"`
	GrabPosition *int `json:"grab_position,omitempty"`

	StrokeMM float64 `json:"stroke_mm,omitempty"`
}

func (cfg *GripperConfig) Validate(path string) ([]string, []string, error) {
	for name, v := range map[string]int{"speed_percent": cfg.SpeedPercent, "force_percent": cfg.ForcePercent} {
		if v < 0 || v > 100 {
			return nil, nil, fmt.Errorf("%s: %s must be between 0 and 100, got %d", path, name, v)
		}
	}
	for name, p := range map[string]*int{"open_position": cfg.OpenPosition, "grab_position": cfg.GrabPosition} {
		if p != nil && (*p < 0 || *p > 100) {
			return nil, nil, fmt.Errorf("%s: %s must be between 0 and 100, got %d", path, name, *p)
		}
	}
	if ptrOr(cfg.OpenPosition, 100) == ptrOr(cfg.GrabPosition, 0) {
		return nil, nil, fmt.Errorf("%s: open_position and grab_position must differ", path)
	}
	return nil, nil, nil
}

// One gripper per machine; 1 is the index the vendor SDK examples use.
const gripperIndex = 1

// "Gripper movement error": MoveGripper returns it when the gripper isn't activated/ready.
const errcodeGripperMove = 73

const moveAckMargin = 5 * time.Second

// A move to the current position or onto an already touched part never reports moving.
const gripperStartGrace = time.Second

const gripperTargetTolerance = 2

const gripperSettleTimeout = 500 * time.Millisecond

// After a send the feed keeps the old stopped frame for up to ~100 ms before the move starts.
const gripperSendSettle = 300 * time.Millisecond

type fairinoGripper struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	host   string
	cmd    *commandClient
	status *statusClient

	model    referenceframe.Model
	strokeMM float64

	speedForceMu sync.Mutex
	speed        int
	force        int
	maxTime      int
	openPos      int
	grabPos      int
	activateWait time.Duration

	actMu sync.Mutex

	deprecatedOnce sync.Once

	// Counted from entry so IsMoving has no false gap during a supersede.
	movesInFlight atomic.Int32
	// Taken at entry so an older waiting call can never preempt or send after a newer one.
	moveSeq atomic.Uint64
	moveMu  sync.Mutex
	curMove *gripperMove

	preMoveMu sync.Mutex
	preMove   preMovePosition

	// Last MoveGripper sent by this instance; zero if none.
	lastSendMu sync.Mutex
	lastSend   time.Time
}

type preMovePosition struct {
	pos    int
	target int
	sentAt time.Time
	ok     bool
}

type gripperMove struct {
	cancel context.CancelFunc
	done   chan struct{}
}

func newFairinoGripper(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	conf, err := resource.NativeConfig[*GripperConfig](rawConf)
	if err != nil {
		return nil, err
	}
	return NewFairinoGripper(ctx, rawConf.ResourceName(), conf, logger)
}

// Exported for cmd/fairino-test, which drives a gripper without resource registration.
func NewFairinoGripper(ctx context.Context, name resource.Name, conf *GripperConfig, logger logging.Logger) (gripper.Gripper, error) {
	host := conf.Host
	if host == "" {
		host = defaultHost
	}
	strokeMM := gripperStrokeMM
	if conf.StrokeMM > 0 {
		strokeMM = conf.StrokeMM
	}
	model, err := makeGripperModel(name.ShortName(), strokeMM)
	if err != nil {
		return nil, err
	}
	g := &fairinoGripper{
		name:   name,
		logger: logger,
		host:   host,
		// Shared with the arm: 8080 accepts very few connections and 8083 only one client.
		cmd:          acquireCommandClient(host, commandPort, logger),
		status:       acquireStatusClient(ctx, host, statusPort, logger),
		model:        model,
		strokeMM:     strokeMM,
		speed:        valueOr(conf.SpeedPercent, 50),
		force:        valueOr(conf.ForcePercent, 50),
		maxTime:      valueOr(conf.MaxTimeMs, 30000),
		openPos:      ptrOr(conf.OpenPosition, 100),
		grabPos:      ptrOr(conf.GrabPosition, 0),
		activateWait: time.Duration(valueOr(conf.ActivateWaitMs, 3000)) * time.Millisecond,
	}

	if conf.Configure {
		if err := g.cmd.setGripperConfig(ctx, conf.Company, conf.Device, conf.SoftwareVersion, conf.Bus); err != nil {
			releaseStatusClient(host, statusPort)
			releaseCommandClient(host, commandPort)
			return nil, fmt.Errorf("SetGripperConfig(company=%d device=%d): %w", conf.Company, conf.Device, err)
		}
		logger.CInfow(ctx, "configured gripper", "company", conf.Company, "device", conf.Device,
			"software_version", conf.SoftwareVersion, "bus", conf.Bus)
	}

	if conf.Activate == nil || *conf.Activate {
		if err := g.activate(ctx, false); err != nil {
			// Don't fail construction, so the gripper can still be configured via DoCommand.
			logger.CWarnw(ctx, "gripper activation (ActGripper) failed; is a gripper configured on the controller?",
				"index", gripperIndex, "err", err)
		}
	}

	return g, nil
}

// A reset (ActGripper 0) before activating recovers a gripper that dropped out or faulted.
func (g *fairinoGripper) activate(ctx context.Context, reset bool) error {
	g.actMu.Lock()
	defer g.actMu.Unlock()

	if reset {
		if err := g.cmd.actGripper(ctx, gripperIndex, 0); err != nil {
			return fmt.Errorf("ActGripper reset: %w", err)
		}
		if !utils.SelectContextOrWait(ctx, g.activateWait) {
			return ctx.Err()
		}
	}
	if err := g.cmd.actGripper(ctx, gripperIndex, 1); err != nil {
		return fmt.Errorf("ActGripper activate: %w", err)
	}
	if !utils.SelectContextOrWait(ctx, g.activateWait) {
		return ctx.Err()
	}
	return nil
}

func (g *fairinoGripper) moveGripper(ctx context.Context, pos int) error {
	err := g.moveGripperOnce(ctx, pos)
	if !isControllerErrcode(err, errcodeGripperMove) {
		return err
	}
	g.logger.CWarnw(ctx, "MoveGripper failed with gripper-movement error (73); re-activating gripper and retrying", "pos", pos)
	if aerr := g.activate(ctx, true); aerr != nil {
		g.logger.CWarnw(ctx, "gripper re-activation failed", "err", aerr)
	}
	err = g.moveGripperOnce(ctx, pos)
	if isControllerErrcode(err, errcodeGripperMove) {
		return fmt.Errorf("gripper move failed (controller errcode 73, gripper movement error): confirm a "+
			"gripper is configured and its peripheral protocol is enabled on the controller (WebApp/teach "+
			"pendant), and that it is powered and communicating: %w", err)
	}
	return err
}

func (g *fairinoGripper) moveGripperOnce(ctx context.Context, pos int) error {
	g.speedForceMu.Lock()
	speed, force := g.speed, g.force
	g.speedForceMu.Unlock()
	err := g.waitControllerFree(ctx)
	if err != nil {
		return err
	}
	sentAt := time.Now()
	g.noteSend(sentAt)
	g.recordPreMove(sentAt, pos)
	if err := g.cmd.moveGripper(ctx, moveGripperParams{
		Index:   gripperIndex,
		Pos:     pos,
		Vel:     speed,
		Force:   force,
		MaxTime: g.maxTime,
		Block:   1, // non-blocking: frees the shared socket and lets a newer move supersede this one
		Type:    0, // parallel two-finger, not rotary
	}); err != nil {
		return err
	}
	return g.waitForGripperMove(ctx, pos, sentAt)
}

// Kept on a send error: the controller may still have accepted the move.
func (g *fairinoGripper) noteSend(at time.Time) {
	g.lastSendMu.Lock()
	g.lastSend = at
	g.lastSendMu.Unlock()
}

// The controller queues a MoveGripper sent while one is in flight, and holds its ack (and the
// command connection shared with the arm) until the earlier move ends. Waiting here instead
// keeps the call cancellable, so a superseded call is never sent and a stream collapses to
// the newest target.
func (g *fairinoGripper) waitControllerFree(ctx context.Context) error {
	g.lastSendMu.Lock()
	lastSend := g.lastSend
	g.lastSendMu.Unlock()
	bound := time.Duration(g.maxTime)*time.Millisecond + moveAckMargin
	for {
		if err := ctx.Err(); err != nil {
			return err
		}
		fr, ok, _ := g.status.latest()
		if gripperControllerFree(fr, ok && fr.GripperValid, lastSend, time.Now(), bound) {
			return nil
		}
		if !utils.SelectContextOrWait(ctx, motionPollInterval) {
			return ctx.Err()
		}
	}
}

// Moving covers start-up and travel: the controller queues rather than retargets, so the
// in-flight move must end. A stopped frame within gripperSendSettle of the send is stale.
func gripperControllerFree(fr statusFrame, frameOK bool, lastSend, now time.Time, bound time.Duration) bool {
	switch {
	case lastSend.IsZero() || !frameOK:
		return true
	case now.Sub(lastSend) >= bound:
		return true
	case !fr.ReceivedAt.After(lastSend):
		return false
	case fr.GripperMotionDone == gripperMotionMoving:
		return false
	default:
		return fr.ReceivedAt.Sub(lastSend) >= gripperSendSettle
	}
}

// A move sent during another's placeholder phase keeps the earlier move's pre-move position.
func (g *fairinoGripper) recordPreMove(sentAt time.Time, target int) {
	fr, ok, _ := g.status.latest()
	g.preMoveMu.Lock()
	defer g.preMoveMu.Unlock()
	switch {
	case ok && fr.GripperValid && !g.isPlaceholderLocked(fr) &&
		!(fr.GripperMotionDone == gripperMotionMoving && fr.GripperPosition == 0):
		g.preMove = preMovePosition{pos: int(fr.GripperPosition), target: target, sentAt: sentAt, ok: true}
	case g.preMoveFresh():
		g.preMove.target, g.preMove.sentAt = target, sentAt
	}
}

func (g *fairinoGripper) clearPreMove(sentAt time.Time) {
	g.preMoveMu.Lock()
	defer g.preMoveMu.Unlock()
	if g.preMove.ok && g.preMove.sentAt.Equal(sentAt) {
		g.preMove = preMovePosition{}
	}
}

// The controller reports position 0 with motion "moving" for about a second at the start of
// each move, whatever the fingers' real position; this substitutes the position before the move.
// A move not sent by this module (e.g. from the pendant) has no record and passes through raw.
func (g *fairinoGripper) fingerPosition(fr statusFrame) int {
	g.preMoveMu.Lock()
	defer g.preMoveMu.Unlock()
	if g.isPlaceholderLocked(fr) {
		return g.preMove.pos
	}
	return int(fr.GripperPosition)
}

// The stopped flag arrives about one frame before the final position, so a stopped frame can
// still carry the move-start 0. Clamped and dropped frames carry the real position.
// Callers hold preMoveMu.
func (g *fairinoGripper) isPlaceholderLocked(fr statusFrame) bool {
	if fr.GripperPosition != 0 || !g.preMoveFresh() {
		return false
	}
	switch fr.GripperMotionDone {
	case gripperMotionMoving:
		return true
	case gripperMotionStopped:
		return g.preMove.target > gripperTargetTolerance
	default:
		return false
	}
}

// Callers hold preMoveMu. Same bound as waitForGripperMove.
func (g *fairinoGripper) preMoveFresh() bool {
	return g.preMove.ok && time.Since(g.preMove.sentAt) <= time.Duration(g.maxTime)*time.Millisecond+moveAckMargin
}

// A stall on an object reports clamped, which ends the wait like reaching the target.
// The stopped flag arrives about one frame before the final position, so a stopped frame
// short of the target waits up to gripperSettleTimeout for the position to catch up.
func (g *fairinoGripper) waitForGripperMove(ctx context.Context, pos int, sentAt time.Time) error {
	deadline := sentAt.Add(time.Duration(g.maxTime)*time.Millisecond + moveAckMargin)
	started := false
	var endedAt time.Time
	for {
		if fr, ok, _ := g.status.latest(); ok && fr.GripperValid && fr.ReceivedAt.After(sentAt) {
			atTarget := absInt(int(fr.GripperPosition)-pos) <= gripperTargetTolerance
			switch {
			case fr.GripperMotionDone == gripperMotionMoving:
				started = true
			case started:
				if fr.GripperMotionDone == gripperMotionClamped || fr.GripperMotionDone == gripperMotionDropped || atTarget {
					g.clearPreMove(sentAt)
					return nil
				}
				if endedAt.IsZero() {
					endedAt = time.Now()
				} else if time.Since(endedAt) >= gripperSettleTimeout {
					g.clearPreMove(sentAt)
					return nil
				}
			case atTarget || time.Since(sentAt) >= gripperStartGrace:
				g.clearPreMove(sentAt)
				return nil
			}
		}
		if time.Now().After(deadline) {
			g.clearPreMove(sentAt)
			return fmt.Errorf("gripper move to %d did not finish within %v", pos, deadline.Sub(sentAt))
		}
		if !utils.SelectContextOrWait(ctx, motionPollInterval) {
			return ctx.Err()
		}
	}
}

func (g *fairinoGripper) Open(ctx context.Context, extra map[string]any) error {
	ctx, done, err := g.startMove(ctx)
	if err != nil {
		return err
	}
	defer done()
	return g.moveGripper(ctx, g.openPos)
}

func (g *fairinoGripper) Grab(ctx context.Context, extra map[string]any) (bool, error) {
	ctx, done, err := g.startMove(ctx)
	if err != nil {
		return false, err
	}
	defer done()
	if err := g.moveGripper(ctx, g.grabPos); err != nil {
		return false, err
	}
	status, err := g.IsHoldingSomething(ctx, extra)
	if err != nil {
		return false, err
	}
	return status.IsHoldingSomething, nil
}

// SetPercentOpen moves the fingers linearly between grab_position (0.0) and open_position (1.0)
// and blocks until they stop, including on an object. Stop or a newer move cancels the wait.
func (g *fairinoGripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]any) error {
	if math.IsNaN(percentOpen) || percentOpen < 0 || percentOpen > 1 {
		return fmt.Errorf("percent open must be between 0.0 and 1.0, got %v", percentOpen)
	}
	return g.moveTo(ctx, g.grabPos+int(math.Round(percentOpen*float64(g.openPos-g.grabPos))))
}

func (g *fairinoGripper) moveTo(ctx context.Context, pos int) error {
	ctx, done, err := g.startMove(ctx)
	if err != nil {
		return err
	}
	defer done()
	return g.moveGripper(ctx, pos)
}

// PercentOpen reads the live finger position from the status feed on SetPercentOpen's scale.
func (g *fairinoGripper) PercentOpen(ctx context.Context, extra map[string]any) (float64, error) {
	fr, err := g.gripperFrame(ctx)
	if err != nil {
		return 0, err
	}
	p := float64(g.fingerPosition(fr)-g.grabPos) / float64(g.openPos-g.grabPos)
	return math.Max(0, math.Min(1, p)), nil
}

// Properties reports percent-open support.
func (g *fairinoGripper) Properties(ctx context.Context, extra map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

func (g *fairinoGripper) IsHoldingSomething(ctx context.Context, extra map[string]any) (gripper.HoldingStatus, error) {
	fr, err := g.gripperFrame(ctx)
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	return gripper.HoldingStatus{
		IsHoldingSomething: fr.GripperMotionDone == gripperMotionClamped,
		Meta: map[string]any{
			"motion_done": fr.GripperMotionDone,
			"dropped":     fr.GripperMotionDone == gripperMotionDropped,
			"fault":       fr.GripperFault,
			"active":      fr.GripperActive,
			"position":    fr.GripperPosition,
		},
	}, nil
}

func (g *fairinoGripper) gripperFrame(ctx context.Context) (statusFrame, error) {
	fr, ok, _ := g.status.latest()
	if !ok {
		var err error
		fr, err = g.status.waitForFrame(ctx)
		if err != nil {
			return statusFrame{}, err
		}
	}
	if !fr.GripperValid {
		return statusFrame{}, fmt.Errorf("status frame is %d bytes, too short to contain the gripper fields (need %d) — "+
			"the controller firmware may predate them", len(fr.RawPayload), minGripperPayloadLen)
	}
	return fr, nil
}

func (g *fairinoGripper) startMove(ctx context.Context) (context.Context, func(), error) {
	g.movesInFlight.Add(1)
	seq := g.moveSeq.Add(1)
	g.moveMu.Lock()
	if g.moveSeq.Load() != seq {
		g.moveMu.Unlock()
		g.movesInFlight.Add(-1)
		return nil, nil, context.Canceled
	}
	prev := g.curMove
	ctx, cancel := context.WithCancel(ctx)
	op := &gripperMove{cancel: cancel, done: make(chan struct{})}
	g.curMove = op
	g.moveMu.Unlock()

	finish := func() {
		cancel()
		g.moveMu.Lock()
		if g.curMove == op {
			g.curMove = nil
		}
		g.moveMu.Unlock()
		close(op.done)
		g.movesInFlight.Add(-1)
	}
	if prev != nil {
		prev.cancel()
		select {
		case <-prev.done:
		case <-ctx.Done():
			// Hold the slot until prev exits so a newer call still waits behind it.
			go func() {
				<-prev.done
				finish()
			}()
			return nil, nil, ctx.Err()
		}
	}
	return ctx, finish, nil
}

func (g *fairinoGripper) IsMoving(ctx context.Context) (bool, error) {
	if g.movesInFlight.Load() > 0 {
		return true, nil
	}
	fr, ok, _ := g.status.latest()
	return ok && fr.GripperValid && fr.GripperMotionDone == gripperMotionMoving, nil
}

// The controller has no gripper stop command; this cancels the in-flight call, not the motion.
func (g *fairinoGripper) Stop(ctx context.Context, extra map[string]any) error {
	g.moveSeq.Add(1)
	g.moveMu.Lock()
	op := g.curMove
	g.moveMu.Unlock()
	if op == nil {
		return nil
	}
	op.cancel()
	select {
	case <-op.done:
		return nil
	case <-ctx.Done():
		return ctx.Err()
	}
}

func (g *fairinoGripper) Geometries(ctx context.Context, extra map[string]any) ([]spatialmath.Geometry, error) {
	inputs, err := g.CurrentInputs(ctx)
	if err != nil {
		inputs = positionToInputs(100, g.strokeMM)
	}
	gif, err := g.model.Geometries(inputs)
	if err != nil {
		return nil, err
	}
	return gif.Geometries(), nil
}

func (g *fairinoGripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.model, nil
}

func (g *fairinoGripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	fr, err := g.gripperFrame(ctx)
	if err != nil {
		return nil, err
	}
	return positionToInputs(float64(fr.GripperPosition), g.strokeMM), nil
}

func (g *fairinoGripper) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	ctx, done, err := g.startMove(ctx)
	if err != nil {
		return err
	}
	defer done()
	for _, in := range inputs {
		if err := g.moveGripper(ctx, int(inputsToPercent(in, g.strokeMM))); err != nil {
			return err
		}
	}
	return nil
}

func (g *fairinoGripper) Name() resource.Name { return g.name }

func (g *fairinoGripper) Status(ctx context.Context) (map[string]any, error) {
	fr, err := g.gripperFrame(ctx)
	if err != nil {
		return map[string]any{"error": err.Error()}, nil
	}
	return map[string]any{
		"position":     fr.GripperPosition,
		"motion_done":  fr.GripperMotionDone,
		"holding":      fr.GripperMotionDone == gripperMotionClamped,
		"dropped":      fr.GripperMotionDone == gripperMotionDropped,
		"active":       fr.GripperActive,
		"fault":        fr.GripperFault,
		"fault_id":     fr.GripperFaultID,
		"speed":        fr.GripperSpeed,
		"current":      fr.GripperCurrent,
		"temperature":  fr.GripperTemp,
		"voltage":      fr.GripperVoltage,
		"frame_age_ms": time.Since(fr.ReceivedAt).Milliseconds(),
	}, nil
}

func (g *fairinoGripper) Close(ctx context.Context) error {
	_ = g.Stop(ctx, nil)
	for g.movesInFlight.Load() > 0 && utils.SelectContextOrWait(ctx, motionPollInterval) {
	}
	releaseStatusClient(g.host, statusPort)
	releaseCommandClient(g.host, commandPort)
	return nil
}

// DoCommand runs the gripper's bring-up and diagnostic commands.
// The "move" command is deprecated and will be removed in a future release; use SetPercentOpen and PercentOpen instead.
func (g *fairinoGripper) DoCommand(ctx context.Context, cmd map[string]any) (map[string]any, error) {
	command, _ := cmd["command"].(string)
	switch command {
	case "gripper_config":
		conf, err := g.cmd.getGripperConfig(ctx)
		if err != nil {
			return nil, err
		}
		return map[string]any{
			"company": conf.Company, "device": conf.Device,
			"software_version": conf.SoftwareVersion,
		}, nil
	case "status":
		return g.Status(ctx)
	case "activate":
		// Reset too, so a manual activate clears an errcode-73 gripper.
		if err := g.activate(ctx, true); err != nil {
			return nil, err
		}
		return map[string]any{"ok": true}, nil
	case "deactivate":
		if err := g.cmd.actGripper(ctx, gripperIndex, 0); err != nil {
			return nil, err
		}
		return map[string]any{"ok": true}, nil
	case "diag":
		out := map[string]any{}
		if conf, err := g.cmd.getGripperConfig(ctx); err != nil {
			out["GetGripperConfig"] = "ERR: " + err.Error()
		} else {
			out["GetGripperConfig"] = fmt.Sprintf("company=%d device=%d software_version=%d",
				conf.Company, conf.Device, conf.SoftwareVersion)
		}
		if mainCode, subCode, err := g.cmd.getRobotErrorCode(ctx); err != nil {
			out["GetRobotErrorCode"] = "ERR: " + err.Error()
		} else {
			out["GetRobotErrorCode"] = fmt.Sprintf("main=%d (%s) sub=%d", mainCode, cmdErrorString(mainCode), subCode)
		}
		if st, err := g.Status(ctx); err == nil {
			out["status"] = st
		}
		return out, nil
	case "set_config":
		if err := g.cmd.setGripperConfig(ctx,
			intFromCmd(cmd, "company"), intFromCmd(cmd, "device"),
			intFromCmd(cmd, "software_version"), intFromCmd(cmd, "bus")); err != nil {
			return nil, err
		}
		return map[string]any{"ok": true}, nil
	case "move":
		g.deprecatedOnce.Do(func() { g.logger.CWarn(ctx, moveDeprecation) })
		pos := intFromCmd(cmd, "position")
		g.speedForceMu.Lock()
		if s := intFromCmd(cmd, "speed"); s > 0 {
			g.speed = s
		}
		if f := intFromCmd(cmd, "force"); f > 0 {
			g.force = f
		}
		g.speedForceMu.Unlock()
		if err := g.moveTo(ctx, pos); err != nil {
			return nil, err
		}
		return map[string]any{"ok": true, "position": pos, "deprecated": moveDeprecation}, nil
	default:
		return nil, fmt.Errorf("unknown command %q (supported: gripper_config, software_version, status, activate, deactivate, set_config, move)", command)
	}
}

const moveDeprecation = `DoCommand "move" is deprecated and will be removed in a future release; ` +
	`use the gripper API's SetPercentOpen and GetPercentOpen instead`

func valueOr(v, def int) int {
	if v == 0 {
		return def
	}
	return v
}

func absInt(v int) int {
	if v < 0 {
		return -v
	}
	return v
}

func ptrOr(p *int, def int) int {
	if p == nil {
		return def
	}
	return *p
}

func intFromCmd(cmd map[string]any, key string) int {
	switch v := cmd[key].(type) {
	case float64:
		return int(v)
	case int:
		return v
	}
	return 0
}
