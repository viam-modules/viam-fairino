// Gripper state comes from the status feed (8083, Table 2-2); the command port (8080) has no gripper readback.
package viamfairino

import (
	"context"
	"fmt"
	"math"
	"sync"
	"time"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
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
	return nil, nil, nil
}

// One gripper per machine; 1 is the index the vendor SDK examples use.
const gripperIndex = 1

// "Gripper movement error": MoveGripper returns it when the gripper isn't activated/ready.
const errcodeGripperMove = 73

const moveAckMargin = 5 * time.Second

const gripperSettleTimeout = 2 * time.Second

type fairinoGripper struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	host   string
	cmd    *commandClient
	status *statusClient
	opMgr  *operation.SingleOperationManager

	model    referenceframe.Model
	strokeMM float64

	speed        int
	force        int
	maxTime      int
	openPos      int
	grabPos      int
	activateWait time.Duration

	actMu sync.Mutex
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
		opMgr:        operation.NewSingleOperationManager(),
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
	// The ack waits for the fingers to stop, which can outlast the command client's 10s read timeout.
	if _, ok := ctx.Deadline(); !ok {
		var cancel context.CancelFunc
		ctx, cancel = context.WithTimeout(ctx, time.Duration(g.maxTime)*time.Millisecond+moveAckMargin)
		defer cancel()
	}
	return g.cmd.moveGripper(ctx, moveGripperParams{
		Index:   gripperIndex,
		Pos:     pos,
		Vel:     g.speed,
		Force:   g.force,
		MaxTime: g.maxTime,
		Block:   0, // 0 = blocking: the ack means the fingers have stopped
		Type:    0, // parallel two-finger, not rotary
	})
}

func (g *fairinoGripper) Open(ctx context.Context, extra map[string]any) error {
	ctx, done := g.opMgr.New(ctx)
	defer done()
	return g.moveGripper(ctx, g.openPos)
}

func (g *fairinoGripper) Grab(ctx context.Context, extra map[string]any) (bool, error) {
	ctx, done := g.opMgr.New(ctx)
	defer done()
	if err := g.moveGripper(ctx, g.grabPos); err != nil {
		return false, err
	}
	// The 8080 ack can beat the 8083 feed by a frame or two; reading now would see pre-clamp state.
	g.waitForGripperSettled(ctx, time.Now())
	status, err := g.IsHoldingSomething(ctx, extra)
	if err != nil {
		return false, err
	}
	return status.IsHoldingSomething, nil
}

func (g *fairinoGripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]any) error {
	if math.IsNaN(percentOpen) || percentOpen < 0 || percentOpen > 1 {
		return fmt.Errorf("percent_open must be between 0.0 and 1.0, got %v", percentOpen)
	}
	ctx, done := g.opMgr.New(ctx)
	defer done()
	pos := g.grabPos + int(math.Round(percentOpen*float64(g.openPos-g.grabPos)))
	return g.moveGripper(ctx, pos)
}

func (g *fairinoGripper) PercentOpen(ctx context.Context, extra map[string]any) (float64, error) {
	fr, err := g.gripperFrame(ctx)
	if err != nil {
		return 0, err
	}
	span := float64(g.openPos - g.grabPos)
	if span == 0 {
		return 0, fmt.Errorf("open_position and grab_position are both %d; percent open is undefined", g.openPos)
	}
	return math.Min(1, math.Max(0, (float64(fr.GripperPosition)-float64(g.grabPos))/span)), nil
}

func (g *fairinoGripper) Properties(ctx context.Context, extra map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

func (g *fairinoGripper) waitForGripperSettled(ctx context.Context, after time.Time) {
	deadline := time.Now().Add(gripperSettleTimeout)
	for time.Now().Before(deadline) && ctx.Err() == nil {
		fr, ok, _ := g.status.latest()
		if ok && fr.GripperValid && fr.ReceivedAt.After(after) && fr.GripperMotionDone != gripperMotionMoving {
			return
		}
		if !utils.SelectContextOrWait(ctx, 20*time.Millisecond) {
			return
		}
	}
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

func (g *fairinoGripper) IsMoving(ctx context.Context) (bool, error) {
	return g.opMgr.OpRunning(), nil
}

// The controller has no gripper stop command; this cancels the in-flight call, not the motion.
func (g *fairinoGripper) Stop(ctx context.Context, extra map[string]any) error {
	g.opMgr.CancelRunning(ctx)
	return nil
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
	releaseStatusClient(g.host, statusPort)
	releaseCommandClient(g.host, commandPort)
	return nil
}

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
		pos := intFromCmd(cmd, "position")
		if s := intFromCmd(cmd, "speed"); s > 0 {
			g.speed = s
		}
		if f := intFromCmd(cmd, "force"); f > 0 {
			g.force = f
		}
		if err := g.moveGripper(ctx, pos); err != nil {
			return nil, err
		}
		return map[string]any{"ok": true, "position": pos}, nil
	default:
		return nil, fmt.Errorf("unknown command %q (supported: gripper_config, software_version, status, activate, deactivate, set_config, move)", command)
	}
}

func valueOr(v, def int) int {
	if v == 0 {
		return def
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
