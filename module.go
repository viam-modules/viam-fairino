// Package viamfairino implements Fairino FR-series arms as a Viam arm component.
// The controller speaks degrees and millimeters; conversion to radians/SI happens in this file.
package viamfairino

import (
	"context"
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"time"

	commonpb "go.viam.com/api/common/v1"
	arm "go.viam.com/rdk/components/arm"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
	rdkutils "go.viam.com/rdk/utils"
)

var Fairino = resource.NewModel("viam-soleng", "viam-fairino", "fairino")

func init() {
	resource.RegisterComponent(arm.API, Fairino,
		resource.Registration[arm.Arm, *Config]{
			Constructor: newViamFairinoFairino,
		},
	)
}

type Config struct {
	Host string `json:"host,omitempty"`

	Model string `json:"model,omitempty"`

	// nil means the controller's active tool: GetForwardKin always reports in it,
	// and a MoveJ naming a different tool fails with errcode 14.
	ToolNum *int `json:"tool_num,omitempty"`

	WorkpieceNum int `json:"workpiece_num,omitempty"`

	JointSpeedPercent int `json:"joint_speed_percent,omitempty"`

	// JSON kinematics are the default because the Viam app's joint-limit sliders only parse those correctly.
	UseURDF bool `json:"use_urdf,omitempty"`

	MeshDecimationRatios []float64 `json:"mesh_decimation_ratios,omitempty"`

	Motion string `json:"motion,omitempty"`

	// MoveJ blendT in ms (manual Table 2-1).
	BlendTimeMs int `json:"blend_time_ms,omitempty"`

	// 1 (most sensitive) to 10, for all joints (manual §5.4.4). nil leaves the controller's level alone.
	CollisionLevel *int `json:"collision_level,omitempty"`

	// nil or true sets the e-stop to Category 1b with Auto Enable; false turns Auto Enable off and leaves the category alone.
	EStopAutoRecovery *bool `json:"estop_auto_recovery,omitempty"`
}

func (cfg *Config) Validate(path string) ([]string, []string, error) {
	if cfg.Model != "" {
		if _, ok := modelRegistry[cfg.Model]; !ok {
			return nil, nil, fmt.Errorf("%s: unsupported model %q; supported models: %s", path, cfg.Model, supportedModels())
		}
	}
	if cfg.ToolNum != nil {
		if v := *cfg.ToolNum; v < 0 || v > 14 {
			return nil, nil, fmt.Errorf("%s: tool_num must be between 0 and 14, got %d", path, v)
		}
	}
	if v := cfg.WorkpieceNum; v < 0 || v > 14 {
		return nil, nil, fmt.Errorf("%s: workpiece_num must be between 0 and 14, got %d", path, v)
	}
	if v := cfg.JointSpeedPercent; v < 0 || v > 100 {
		return nil, nil, fmt.Errorf("%s: joint_speed_percent must be between 1 and 100, got %d", path, v)
	}
	if v := cfg.BlendTimeMs; v < 0 || v > 500 {
		return nil, nil, fmt.Errorf("%s: blend_time_ms must be between 0 and 500, got %d", path, v)
	}
	if cfg.CollisionLevel != nil {
		if v := *cfg.CollisionLevel; v < 1 || v > 10 {
			return nil, nil, fmt.Errorf("%s: collision_level must be between 1 and 10, got %d", path, v)
		}
	}

	var deps, optionalDeps []string
	if cfg.Motion != "" {
		deps = append(deps, motion.Named(cfg.Motion).String())
	} else {
		optionalDeps = append(optionalDeps, motion.Named("builtin").String())
	}
	return deps, optionalDeps, nil
}

// Matches fairino-python-sdk's MoveJ default (vel=20).
const defaultJointSpeedPercent = 20

type fairinoArm struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	cfg    *Config

	// Shared clients are keyed by the resolved host; cfg.Host is empty when defaulted.
	host string

	model referenceframe.Model

	meshVisualDir string

	motion motion.Service

	meshMu    sync.Mutex
	meshCache map[string]*commonpb.Mesh

	status *statusClient
	cmd    *commandClient
	opMgr  *operation.SingleOperationManager

	moveToPosOps *operation.SingleOperationManager

	cancelCtx  context.Context
	cancelFunc func()

	manualMu   sync.Mutex
	manualGen  uint64
	manualExit *time.Timer
}

func newViamFairinoFairino(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (arm.Arm, error) {
	conf, err := resource.NativeConfig[*Config](rawConf)
	if err != nil {
		return nil, err
	}

	return NewFairino(ctx, deps, rawConf.ResourceName(), conf, logger)
}

const detectModelTimeout = 5 * time.Second

const setCollisionLevelTimeout = 5 * time.Second

// applyCollisionLevel fails rather than warns: an arm left at a different collision level than
// configured would trip, or fail to, unexpectedly.
func applyCollisionLevel(ctx context.Context, cmd *commandClient, level *int) error {
	if level == nil {
		return nil
	}
	ctx, cancel := context.WithTimeout(ctx, setCollisionLevelTimeout)
	defer cancel()
	if err := cmd.setAnticollision(ctx, *level); err != nil {
		return fmt.Errorf("setting collision_level %d: %w", *level, err)
	}
	return nil
}

const setEStopRecoveryTimeout = 5 * time.Second

// SetEmergencyStopParam mode 2 is Category 1b. The limits are what controllers still on the factory Category 0 had.
const (
	eStopCategory1b  = 2
	eStopTimeLimitMs = 200
	eStopDistLimitMm = 10
)

func (s *fairinoArm) applyEStopRecovery(ctx context.Context) error {
	// Sent while e-stopped, SetEmergencyStopParam went unanswered and the controller then
	// refused new command connections until a power cycle.
	fr, ok, _ := s.status.latest()
	if !ok {
		return errors.New("no status frame to confirm the arm isn't e-stopped")
	}
	if fr.EmergencyStop {
		return errors.New("the arm is e-stopped")
	}
	ctx, cancel := context.WithTimeout(ctx, setEStopRecoveryTimeout)
	defer cancel()
	autoEnable := s.cfg.EStopAutoRecovery == nil || *s.cfg.EStopAutoRecovery
	if autoEnable {
		if err := s.cmd.setEmergencyStopParam(ctx, eStopCategory1b, eStopTimeLimitMs, eStopDistLimitMm); err != nil {
			return fmt.Errorf("SetEmergencyStopParam: %w", err)
		}
	}
	if err := s.cmd.setEStopAutoEnable(ctx, autoEnable); err != nil {
		return fmt.Errorf("SetEStopAutoEnable: %w", err)
	}
	return nil
}

func detectModel(ctx context.Context, cmd *commandClient, logger logging.Logger) (string, error) {
	ctx, cancel := context.WithTimeout(ctx, detectModelTimeout)
	defer cancel()

	robotModel, webVersion, controllerVersion, err := cmd.getSoftwareVersion(ctx)
	if err != nil {
		return "", fmt.Errorf("querying GetSoftwareVersion for model auto-detection: %w", err)
	}
	logger.CInfow(ctx, "queried robot software version for model auto-detection",
		"robot_model", robotModel, "web_version", webVersion, "controller_version", controllerVersion)

	model, ok := modelFromRobotModel(robotModel)
	if !ok {
		return "", fmt.Errorf("unrecognized robotModel %q (supported models: %s)", robotModel, supportedModels())
	}
	logger.CInfow(ctx, "auto-detected robot model", "model", model, "robot_model", robotModel)
	return model, nil
}

func NewFairino(ctx context.Context, deps resource.Dependencies, name resource.Name, conf *Config, logger logging.Logger) (arm.Arm, error) {
	cancelCtx, cancelFunc := context.WithCancel(context.Background())

	host := conf.Host
	if host == "" {
		host = defaultHost
	}

	cmd := acquireCommandClient(host, commandPort, logger)
	cmdOwned := false
	defer func() {
		if !cmdOwned {
			releaseCommandClient(host, commandPort)
		}
	}()

	modelName := conf.Model
	if modelName == "" {
		detected, err := detectModel(ctx, cmd, logger)
		if err != nil {
			cancelFunc()
			return nil, fmt.Errorf("model not set in config and auto-detection failed "+
				"(set model=%s explicitly): %w", supportedModels(), err)
		}
		modelName = detected
	}

	model, err := makeModelFrame(name.Name, modelName, conf.UseURDF, conf.MeshDecimationRatios)
	if err != nil {
		cancelFunc()
		return nil, err
	}
	// Can't miss: modelName was validated or came from detectModel.
	assets := modelRegistry[modelName]

	if err := applyCollisionLevel(ctx, cmd, conf.CollisionLevel); err != nil {
		cancelFunc()
		return nil, err
	}

	var motionSvc motion.Service
	if conf.Motion != "" {
		motionSvc, err = motion.FromProvider(deps, conf.Motion)
		if err != nil {
			cancelFunc()
			return nil, fmt.Errorf("motion service %q: %w", conf.Motion, err)
		}
	} else if motionSvc, err = motion.FromProvider(deps, "builtin"); err != nil {
		logger.CDebugw(ctx, "no default motion service available; MoveToPosition will be unavailable", "err", err)
		motionSvc = nil
	}

	s := &fairinoArm{
		name:          name,
		logger:        logger,
		cfg:           conf,
		host:          host,
		model:         model,
		meshVisualDir: assets.meshVisualDir,
		motion:        motionSvc,
		status:        acquireStatusClient(ctx, host, statusPort, logger),
		cmd:           cmd,
		opMgr:         operation.NewSingleOperationManager(),
		moveToPosOps:  operation.NewSingleOperationManager(),
		cancelCtx:     cancelCtx,
		cancelFunc:    cancelFunc,
	}
	cmdOwned = true // s now owns cmd; its Close releases it
	// Warn rather than fail so the arm can come up while the robot is off; the status client reconnects.
	waitCtx, cancel := context.WithTimeout(ctx, 3*time.Second)
	defer cancel()
	if _, err := s.status.waitForFrame(waitCtx); err != nil {
		logger.CWarnw(ctx, "no initial status frame received", "host", host, "err", err)
	}
	// Warn rather than fail: unlike collision_level this is a default, and older firmware may lack the commands.
	if err := s.applyEStopRecovery(ctx); err != nil {
		logger.CWarnw(ctx, "estop_auto_recovery not applied; reconfigure the arm to retry", "err", err)
	}

	return s, nil
}

func (s *fairinoArm) Name() resource.Name {
	return s.name
}

func (s *fairinoArm) latestFrame(ctx context.Context) (statusFrame, error) {
	fr, ok, _ := s.status.latest()
	if ok {
		return fr, nil
	}
	return s.status.waitForFrame(ctx)
}

func (s *fairinoArm) resolveToolNum(ctx context.Context) (int, error) {
	if s.cfg.ToolNum != nil {
		return *s.cfg.ToolNum, nil
	}
	fr, err := s.latestFrame(ctx)
	if err != nil {
		return 0, fmt.Errorf("tool_num not set in config; reading the controller's active tool from the status feed: %w", err)
	}
	return int(fr.ToolNum), nil
}

func (s *fairinoArm) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	fr, err := s.latestFrame(ctx)
	if err != nil {
		return nil, err
	}
	out := make([]referenceframe.Input, 6)
	for i := 0; i < 6; i++ {
		out[i] = rdkutils.DegToRad(fr.JointDegs[i])
	}
	return out, nil
}

func (s *fairinoArm) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return s.JointPositions(ctx, nil)
}

// TODO: robot_motion_done may not reflect pendant/drag-mode motion; unverified on hardware.
func (s *fairinoArm) IsMoving(ctx context.Context) (bool, error) {
	// robot_motion_done lags a freshly sent move.
	if s.opMgr.OpRunning() {
		return true, nil
	}
	fr, ok, err := s.status.latest()
	if !ok {
		if err == nil {
			err = errors.New("no status frame received yet")
		}
		return false, err
	}
	return !fr.MotionDone, nil
}

// Errors while the status stream is down so the machine status API shows the arm unhealthy.
func (s *fairinoArm) Status(ctx context.Context) (map[string]interface{}, error) {
	fr, ok, err := s.status.latest()
	if !ok {
		if err == nil {
			err = errors.New("no status frame received yet")
		}
		return nil, fmt.Errorf("status stream down: %w", err)
	}
	return map[string]interface{}{
		"connected":         true,
		"last_frame_age_ms": float64(time.Since(fr.ReceivedAt).Milliseconds()),
		"program_state":     programStateString(fr.ProgramState),
		"robot_mode":        robotModeString(fr.RobotMode),
		"fault":             faultCodeString(fr.ErrorCode),
		"emergency_stop":    fr.EmergencyStop,
		"motion_done":       fr.MotionDone,
	}, nil
}

func (s *fairinoArm) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	command, _ := cmd["command"].(string)
	switch command {
	case "status":
		fr, err := s.latestFrame(ctx)
		if err != nil {
			return nil, err
		}
		return statusDump(fr), nil
	case "enter_drag_mode":
		if err := s.SetManualMode(ctx, true, 0, nil); err != nil {
			return nil, err
		}
		return map[string]interface{}{"ok": true}, nil
	case "exit_drag_mode":
		if err := s.SetManualMode(ctx, false, 0, nil); err != nil {
			return nil, err
		}
		return map[string]interface{}{"ok": true}, nil
	case "rotate_around_edge":
		degrees, ok := floatFromCmd(cmd, "degrees")
		if !ok {
			return nil, errors.New(`rotate_around_edge: missing required numeric "degrees"`)
		}
		speed, ok := floatFromCmd(cmd, "speed")
		if !ok {
			speed = 100
		}
		if speed <= 0 || speed > 100 {
			return nil, fmt.Errorf("rotate_around_edge: speed must be between 0 and 100, got %v", speed)
		}
		axis, _ := cmd["axis"].(string)
		if axis == "" {
			axis = "x"
		}
		return s.rotateAroundEdge(ctx, axis, degrees, speed)
	default:
		return nil, fmt.Errorf("unknown command %q (supported: \"status\", \"enter_drag_mode\", \"exit_drag_mode\", \"rotate_around_edge\")", command)
	}
}

func floatFromCmd(cmd map[string]any, key string) (float64, bool) {
	switch v := cmd[key].(type) {
	case float64:
		return v, true
	case int:
		return float64(v), true
	default:
		return 0, false
	}
}

// Values are limited to float64, bool, string and []interface{} for structpb.
func statusDump(fr statusFrame) map[string]interface{} {
	p := fr.RawPayload
	return map[string]interface{}{
		"program_state":     programStateString(fr.ProgramState),
		"error_code":        float64(fr.ErrorCode),
		"fault":             faultCodeString(fr.ErrorCode),
		"robot_mode":        robotModeString(fr.RobotMode),
		"jt_cur_pos_deg":    floatSlice(fr.JointDegs[:]),
		"tl_cur_pos":        floatSlice(fr.TCPPose[:]),
		"tool_num":          float64(fr.ToolNum),
		"jt_cur_tor_nm":     floatSlice(fr.JointTorques[:]),
		"program_name":      fr.ProgramName,
		"prog_total_line":   float64(p[offProgTotalLine]),
		"prog_cur_line":     float64(p[offProgCurLine]),
		"cl_dgt_output_h":   float64(p[offClDgtOutputH]),
		"cl_dgt_output_l":   float64(p[offClDgtOutputL]),
		"tl_dgt_output_l":   float64(p[offTlDgtOutputL]),
		"cl_dgt_input_h":    float64(p[offClDgtInputH]),
		"cl_dgt_input_l":    float64(p[offClDgtInputL]),
		"tl_dgt_input_l":    float64(p[offTlDgtInputL]),
		"ft_data":           ftData(p),
		"ft_act_status":     float64(p[offFTActStatus]),
		"emergency_stop":    fr.EmergencyStop,
		"robot_motion_done": fr.MotionDone,
		"frame_count":       float64(fr.FrameCount),
		"payload_len":       float64(len(p)),
		"received_at":       fr.ReceivedAt.Format(time.RFC3339Nano),
	}
}

func floatSlice(vals []float64) []interface{} {
	out := make([]interface{}, len(vals))
	for i, v := range vals {
		out[i] = v
	}
	return out
}

func ftData(payload []byte) []interface{} {
	out := make([]interface{}, 6)
	for i := 0; i < 6; i++ {
		out[i] = readF64(payload, offFTData+i*8)
	}
	return out
}

const (
	motionPollInterval = 20 * time.Millisecond

	// MotionDone may never flip false for zero-distance moves or ones shorter than a poll interval.
	motionStartGrace = 200 * time.Millisecond

	jointToleranceDeg = 0.5
)

func (s *fairinoArm) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, extra map[string]interface{}) error {
	ctx, done := s.opMgr.New(ctx)
	defer done()
	return s.moveToJointPositionsOnce(ctx, positions, blendTBlocking)
}

const blendTBlocking = -1

// MoveJ (manual §2.1).
func (s *fairinoArm) moveToJointPositionsOnce(ctx context.Context, positions []referenceframe.Input, blendT float64) error {
	if blendT == 0 {
		return errors.New("moveToJointPositionsOnce: blendT must not be 0 (0ms blend is no different from a full stop)")
	}
	moveStart := time.Now()
	s.logger.Debugw("moveToJointPositionsOnce: called", "positions_rad", positions)

	targetDeg := inputsToDeg(positions)
	s.logger.Debugw("moveToJointPositionsOnce: target", "target_deg", targetDeg)

	// The controller validates desc_pos against the joint target, so it must be the real FK pose.
	targetPose, err := s.cmd.getForwardKin(ctx, targetDeg)
	if err != nil {
		s.logger.Debugw("moveToJointPositionsOnce: GetForwardKin failed", "err", err)
		return fmt.Errorf("GetForwardKin: %w", err)
	}
	s.logger.Debugw("moveToJointPositionsOnce: forward kinematics for target", "target_deg", targetDeg, "target_pose", targetPose)

	toolNum, err := s.resolveToolNum(ctx)
	if err != nil {
		return fmt.Errorf("resolving tool frame for MoveJ: %w", err)
	}

	params := moveJParams{
		Joints:       targetDeg,
		Pose:         targetPose,
		ToolNum:      toolNum,
		WorkPieceNum: s.cfg.WorkpieceNum,
		SpeedPercent: float64(orDefaultInt(s.cfg.JointSpeedPercent, defaultJointSpeedPercent)),
		AccelPercent: 0, // reserved; the controller ignores it
		OverridePct:  100,
		BlendT:       blendT,
	}

	if err := s.cmd.moveJ(ctx, params); err != nil {
		s.logger.Debugw("moveToJointPositionsOnce: MoveJ ack failed", "elapsed", time.Since(moveStart), "err", err)
		return fmt.Errorf("MoveJ: %w", err)
	}

	if blendT > 0 {
		// Return on ack so the caller sends the next waypoint and the controller blends into it.
		s.logger.Debugw("moveToJointPositionsOnce: MoveJ acknowledged (blend), not waiting for completion", "elapsed", time.Since(moveStart))
		return nil
	}
	s.logger.Debugw("moveToJointPositionsOnce: MoveJ acknowledged, waiting for motion to complete", "elapsed", time.Since(moveStart))

	err = s.waitForMotionComplete(ctx, targetDeg)
	s.logger.Debugw("moveToJointPositionsOnce: done", "elapsed", time.Since(moveStart), "err", err)
	return err
}

func (s *fairinoArm) waitForMotionComplete(ctx context.Context, targetDeg [6]float64) error {
	pollStart := time.Now()
	s.logger.Debugw("waitForMotionComplete: entering start-grace phase", "grace", motionStartGrace)

	startCtx, cancelGrace := context.WithTimeout(ctx, motionStartGrace)
	defer cancelGrace()
	for {
		fr, ok, _ := s.status.latest()
		s.logger.Debugw("waitForMotionComplete: start-grace poll", "have_frame", ok,
			"motion_done", fr.MotionDone, "joint_deg", fr.JointDegs, "e_stop", fr.EmergencyStop)
		if ok && !fr.MotionDone {
			s.logger.Debugw("waitForMotionComplete: motion started", "elapsed", time.Since(pollStart))
			break
		}
		if ok && fr.EmergencyStop {
			return errors.New("controller is e-stopped — motion did not start")
		}
		select {
		case <-startCtx.Done():
			s.logger.Debugw("waitForMotionComplete: start-grace window elapsed with no MotionDone transition, falling through to completion poll", "elapsed", time.Since(pollStart))
			goto completed
		case <-time.After(motionPollInterval):
		}
	}
completed:

	for {
		select {
		case <-ctx.Done():
			s.logger.Debugw("waitForMotionComplete: ctx cancelled, sending STOP", "elapsed", time.Since(pollStart), "ctx_err", ctx.Err())
			s.stopAfterFailure(ctx)
			return ctx.Err()
		case <-time.After(motionPollInterval):
		}

		fr, ok, _ := s.status.latest()
		if !ok {
			s.logger.Debugw("waitForMotionComplete: completion poll — no status frame yet", "elapsed", time.Since(pollStart))
			continue
		}
		s.logger.Debugw("waitForMotionComplete: completion poll", "elapsed", time.Since(pollStart),
			"motion_done", fr.MotionDone, "joint_deg", fr.JointDegs, "target_deg", targetDeg,
			"error_code", fr.ErrorCode, "e_stop", fr.EmergencyStop)
		if err := motionFault(fr); err != nil {
			return err
		}
		if fr.MotionDone {
			if jointsCloseDeg(fr.JointDegs, targetDeg, jointToleranceDeg) {
				if fr.ErrorCode != 0 {
					// Warnings don't stop the controller and the joints reached the target, so the move succeeded.
					s.logger.Warnw("Fairino controller raised a warning during motion; move completed",
						"warning", faultCodeString(fr.ErrorCode), "joint_deg", fr.JointDegs)
				}
				s.logger.Debugw("waitForMotionComplete: motion complete, joints within tolerance", "elapsed", time.Since(pollStart), "joint_deg", fr.JointDegs)
				return nil
			}
			s.logger.Debugw("waitForMotionComplete: motion done but joints out of tolerance", "elapsed", time.Since(pollStart), "joint_deg", fr.JointDegs, "target_deg", targetDeg)
			return fmt.Errorf("motion completed but joints did not reach target (got %v want %v degrees)", fr.JointDegs, targetDeg)
		}
	}
}

// Generous because, unlike MoveJ, MoveL only acks once the motion has finished.
const moveLAckTimeout = 60 * time.Second

// Short because MoveL's ack already waited for the motion to finish.
const cartesianMotionDoneTimeout = 5 * time.Second

// A MoveL (manual §2.3) to the current pose with only a tool-frame rotation offset (offset_flag=2)
// holds the active tool's TCP fixed while the arm reorients around it (validated on hardware).
func (s *fairinoArm) rotateAroundEdge(ctx context.Context, axis string, degrees, speedPercent float64) (map[string]interface{}, error) {
	before, err := s.latestFrame(ctx)
	if err != nil {
		return nil, fmt.Errorf("reading current state: %w", err)
	}

	toolNum, err := s.resolveToolNum(ctx)
	if err != nil {
		return nil, fmt.Errorf("resolving tool frame: %w", err)
	}

	toolCoord, err := s.cmd.getToolCoordWithID(ctx, toolNum)
	if err != nil {
		return nil, fmt.Errorf("GetToolCoordWithID(%d): %w", toolNum, err)
	}
	if toolCoord == ([6]float64{}) {
		s.logger.CWarnw(ctx, "rotate_around_edge: tool coordinate frame looks unconfigured (all zero) — meaningless without a real edge-offset TCP", "tool_num", toolNum)
	}

	// Makes the tool active using its own read-back calibration; doesn't redefine it.
	if err := s.cmd.setToolCoord(ctx, toolNum, toolCoord, 0, 0, 0); err != nil {
		return nil, fmt.Errorf("SetToolCoord(%d): %w", toolNum, err)
	}

	dtRx, dtRy, dtRz, err := axisOffset(axis, degrees)
	if err != nil {
		return nil, fmt.Errorf("rotate_around_edge: %w", err)
	}

	params := moveLParams{
		Joints:       before.JointDegs,
		Pose:         before.TCPPose,
		ToolNum:      toolNum,
		WorkPieceNum: 0,
		SpeedPercent: speedPercent,
		AccelPercent: speedPercent,
		OverridePct:  100,
		BlendR:       -1, // blocking
		OffsetFlag:   2,  // tool coordinate system
		Offset:       [6]float64{0, 0, 0, dtRx, dtRy, dtRz},
		OAcc:         speedPercent,
		// Percentage mode: with ~zero translation, speed/acc are the only lever on rotation pace.
		VelAccMode: 0,
	}

	moveCtx := ctx
	if _, ok := ctx.Deadline(); !ok {
		var cancel context.CancelFunc
		moveCtx, cancel = context.WithTimeout(ctx, moveLAckTimeout)
		defer cancel()
	}
	if err := s.cmd.moveL(moveCtx, params); err != nil {
		return nil, fmt.Errorf("MoveL: %w", err)
	}

	if err := s.waitForCartesianMotionDone(ctx); err != nil {
		return nil, err
	}

	after, err := s.latestFrame(ctx)
	if err != nil {
		return nil, fmt.Errorf("reading state after motion: %w", err)
	}

	return map[string]interface{}{
		"axis":            strings.ToLower(axis),
		"tcp_pose_before": floatSlice(before.TCPPose[:]),
		"tcp_pose_after":  floatSlice(after.TCPPose[:]),
	}, nil
}

// Best-effort: MoveL's ack already waited for the motion, so a timeout only warns.
func (s *fairinoArm) waitForCartesianMotionDone(ctx context.Context) error {
	deadline := time.Now().Add(cartesianMotionDoneTimeout)
	for {
		fr, ok, _ := s.status.latest()
		if ok {
			if err := motionFault(fr); err != nil {
				return err
			}
			if fr.MotionDone {
				return nil
			}
		}
		if time.Now().After(deadline) {
			s.logger.CWarnw(ctx, "rotate_around_edge: timed out waiting for motion_done; MoveL's own ack already returned, proceeding", "timeout", cartesianMotionDoneTimeout)
			return nil
		}
		select {
		case <-ctx.Done():
			s.stopAfterFailure(ctx)
			return ctx.Err()
		case <-time.After(motionPollInterval):
		}
	}
}

func motionFault(fr statusFrame) error {
	if fr.EmergencyStop {
		return errors.New("controller e-stopped during motion")
	}
	if fr.ErrorCode != 0 && !isWarningCode(fr.ErrorCode) {
		return fmt.Errorf("controller reported a fault during motion: %s", faultCodeString(fr.ErrorCode))
	}
	return nil
}

func (s *fairinoArm) stopAfterFailure(ctx context.Context) {
	if err := s.cmd.stop(ctx); err != nil {
		s.logger.Errorw("STOP failed; the arm may still be moving", "err", err)
	}
}

const (
	stopRestTimeout  = 3 * time.Second
	restFrames       = 3
	restToleranceDeg = 0.05
)

var (
	errRestNotConfirmed = errors.New("STOP acknowledged but the arm was not confirmed at rest")
	errArmStillMoving   = errors.New("STOP acknowledged but the arm is still moving")
)

// Only new frames count: the feed updates slower than this polls, so a repeated frame would look still.
func (s *fairinoArm) waitForRest(ctx context.Context) error {
	restCtx, cancel := context.WithTimeout(ctx, stopRestTimeout)
	defer cancel()
	var (
		prev        *statusFrame
		stillFrames int
		moving      bool
		feedErr     error
	)
	for {
		select {
		case <-restCtx.Done():
			return restTimeoutErr(ctx, feedErr, moving)
		case <-time.After(motionPollInterval):
		}
		fr, ok, err := s.status.latest()
		feedErr = err
		if !ok || (prev != nil && fr.FrameCount == prev.FrameCount) {
			continue
		}
		if prev == nil {
			prev = &fr
			continue
		}
		moving = !jointsCloseDeg(fr.JointDegs, prev.JointDegs, restToleranceDeg)
		prev = &fr
		if moving {
			stillFrames = 0
			continue
		}
		stillFrames++
		if stillFrames >= restFrames {
			return nil
		}
	}
}

func restTimeoutErr(ctx context.Context, feedErr error, moving bool) error {
	switch {
	case ctx.Err() != nil:
		return fmt.Errorf("%w: the caller stopped waiting: %w", errRestNotConfirmed, ctx.Err())
	case feedErr != nil:
		return fmt.Errorf("%w within %v; status feed error: %w", errRestNotConfirmed, stopRestTimeout, feedErr)
	case moving:
		return fmt.Errorf("%w %v later", errArmStillMoving, stopRestTimeout)
	default:
		return fmt.Errorf("%w within %v", errRestNotConfirmed, stopRestTimeout)
	}
}

func jointsCloseDeg(a, b [6]float64, tolDeg float64) bool {
	for i := 0; i < 6; i++ {
		d := a[i] - b[i]
		if d < 0 {
			d = -d
		}
		if d > tolDeg {
			return false
		}
	}
	return true
}

func inputsToDeg(in []referenceframe.Input) [6]float64 {
	var out [6]float64
	for i := range out {
		out[i] = rdkutils.RadToDeg(in[i])
	}
	return out
}

func orDefaultInt(v, def int) int {
	if v == 0 {
		return def
	}
	return v
}

func (s *fairinoArm) Close(context.Context) error {
	s.closeManualMode()
	releaseStatusClient(s.host, statusPort)
	releaseCommandClient(s.host, commandPort)
	s.cancelFunc()
	return nil
}

// TODO: decide FK vs the controller's tl_cur_pos; tl_cur_pos's Euler convention is unconfirmed.
func (s *fairinoArm) EndPosition(ctx context.Context, extra map[string]interface{}) (spatialmath.Pose, error) {
	inputs, err := s.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}
	return s.model.Transform(inputs)
}

// Delegates to a motion service to keep motion planning's nlopt/cgo dependency out of this module's binary.
// Requires a "frame" block in this arm's config, or the arm isn't in the frame system.
func (s *fairinoArm) MoveToPosition(ctx context.Context, pose spatialmath.Pose, extra map[string]interface{}) error {
	if s.motion == nil {
		return errors.New("fairino cannot do MoveToPosition without a motion service available (see MoveToPosition's doc comment)")
	}
	// Not opMgr: the plan runs through GoToInputs, which takes opMgr and would cancel this call.
	ctx, done := s.moveToPosOps.New(ctx)
	defer done()
	_, err := s.motion.Move(ctx, motion.MoveReq{
		ComponentName: s.Name().Name,
		Destination:   referenceframe.NewPoseInFrame(fmt.Sprintf("%s_origin", s.Name().Name), pose),
	})
	return err
}

// options is ignored; speed comes only from Config.JointSpeedPercent.
// Blending also applies to motion-service plans; see README for the cut-corner caveat.
func (s *fairinoArm) MoveThroughJointPositions(ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, extra map[string]interface{}) error {
	ctx, done := s.opMgr.New(ctx)
	defer done()
	for i, goal := range positions {
		blendT := float64(blendTBlocking)
		if s.cfg.BlendTimeMs > 0 && i < len(positions)-1 {
			blendT = float64(s.cfg.BlendTimeMs)
		}
		if err := s.moveToJointPositionsOnce(ctx, goal, blendT); err != nil {
			if i > 0 && s.cfg.BlendTimeMs > 0 {
				s.stopAfterFailure(ctx)
			}
			return fmt.Errorf("waypoint %d/%d: %w", i+1, len(positions), err)
		}
	}
	return nil
}

// The builtin motion service executes MoveToPosition plans through this.
func (s *fairinoArm) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return s.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

func (s *fairinoArm) Stop(ctx context.Context, extra map[string]interface{}) error {
	// Both slots stay held until the arm is at rest, so a new move waits for the stop. Contexts
	// unused: that move mustn't cancel the stop, and opMgr.New would no-op on moveToPosOps.New's.
	_, donePlanning := s.moveToPosOps.New(ctx)
	defer donePlanning()
	_, done := s.opMgr.New(ctx)
	defer done()
	// Needed even though a move cancelled above sends its own STOP: that STOP's failure is
	// only logged, and Stop must still halt motion this instance didn't start.
	if err := s.cmd.stop(ctx); err != nil {
		return err
	}
	if err := s.waitForRest(ctx); err != nil {
		if errors.Is(err, errArmStillMoving) {
			return err
		}
		// Nothing shows the arm moving; over gRPC an error here would look like STOP failing.
		s.logger.Warnw("STOP acknowledged but the arm was not confirmed at rest", "err", err)
	}
	return nil
}

func (s *fairinoArm) MoveThroughJointPositionsStreamed(
	ctx context.Context,
	batches <-chan []arm.TrajectoryPoint,
	responses chan<- arm.Response,
	extra map[string]interface{},
) error {
	return rdkgrpc.UnimplementedError
}

func (s *fairinoArm) Properties(ctx context.Context, extra map[string]interface{}) (arm.Properties, error) {
	return arm.Properties{SupportCartesianCommands: true, SupportManualMode: true}, nil
}

func (s *fairinoArm) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return s.model, nil
}

func (s *fairinoArm) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	inputs, err := s.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}
	gif, err := s.model.Geometries(inputs)
	if err != nil {
		return nil, err
	}
	geoms := gif.Geometries()
	for i, g := range geoms {
		geoms[i] = rebuildMeshForPLYBug(g)
	}
	return geoms, nil
}

// TODO: report upstream. RDK serializes an STL-loaded Mesh's raw STL bytes labeled "ply";
// NewMesh never sets rawBytes, so the rebuilt mesh emits real PLY.
func rebuildMeshForPLYBug(g spatialmath.Geometry) spatialmath.Geometry {
	mesh, ok := g.(*spatialmath.Mesh)
	if !ok {
		return g
	}
	return spatialmath.NewMesh(mesh.Pose(), mesh.Triangles(), mesh.Label())
}

// glTF because the app's 3D viewer renders glTF, not PLY; keys are the URDF link names.
func (s *fairinoArm) Get3DModels(ctx context.Context, extra map[string]interface{}) (map[string]*commonpb.Mesh, error) {
	root := os.Getenv("VIAM_MODULE_ROOT")
	if root == "" {
		s.logger.Warn("Get3DModels: VIAM_MODULE_ROOT is not set; returning empty mesh map")
		return map[string]*commonpb.Mesh{}, nil
	}

	s.meshMu.Lock()
	defer s.meshMu.Unlock()

	if s.meshCache != nil {
		return cloneMeshMap(s.meshCache), nil
	}

	built, err := buildMeshMap(root, s.meshVisualDir)
	if err != nil {
		return nil, err
	}
	s.meshCache = built
	return cloneMeshMap(built), nil
}

func buildMeshMap(moduleRoot, meshVisualDir string) (map[string]*commonpb.Mesh, error) {
	dir := filepath.Join(moduleRoot, meshVisualDir)
	entries, err := os.ReadDir(dir)
	if err != nil {
		return nil, fmt.Errorf("reading mesh dir %q: %w", dir, err)
	}

	out := make(map[string]*commonpb.Mesh, len(entries))
	for _, entry := range entries {
		if entry.IsDir() || filepath.Ext(entry.Name()) != ".glb" {
			continue
		}
		path := filepath.Join(dir, entry.Name())
		//nolint:gosec // path is built from the module root and a directory listing, no user input.
		glb, err := os.ReadFile(path)
		if err != nil {
			return nil, fmt.Errorf("loading mesh %q: %w", path, err)
		}
		name := strings.TrimSuffix(entry.Name(), ".glb")
		out[name] = &commonpb.Mesh{
			ContentType: "model/gltf-binary",
			Mesh:        glb,
		}
	}
	return out, nil
}

func cloneMeshMap(m map[string]*commonpb.Mesh) map[string]*commonpb.Mesh {
	out := make(map[string]*commonpb.Mesh, len(m))
	for k, v := range m {
		out[k] = v
	}
	return out
}
