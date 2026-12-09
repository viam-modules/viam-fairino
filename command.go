// Follows the command manual's framing (§1.1); the vendor SDK's wire bytes don't match it.

package viamfairino

import (
	"bufio"
	"bytes"
	"context"
	"errors"
	"fmt"
	"net"
	"regexp"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/logging"
	"golang.org/x/sync/semaphore"
)

const (
	cmdDialTimeout  = 5 * time.Second
	cmdWriteTimeout = 5 * time.Second
	cmdReadTimeout  = 10 * time.Second
	stopAckTimeout  = 2 * time.Second

	cmdMaxFrameLen = 4096
)

type commandClient struct {
	host   string
	port   int
	logger logging.Logger

	// One request in flight: the port is a single stream with no per-request multiplexing.
	reqSem *semaphore.Weighted

	connMu sync.RWMutex
	conn   net.Conn
	reader *bufio.Reader

	cnt atomic.Uint32
}

func newCommandClient(host string, port int, logger logging.Logger) *commandClient {
	return &commandClient{host: host, port: port, logger: logger, reqSem: semaphore.NewWeighted(1)}
}

// The command port accepts very few connections, so the arm and gripper share one client per host:port.
var (
	sharedCommandMu      sync.Mutex
	sharedCommandClients = map[string]*sharedCommandEntry{}
)

type sharedCommandEntry struct {
	client *commandClient
	refs   int
}

func acquireCommandClient(host string, port int, logger logging.Logger) *commandClient {
	key := net.JoinHostPort(host, strconv.Itoa(port))

	sharedCommandMu.Lock()
	defer sharedCommandMu.Unlock()

	if e, ok := sharedCommandClients[key]; ok {
		e.refs++
		logger.Debugw("reusing shared command client", "addr", key, "refs", e.refs)
		return e.client
	}
	c := newCommandClient(host, port, logger)
	sharedCommandClients[key] = &sharedCommandEntry{client: c, refs: 1}
	logger.Debugw("created shared command client", "addr", key)
	return c
}

func releaseCommandClient(host string, port int) {
	key := net.JoinHostPort(host, strconv.Itoa(port))

	sharedCommandMu.Lock()
	e, ok := sharedCommandClients[key]
	if !ok {
		sharedCommandMu.Unlock()
		return
	}
	e.refs--
	if e.refs > 0 {
		sharedCommandMu.Unlock()
		return
	}
	delete(sharedCommandClients, key)
	sharedCommandMu.Unlock()

	_ = e.client.close()
}

func (c *commandClient) connect(ctx context.Context) error {
	c.connMu.Lock()
	defer c.connMu.Unlock()

	c.logger.Debugw("command port: dialing", "host", c.host, "port", c.port)

	if c.conn != nil {
		_ = c.conn.Close()
		c.conn = nil
	}
	d := net.Dialer{Timeout: cmdDialTimeout}
	conn, err := d.DialContext(ctx, "tcp", net.JoinHostPort(c.host, strconv.Itoa(c.port)))
	if err != nil {
		c.logger.Debugw("command port: dial failed", "host", c.host, "port", c.port, "err", err)
		return fmt.Errorf("command port dial %s:%d: %w", c.host, c.port, err)
	}
	c.logger.Debugw("command port: connected", "host", c.host, "port", c.port, "local_addr", conn.LocalAddr())
	c.conn = conn
	c.reader = bufio.NewReaderSize(conn, 4096)
	return nil
}

func (c *commandClient) close() error {
	c.connMu.Lock()
	defer c.connMu.Unlock()
	if c.conn != nil {
		err := c.conn.Close()
		c.conn = nil
		return err
	}
	return nil
}

// errConnDropped means the connection was closed, so the next send redials.
var errConnDropped = errors.New("command connection dropped")

func (c *commandClient) send(ctx context.Context, cmdID int, data string) (string, error) {
	if err := c.reqSem.Acquire(ctx, 1); err != nil {
		return "", err
	}
	defer c.reqSem.Release(1)
	return c.sendLocked(ctx, cmdID, data)
}

func (c *commandClient) sendLocked(ctx context.Context, cmdID int, data string) (string, error) {
	c.connMu.RLock()
	conn := c.conn
	c.connMu.RUnlock()
	if conn == nil {
		if err := c.connect(ctx); err != nil {
			return "", err
		}
		c.connMu.RLock()
		conn = c.conn
		c.connMu.RUnlock()
	}

	reqCnt := int(c.cnt.Add(1))
	frame := encodeCmdFrame(reqCnt, cmdID, data)

	sendStart := time.Now()
	c.logger.Debugw("command port: sending frame", "cnt", reqCnt, "cmd_id", cmdID, "data", data, "frame", frame)

	deadline, ok := ctx.Deadline()
	if !ok {
		deadline = time.Now().Add(cmdReadTimeout)
	}
	_ = conn.SetWriteDeadline(time.Now().Add(cmdWriteTimeout))
	_ = conn.SetReadDeadline(deadline)

	if _, err := conn.Write([]byte(frame)); err != nil {
		c.logger.Debugw("command port: write failed", "cnt", reqCnt, "cmd_id", cmdID, "err", err)
		_ = c.close()
		return "", fmt.Errorf("command write %q: %w: %w", data, errConnDropped, err)
	}

	c.connMu.RLock()
	reader := c.reader
	c.connMu.RUnlock()
	raw, err := readCmdFrame(reader)
	if err != nil {
		c.logger.Debugw("command port: read failed", "cnt", reqCnt, "cmd_id", cmdID, "elapsed", time.Since(sendStart), "err", err)
		_ = c.close()
		return "", fmt.Errorf("command read response to %q: %w: %w", data, errConnDropped, err)
	}
	c.logger.Debugw("command port: received raw frame", "cnt", reqCnt, "cmd_id", cmdID, "raw", string(raw), "elapsed", time.Since(sendStart))

	respCnt, respCmdID, respData, err := decodeCmdFrame(raw)
	if err != nil {
		c.logger.Debugw("command port: response decode failed", "cnt", reqCnt, "cmd_id", cmdID, "raw", string(raw), "err", err)
		return "", fmt.Errorf("malformed response to %q: %w", data, err)
	}
	c.logger.Debugw("command port: parsed response", "sent_cnt", reqCnt, "resp_cnt", respCnt, "cmd_id", respCmdID, "data", respData)
	if respCnt != reqCnt {
		// The controller may not echo CNT faithfully; with one request in flight, CMD_ID identifies the reply.
		c.logger.Debugw("command response CNT mismatch", "sent", reqCnt, "got", respCnt, "cmd", data)
	}
	if respCmdID == cmdIDScriptError {
		scriptErr := scriptErrorFromData(respData)
		c.logger.Debugw("command port: controller reported a script error", "cnt", reqCnt, "cmd_id", cmdID, "data", respData, "err", scriptErr)
		return "", fmt.Errorf("command %q: %w", data, scriptErr)
	}
	if respCmdID != cmdID {
		return "", fmt.Errorf("command %q: response CMD_ID %d does not match request %d (raw=%q)", data, respCmdID, cmdID, raw)
	}
	return respData, nil
}

var scriptErrorPattern = regexp.MustCompile(`robot errcode:(\d+)`)

func scriptErrorFromData(data string) error {
	if m := scriptErrorPattern.FindStringSubmatch(data); m != nil {
		if code, err := strconv.Atoi(m[1]); err == nil {
			return &ControllerError{Code: code, Raw: data}
		}
	}
	return fmt.Errorf("controller reported a script error: %s", data)
}

func readCmdFrame(r *bufio.Reader) ([]byte, error) {
	var buf []byte
	for {
		b, err := r.ReadByte()
		if err != nil {
			return nil, err
		}
		buf = append(buf, b)
		if bytes.HasSuffix(buf, []byte(cmdFrameEnd)) {
			return buf, nil
		}
		if len(buf) > cmdMaxFrameLen {
			return nil, fmt.Errorf("response exceeded %d bytes without a %q terminator", cmdMaxFrameLen, cmdFrameEnd)
		}
	}
}

func (c *commandClient) getSoftwareVersion(ctx context.Context) (robotModel, webVersion, controllerVersion string, err error) {
	data, err := c.send(ctx, cmdIDGetSoftwareVersion, "GetSoftwareVersion()")
	if err != nil {
		return "", "", "", err
	}
	robotModel, webVersion, controllerVersion = parseSoftwareVersion(data)
	return robotModel, webVersion, controllerVersion, nil
}

// An FR5 returns "FR5-V1-002(V6.0),v3.9.4,V3.9.22-QX".
func parseSoftwareVersion(data string) (robotModel, webVersion, controllerVersion string) {
	parts := strings.SplitN(strings.TrimSpace(data), ",", 3)
	get := func(i int) string {
		if i < len(parts) {
			return strings.TrimSpace(parts[i])
		}
		return ""
	}
	return get(0), get(1), get(2)
}

func encodeCmdFrame(cnt, cmdID int, data string) string {
	return cmdFrameStart + cmdFieldSep + strconv.Itoa(cnt) + cmdFieldSep +
		strconv.Itoa(cmdID) + cmdFieldSep + strconv.Itoa(len(data)) + cmdFieldSep +
		data + cmdFieldSep + cmdFrameEnd
}

func decodeCmdFrame(raw []byte) (cnt, cmdID int, data string, err error) {
	s := string(raw)
	if !strings.HasPrefix(s, cmdFrameStart) || !strings.HasSuffix(s, cmdFrameEnd) {
		return 0, 0, "", fmt.Errorf("missing frame markers: %q", s)
	}
	body := strings.TrimSuffix(strings.TrimPrefix(s, cmdFrameStart+cmdFieldSep), cmdFieldSep+cmdFrameEnd)
	parts := strings.Split(body, cmdFieldSep)
	if len(parts) < 4 {
		return 0, 0, "", fmt.Errorf("too few fields: %q", s)
	}
	cnt, err = strconv.Atoi(parts[0])
	if err != nil {
		return 0, 0, "", fmt.Errorf("bad CNT %q: %w", parts[0], err)
	}
	cmdID, err = strconv.Atoi(parts[1])
	if err != nil {
		return 0, 0, "", fmt.Errorf("bad CMD_ID %q: %w", parts[1], err)
	}
	// parts[2] is LEN, unchecked: the /b/f terminator already delimits the frame.
	data = strings.Join(parts[3:], cmdFieldSep)
	return cnt, cmdID, data, nil
}

// A successful ack is "1" on hardware and in the manual's examples, not Table 10-1's 0 (also accepted);
// Table 10-1 faults arrive via cmdIDScriptError instead.
func parseErrcode(data string) error {
	v, err := strconv.Atoi(strings.TrimSpace(data))
	if err != nil {
		return fmt.Errorf("non-numeric errcode in response %q: %w", data, err)
	}
	if v == 0 || v == 1 {
		return nil
	}
	return &ControllerError{Code: v}
}

type ControllerError struct {
	Code int

	Raw string
}

func (e *ControllerError) Error() string {
	if e.Raw != "" {
		return fmt.Sprintf("controller returned error %d (%s) [raw: %s]", e.Code, cmdErrorString(e.Code), e.Raw)
	}
	return fmt.Sprintf("controller returned error %d (%s)", e.Code, cmdErrorString(e.Code))
}

func isControllerErrcode(err error, code int) bool {
	var ce *ControllerError
	return errors.As(err, &ce) && ce.Code == code
}

// Manual Table 2-1 field order; degrees, mm and percent.
type moveJParams struct {
	Joints [6]float64

	// desc_pos: the controller rejects it (errcode 154) unless it is the FK of Joints; fill it from getForwardKin.
	Pose [6]float64

	ToolNum      int
	WorkPieceNum int

	SpeedPercent float64
	// Reserved by the vendor ("not yet open"); every caller sends 0.
	AccelPercent float64
	OverridePct  int // ovl: global speed scale, 0..100

	ExAxisPos [4]float64

	// -1 stops at this waypoint; 0..500 is a blend time in ms.
	BlendT float64

	OffsetFlag uint8
	Offset     [6]float64
}

func formatMoveJ(p moveJParams) string {
	return fmt.Sprintf(
		"MoveJ(%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"+
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"+
			"%d,%d,"+
			"%.4f,%.4f,%d,"+
			"%.4f,%.4f,%.4f,%.4f,"+
			"%.4f,%d,"+
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f)",
		p.Joints[0], p.Joints[1], p.Joints[2], p.Joints[3], p.Joints[4], p.Joints[5],
		p.Pose[0], p.Pose[1], p.Pose[2], p.Pose[3], p.Pose[4], p.Pose[5],
		p.ToolNum, p.WorkPieceNum,
		p.SpeedPercent, p.AccelPercent, p.OverridePct,
		p.ExAxisPos[0], p.ExAxisPos[1], p.ExAxisPos[2], p.ExAxisPos[3],
		p.BlendT, p.OffsetFlag,
		p.Offset[0], p.Offset[1], p.Offset[2], p.Offset[3], p.Offset[4], p.Offset[5],
	)
}

// MoveJ acks once queued, before the motion finishes; callers poll statusFrame.MotionDone.
func (c *commandClient) moveJ(ctx context.Context, p moveJParams) error {
	c.logger.Debugw("moveJ: params", "joints_deg", p.Joints, "pose", p.Pose,
		"tool_num", p.ToolNum, "workpiece_num", p.WorkPieceNum,
		"speed_pct", p.SpeedPercent, "accel_pct", p.AccelPercent, "ovl_pct", p.OverridePct,
		"blend_t", p.BlendT, "offset_flag", p.OffsetFlag)
	resp, err := c.send(ctx, cmdIDMoveJ, formatMoveJ(p))
	if err != nil {
		c.logger.Debugw("moveJ: send failed", "err", err)
		return err
	}
	err = parseErrcode(resp)
	c.logger.Debugw("moveJ: result", "resp", resp, "err", err)
	return err
}

func (c *commandClient) getForwardKin(ctx context.Context, jointsDeg [6]float64) ([6]float64, error) {
	data := fmt.Sprintf("GetForwardKin(%.4f,%.4f,%.4f,%.4f,%.4f,%.4f)",
		jointsDeg[0], jointsDeg[1], jointsDeg[2], jointsDeg[3], jointsDeg[4], jointsDeg[5])
	c.logger.Debugw("getForwardKin: request", "joints_deg", jointsDeg)
	resp, err := c.send(ctx, cmdIDGetForwardKin, data)
	if err != nil {
		c.logger.Debugw("getForwardKin: send failed", "err", err)
		return [6]float64{}, err
	}
	pose, err := parsePose6(resp)
	c.logger.Debugw("getForwardKin: result", "resp", resp, "pose", pose, "err", err)
	return pose, err
}

func parsePose6(data string) ([6]float64, error) {
	parts := strings.Split(strings.TrimSpace(data), ",")
	if len(parts) != 6 {
		return [6]float64{}, fmt.Errorf("expected 6 comma-separated values in pose response, got %d: %q", len(parts), data)
	}
	var pose [6]float64
	for i, p := range parts {
		v, err := strconv.ParseFloat(strings.TrimSpace(p), 64)
		if err != nil {
			return [6]float64{}, fmt.Errorf("non-numeric value %q in pose response %q: %w", p, data, err)
		}
		pose[i] = v
	}
	return pose, nil
}

func (c *commandClient) getToolCoordWithID(ctx context.Context, toolNum int) ([6]float64, error) {
	data := fmt.Sprintf("GetToolCoordWithID(%d)", toolNum)
	c.logger.Debugw("getToolCoordWithID: request", "tool_num", toolNum)
	resp, err := c.send(ctx, cmdIDGetToolCoordWithID, data)
	if err != nil {
		c.logger.Debugw("getToolCoordWithID: send failed", "err", err)
		return [6]float64{}, err
	}
	coord, err := parsePose6(resp)
	c.logger.Debugw("getToolCoordWithID: result", "resp", resp, "coord", coord, "err", err)
	return coord, err
}

// The id argument reuses toolNum; callers only select among tool slots 0-14.
func formatSetToolCoord(toolNum int, coord [6]float64, toolType, install, loadNo int) string {
	return fmt.Sprintf("SetToolCoord(%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d)",
		toolNum, coord[0], coord[1], coord[2], coord[3], coord[4], coord[5], toolType, install, toolNum, loadNo)
}

// Also makes toolNum the active tool, which can silently diverge from a command's own toolNum field.
func (c *commandClient) setToolCoord(ctx context.Context, toolNum int, coord [6]float64, toolType, install, loadNo int) error {
	data := formatSetToolCoord(toolNum, coord, toolType, install, loadNo)
	c.logger.Debugw("setToolCoord: request", "tool_num", toolNum, "coord", coord)
	resp, err := c.send(ctx, cmdIDSetToolCoord, data)
	if err != nil {
		c.logger.Debugw("setToolCoord: send failed", "err", err)
		return err
	}
	err = parseErrcode(resp)
	c.logger.Debugw("setToolCoord: result", "resp", resp, "err", err)
	return err
}

func (c *commandClient) setAnticollision(ctx context.Context, level int) error {
	resp, err := c.send(ctx, cmdIDSetAnticollision, formatSetAnticollision(level))
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

// Mode 0 is levels, not percentages; the trailing 1 saves them to the controller's config file.
func formatSetAnticollision(level int) string {
	return fmt.Sprintf("SetAnticollision(0,{%[1]d,%[1]d,%[1]d,%[1]d,%[1]d,%[1]d},1)", level)
}

// Manual Table 2-6 field order.
type moveLParams struct {
	Joints [6]float64 // degrees; IK seed/branch for Pose
	Pose   [6]float64

	ToolNum      int
	WorkPieceNum int

	SpeedPercent float64
	AccelPercent float64
	OverridePct  int

	// -1 stops at the target; 0..1000 is a blend radius in mm.
	BlendR float64
	// 0 internal, 1 corner-point transition; ignored when BlendR is -1.
	BlendMode uint8

	ExAxisPos [4]float64

	SearchFlag uint8 // welding-wire search

	// 0 none, 1 workpiece, 2 tool, 3 base coordinate system.
	OffsetFlag uint8
	Offset     [6]float64

	OAcc       float64 // acceleration scaling factor for the offset motion
	VelAccMode uint8   // 0 percentage, 1 physical units (mm/s, mm/s^2)
}

func formatMoveL(p moveLParams) string {
	return fmt.Sprintf(
		"MoveL(%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"+
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"+
			"%d,%d,"+
			"%.4f,%.4f,%d,"+
			"%.4f,%d,"+
			"%.4f,%.4f,%.4f,%.4f,"+
			"%d,%d,"+
			"%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"+
			"%.4f,%d)",
		p.Joints[0], p.Joints[1], p.Joints[2], p.Joints[3], p.Joints[4], p.Joints[5],
		p.Pose[0], p.Pose[1], p.Pose[2], p.Pose[3], p.Pose[4], p.Pose[5],
		p.ToolNum, p.WorkPieceNum,
		p.SpeedPercent, p.AccelPercent, p.OverridePct,
		p.BlendR, p.BlendMode,
		p.ExAxisPos[0], p.ExAxisPos[1], p.ExAxisPos[2], p.ExAxisPos[3],
		p.SearchFlag, p.OffsetFlag,
		p.Offset[0], p.Offset[1], p.Offset[2], p.Offset[3], p.Offset[4], p.Offset[5],
		p.OAcc, p.VelAccMode,
	)
}

// Unlike MoveJ, MoveL acks only after the physical motion finishes, so ctx must cover the whole motion.
func (c *commandClient) moveL(ctx context.Context, p moveLParams) error {
	c.logger.Debugw("moveL: params", "joints_deg", p.Joints, "pose", p.Pose,
		"tool_num", p.ToolNum, "workpiece_num", p.WorkPieceNum,
		"speed_pct", p.SpeedPercent, "accel_pct", p.AccelPercent, "ovl_pct", p.OverridePct,
		"blend_r", p.BlendR, "offset_flag", p.OffsetFlag, "offset", p.Offset)
	resp, err := c.send(ctx, cmdIDMoveL, formatMoveL(p))
	if err != nil {
		c.logger.Debugw("moveL: send failed", "err", err)
		return err
	}
	err = parseErrcode(resp)
	c.logger.Debugw("moveL: result", "resp", resp, "err", err)
	return err
}

func axisOffset(axis string, degrees float64) (dtRx, dtRy, dtRz float64, err error) {
	switch strings.ToLower(axis) {
	case "x":
		return degrees, 0, 0, nil
	case "y":
		return 0, degrees, 0, nil
	case "z":
		return 0, 0, degrees, nil
	default:
		return 0, 0, 0, fmt.Errorf(`axis must be "x", "y", or "z", got %q`, axis)
	}
}

func (c *commandClient) stop(ctx context.Context) error {
	c.logger.Debugw("stop: sending STOP")
	// Its own deadline, so a cancelled caller can't keep STOP from going out.
	ctx, cancel := context.WithTimeout(context.WithoutCancel(ctx), stopAckTimeout)
	defer cancel()
	// Held across both attempts so a queued command can't go out between them.
	if err := c.reqSem.Acquire(ctx, 1); err != nil {
		return err
	}
	defer c.reqSem.Release(1)
	resp, err := c.sendLocked(ctx, cmdIDStop, "STOP")
	if errors.Is(err, errConnDropped) && ctx.Err() == nil {
		c.logger.Warnw("STOP failed on a dead connection; retrying on a fresh one", "err", err)
		resp, err = c.sendLocked(ctx, cmdIDStop, "STOP")
	}
	if err != nil {
		c.logger.Debugw("stop: send failed", "err", err)
		return err
	}
	err = parseErrcode(resp)
	c.logger.Debugw("stop: result", "resp", resp, "err", err)
	return err
}

// formatServoJ fills ServoJ's external-axis, acc, vel, filterTime and posGain
// fields with zeros; the manual marks acc/vel/filterTime/posGain unavailable.
func formatServoJ(jointsDeg [6]float64, interval time.Duration) string {
	return fmt.Sprintf("ServoJ(%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,0.000,0.000,0.000,0.000,0,0,%.4f,0,0)",
		jointsDeg[0], jointsDeg[1], jointsDeg[2], jointsDeg[3], jointsDeg[4], jointsDeg[5], interval.Seconds())
}

// servoJ sends one ServoJ setpoint (manual §2.5, CMD_ID 376), which the arm
// reaches over interval.
func (c *commandClient) servoJ(ctx context.Context, jointsDeg [6]float64, interval time.Duration) error {
	resp, err := c.send(ctx, cmdIDServoJ, formatServoJ(jointsDeg, interval))
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

// Only records the gripper model; the end-tool RS-485 bus must still be enabled once in the WebApp or pendant.
func (c *commandClient) setGripperConfig(ctx context.Context, company, device, softwareVersion, bus int) error {
	data := fmt.Sprintf("SetGripperConfig(%d,%d,%d,%d)", company, device, softwareVersion, bus)
	resp, err := c.send(ctx, cmdIDSetGripperConfig, data)
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

type gripperConfig struct {
	Company         int
	Device          int
	SoftwareVersion int

	// Hardware returns Bus as a 4th value that Table 7-1-2's return list omits, so it is optional.
	Bus    int
	HasBus bool
}

func (c *commandClient) getGripperConfig(ctx context.Context) (gripperConfig, error) {
	resp, err := c.send(ctx, cmdIDGetGripperConfig, "GetGripperConfig()")
	if err != nil {
		return gripperConfig{}, err
	}
	vals, err := parseIntList(resp)
	if err != nil {
		return gripperConfig{}, fmt.Errorf("GetGripperConfig: %w", err)
	}
	if len(vals) < 3 {
		return gripperConfig{}, fmt.Errorf("GetGripperConfig: expected at least 3 values, got %d: %q", len(vals), resp)
	}
	conf := gripperConfig{Company: vals[0], Device: vals[1], SoftwareVersion: vals[2]}
	if len(vals) >= 4 {
		conf.Bus, conf.HasBus = vals[3], true
	}
	return conf, nil
}

// action: 0 reset, 1 activate. Activation is a multi-second homing motion that must finish before a move.
func (c *commandClient) actGripper(ctx context.Context, index, action int) error {
	data := fmt.Sprintf("ActGripper(%d,%d)", index, action)
	resp, err := c.send(ctx, cmdIDActGripper, data)
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

func (c *commandClient) setEmergencyStopParam(ctx context.Context, mode, timeLimitMs, distLimitMm int) error {
	resp, err := c.send(ctx, cmdIDSetEmergencyStopParam, formatSetEmergencyStopParam(mode, timeLimitMs, distLimitMm))
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

func formatSetEmergencyStopParam(mode, timeLimitMs, distLimitMm int) string {
	return fmt.Sprintf("SetEmergencyStopParam(%d,%d,%d)", mode, timeLimitMs, distLimitMm)
}

func (c *commandClient) setEStopAutoEnable(ctx context.Context, on bool) error {
	resp, err := c.send(ctx, cmdIDSetEStopAutoEnable, formatSetEStopAutoEnable(on))
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

func formatSetEStopAutoEnable(on bool) string {
	if on {
		return "SetEStopAutoEnable(1)"
	}
	return "SetEStopAutoEnable(0)"
}

func (c *commandClient) dragTeachSwitch(ctx context.Context, on bool) error {
	state := 0
	if on {
		state = 1
	}
	data := fmt.Sprintf("DragTeachSwitch(%d)", state)
	resp, err := c.send(ctx, cmdIDDragTeachSwitch, data)
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

// Manual Table 7-1-4 field order.
type moveGripperParams struct {
	Index    int
	Pos      int // position percentage, 0-100
	Vel      int // speed percentage, 0-100
	Force    int // torque percentage, 0-100
	MaxTime  int // max wait, 0-30000 ms
	Block    int // 0 = block, 1 = non-block
	Type     int // 0 = parallel, 1 = rotary
	RotNum   float64
	RotSpeed int
	RotTorq  int
}

func formatMoveGripper(p moveGripperParams) string {
	return fmt.Sprintf("MoveGripper(%d,%d,%d,%d,%d,%d,%d,%g,%d,%d)",
		p.Index, p.Pos, p.Vel, p.Force, p.MaxTime, p.Block, p.Type, p.RotNum, p.RotSpeed, p.RotTorq)
}

// With Block=0 the controller doesn't ack until the fingers stop, so ctx must cover the motion.
func (c *commandClient) moveGripper(ctx context.Context, p moveGripperParams) error {
	resp, err := c.send(ctx, cmdIDMoveGripper, formatMoveGripper(p))
	if err != nil {
		return err
	}
	return parseErrcode(resp)
}

func (c *commandClient) getRobotErrorCode(ctx context.Context) (mainCode, subCode int, err error) {
	resp, err := c.send(ctx, cmdIDGetRobotErrorCode, "GetRobotErrorCode()")
	if err != nil {
		return 0, 0, err
	}
	vals, err := parseIntList(resp)
	if err != nil {
		return 0, 0, fmt.Errorf("GetRobotErrorCode: %w", err)
	}
	if len(vals) < 2 {
		return 0, 0, fmt.Errorf("GetRobotErrorCode: expected 2 values, got %d: %q", len(vals), resp)
	}
	return vals[0], vals[1], nil
}

// The manual shows both "0,0" (GetRobotErrorCode) and "30 00 00 00" (GetGripperConfig) separators.
func parseIntList(data string) ([]int, error) {
	fields := strings.FieldsFunc(strings.TrimSpace(data), func(r rune) bool {
		return r == ',' || r == ' ' || r == '\t'
	})
	out := make([]int, 0, len(fields))
	for _, f := range fields {
		v, err := strconv.Atoi(f)
		if err != nil {
			return nil, fmt.Errorf("non-numeric value %q in response %q: %w", f, data, err)
		}
		out = append(out, v)
	}
	return out, nil
}
