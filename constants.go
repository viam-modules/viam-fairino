// Status port (8083) per "Robot 8083 Port Status Feedback User Manual" V3.9.7.

package viamfairino

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"math"
	"time"
)

const (
	defaultHost = "192.168.58.2"
	statusPort  = 8083
	commandPort = 8080
)

// Status frame layout, manual Table 2-1.
const (
	frameHeaderByte  = 0x5A
	frameHeaderLen   = 2
	frameCountLen    = 1
	frameDataLenLen  = 2
	frameOverheadLen = frameHeaderLen + frameCountLen + frameDataLenLen
	frameChecksumLen = 2

	// manual's full payload sums to 649 bytes; 4096 leaves generous headroom
	maxFrameDataLen = 4096
)

// Status payload offsets, manual Table 2-2.
const (
	offProgramState  = 0   // uint8
	offErrorCode     = 1   // uint8
	offRobotMode     = 2   // uint8
	offJointPos      = 3   // float64[6], degrees
	offTCPPose       = 51  // float64[6], x,y,z mm + a,b,c deg
	offToolNum       = 99  // int32
	offJointTorque   = 103 // float64[6], N·m
	offProgramName   = 151 // char[20], NUL-padded
	offProgTotalLine = 171 // uint8
	offProgCurLine   = 172 // uint8
	offClDgtOutputH  = 173 // uint8, control-box digital outputs 15–8
	offClDgtOutputL  = 174 // uint8, control-box digital outputs 7–0
	offTlDgtOutputL  = 175 // uint8, tool digital outputs (bits 0–1 only)
	offClDgtInputH   = 176 // uint8, control-box digital inputs 15–8
	offClDgtInputL   = 177 // uint8, control-box digital inputs 7–0
	offTlDgtInputL   = 178 // uint8, tool digital inputs (bits 0–1 only)
	offFTData        = 179 // float64[6], F/T sensor Fx,Fy,Fz N + Tx,Ty,Tz N·m
	offFTActStatus   = 227 // uint8, 0 reset / 1 activated
	offEmergencyStop = 228 // uint8, 1 = e-stopped
	offMotionDone    = 229 // int32, 1 = in place, 0 = not in place

	minStatusPayloadLen = offMotionDone + 4
)

// Table 2-2 rows 41, 56-63; offsets summed from its byte counts (row 49 = 4 x 29-byte Table 2-3 struct).
const (
	offGripperMotionDone = 233 // uint8
	offGripperFaultID    = 390 // uint8, index of the faulted gripper
	offGripperFault      = 391 // uint16
	offGripperActive     = 393 // uint16, 0 = not activated
	offGripperPosition   = 395 // uint8, 0-100%
	offGripperSpeed      = 396 // int8, percent
	offGripperCurrent    = 397 // int8, percent
	offGripperTemp       = 398 // int32
	offGripperVoltage    = 402 // int32

	minGripperPayloadLen = offGripperVoltage + 4
)

// DH-gripper encoding of gripper_motion_done (Table 2-2 row 41); Robotiq and Huiling encode it differently.
const (
	gripperMotionMoving  = 0
	gripperMotionStopped = 1 // stopped, object not clamped
	gripperMotionClamped = 2
	gripperMotionDropped = 3
)

// program_state values (Table 2-2 row 1).
const (
	programStateStop      = 1
	programStateRun       = 2
	programStateSuspended = 3
	programStateDrag      = 4
)

// robot_mode values (Table 2-2 row 3).
const (
	robotModeAuto   = 0
	robotModeManual = 1
	robotModeDrag   = 2
)

var programStateNames = map[uint8]string{
	programStateStop:      "stopped",
	programStateRun:       "running",
	programStateSuspended: "suspended",
	programStateDrag:      "drag",
}

var robotModeNames = map[uint8]string{
	robotModeAuto:   "automatic",
	robotModeManual: "manual",
	robotModeDrag:   "drag",
}

var faultCodeNames = map[uint8]string{
	0:  "no fault",
	1:  "drive failure",
	2:  "soft limit exceeded",
	3:  "collision failure",
	4:  "singular pose",
	5:  "slave error",
	6:  "command point incorrect",
	7:  "IO error",
	8:  "axle device error",
	9:  "file error",
	10: "parameter incorrect",
	11: "extension shaft exceeds soft limit",
	12: "joint configuration warning",
}

// error_code values the controller raises without stopping motion.
var warningCodes = map[uint8]bool{
	12: true, // joint configuration warning
}

func isWarningCode(v uint8) bool { return warningCodes[v] }

func programStateString(v uint8) string {
	if s, ok := programStateNames[v]; ok {
		return s
	}
	return fmt.Sprintf("unknown program state %d", v)
}

func robotModeString(v uint8) string {
	if s, ok := robotModeNames[v]; ok {
		return s
	}
	return fmt.Sprintf("unknown robot mode %d", v)
}

func faultCodeString(v uint8) string {
	if s, ok := faultCodeNames[v]; ok {
		return s
	}
	return fmt.Sprintf("unknown fault code %d", v)
}

type statusFrame struct {
	ProgramState  uint8
	ErrorCode     uint8
	RobotMode     uint8
	JointDegs     [6]float64
	TCPPose       [6]float64 // x,y,z mm + a,b,c deg
	ToolNum       int32
	JointTorques  [6]float64 // N·m
	ProgramName   string
	EmergencyStop bool
	MotionDone    bool

	GripperValid      bool
	GripperMotionDone uint8 // gripperMotion* (DH encoding)
	GripperFaultID    uint8
	GripperFault      uint16
	GripperActive     uint16
	GripperPosition   uint8 // 0-100%
	GripperSpeed      int8
	GripperCurrent    int8
	GripperTemp       int32
	GripperVoltage    int32

	RawPayload []byte

	FrameCount uint8
	ReceivedAt time.Time
}

func parseStatus(payload []byte, frameCount uint8) (statusFrame, bool) {
	if len(payload) < minStatusPayloadLen {
		return statusFrame{}, false
	}
	fr := statusFrame{
		ProgramState:  payload[offProgramState],
		ErrorCode:     payload[offErrorCode],
		RobotMode:     payload[offRobotMode],
		ToolNum:       readI32(payload, offToolNum),
		ProgramName:   readCString(payload[offProgramName : offProgramName+20]),
		EmergencyStop: payload[offEmergencyStop] != 0,
		MotionDone:    readI32(payload, offMotionDone) == 1,
		RawPayload:    append([]byte(nil), payload...),
		FrameCount:    frameCount,
		ReceivedAt:    time.Now(),
	}
	for i := 0; i < 6; i++ {
		fr.JointDegs[i] = readF64(payload, offJointPos+i*8)
		fr.TCPPose[i] = readF64(payload, offTCPPose+i*8)
		fr.JointTorques[i] = readF64(payload, offJointTorque+i*8)
	}
	if len(payload) >= minGripperPayloadLen {
		fr.GripperValid = true
		fr.GripperMotionDone = payload[offGripperMotionDone]
		fr.GripperFaultID = payload[offGripperFaultID]
		fr.GripperFault = readU16(payload, offGripperFault)
		fr.GripperActive = readU16(payload, offGripperActive)
		fr.GripperPosition = payload[offGripperPosition]
		fr.GripperSpeed = int8(payload[offGripperSpeed])
		fr.GripperCurrent = int8(payload[offGripperCurrent])
		fr.GripperTemp = readI32(payload, offGripperTemp)
		fr.GripperVoltage = readI32(payload, offGripperVoltage)
	}
	return fr, true
}

func readF64(buf []byte, off int) float64 {
	return math.Float64frombits(binary.LittleEndian.Uint64(buf[off : off+8]))
}

func readI32(buf []byte, off int) int32 {
	return int32(binary.LittleEndian.Uint32(buf[off : off+4]))
}

func readU16(buf []byte, off int) uint16 {
	return binary.LittleEndian.Uint16(buf[off : off+2])
}

func readCString(buf []byte) string {
	if i := bytes.IndexByte(buf, 0); i >= 0 {
		buf = buf[:i]
	}
	return string(buf)
}

// Command port (8080) per "Collaborative Robot Controller Communication Command Protocol User Manual" V3.9.7.

// Command frame markers, manual Table 1-1-1.
const (
	cmdFrameStart = "/f/b"
	cmdFrameEnd   = "/b/f"
	cmdFieldSep   = "III"
)

const (
	cmdIDMoveJ         = 201 // manual §2.1, Table 2-1
	cmdIDMoveL         = 203 // manual §2.3, Table 2-6
	cmdIDServoJ        = 376 // manual §2.5, Table 2-10
	cmdIDStop          = 102 // manual §2.35, Table 2-48
	cmdIDGetForwardKin = 377 // manual §6.3.24, Table 6-3-24

	cmdIDSetToolCoord       = 316  // manual §5.3.1, Table 5-3-1
	cmdIDSetAnticollision   = 305  // manual §5.4.4, Table 5-4-4
	cmdIDGetToolCoordWithID = 1261 // manual §6.2.7, Table 6-2-7

	cmdIDSetGripperConfig = 226 // §7.1.1, Table 7-1-1
	cmdIDActGripper       = 227 // §7.1.3, Table 7-1-3
	cmdIDMoveGripper      = 228 // §7.1.4, Table 7-1-4
	cmdIDGetGripperConfig = 229 // §7.1.2, Table 7-1-2

	cmdIDGetRobotErrorCode = 1163 // §6.3.16, Table 6-3-16

	// CMD_ID from the vendor SDK's raw frame in fairino-python-sdk testUDP1.py.
	cmdIDGetSoftwareVersion = 905

	// Undocumented, seen on hardware: a failed command is answered with this CMD_ID instead of its own,
	// with DATA like `[string "<command>"]:1: robot errcode:<N>` (N from Table 10-1).
	cmdIDScriptError = 500

	// Undocumented; taken from the WebApp's own traffic. The manual's SetDragMode3Param (§7.2.31)
	// needs joint-torque-sensor calibration (errcode 197) and never switches robot_mode to drag.
	cmdIDDragTeachSwitch = 333

	// Undocumented, like cmdIDDragTeachSwitch; taken from the WebApp's safeset.js.
	cmdIDSetEmergencyStopParam = 840
	cmdIDSetEStopAutoEnable    = 1279
)

// Manual Table 10-1; gaps in the numbering are the manual's own.
var cmdErrorNames = map[int]string{
	0:   "success",
	3:   "the number of parameters is abnormal",
	4:   "the parameter value is abnormal",
	5:   "the tpd timer failed to start",
	6:   "the tpd timer failed to close",
	7:   "the tpd file creation failed",
	8:   "the tpd file does not exist",
	9:   "the tpd file name was not sent successfully",
	10:  "the content of tpd file failed to send",
	11:  "the program is abnormal and parsing stops",
	12:  "the contents of the tpd file are inconsistent",
	13:  "the number of points in the tpd file is abnormal",
	14:  "the instruction execution failed",
	15:  "the number of tpd record points is out of limit",
	16:  "the protocol has already been loaded",
	17:  "the protocol is not loaded",
	18:  "the program is running",
	19:  "the posture sensor communication is abnormal",
	20:  "the tool is not set for welding",
	21:  "the external shaft is not deactivated",
	22:  "the three-point method does not set up the tool",
	23:  "position sensor data acquisition failed",
	24:  "eight-point method: the first four points have too much posture change",
	25:  "calculation failed",
	26:  "eight-point method: not switched to the base coordinate system",
	27:  "eight-point method: the calculation result is abnormal",
	28:  "the results of inverse kinematics calculation are abnormal",
	29:  "ServoJ joint over limit",
	30:  "reset failed, please restart the control box",
	31:  "emergency stop released — please disconnect power and restart the control box",
	32:  "joint over-limit",
	33:  "the external axis is not at zero, so the guide/resolution settings failed",
	34:  "workpiece number error",
	35:  "please switch to workpiece number 0",
	36:  "the file name is too long",
	37:  "tool number error",
	38:  "strange posture",
	39:  "socket name is invalid",
	40:  "speed percentage exceeds limit",
	41:  "the external shaft has not returned to zero",
	42:  "the posture changes too much",
	43:  "the conveyor belt detection switch DI is not configured",
	44:  "the robot's attitude angle is out of limit",
	45:  "the external axis is not activated",
	46:  "the synchronization function requires calibration of the external axis",
	47:  "external driver information configuration failed",
	48:  "external shaft drive information configuration timed out",
	49:  "external shaft error, cannot be enabled",
	50:  "failed to obtain information from the external axis driver",
	51:  "external shaft driver information acquisition timed out",
	52:  "the synchronization function cannot be used for single-step operation",
	59:  "the force/torque sensor is not activated",
	60:  "the force/torque sensor's reference coordinate system has not been switched to the tool",
	61:  "the force/torque sensor is not set to zero",
	62:  "the load of the torque sensor is not set to zero",
	63:  "failed to obtain system time",
	64:  "not added to instruction queue",
	66:  "the midpoint 1 of the circular/spiral instruction is incorrect",
	67:  "the midpoint 2 of the circular/spiral instruction is incorrect",
	68:  "the midpoint 3 of the circular/spiral instruction is incorrect",
	69:  "the midpoint of the arc instruction is incorrect",
	70:  "the target point of the arc instruction is incorrect",
	73:  "claw movement error",
	74:  "the linear command point is incorrect",
	75:  "channel error",
	76:  "waiting for timeout",
	82:  "TPD instruction point error",
	83:  "the TPD directive tool is not compatible with the current tool",
	84:  "weld seam location failed",
	85:  "line directive error",
	90:  "external axis configuration file check failed",
	91:  "the peripheral configuration file version does not match",
	92:  "the peripheral configuration file read failed",
	93:  "the number of spline instruction points is out of limit",
	94:  "the spline instruction point is incorrect",
	95:  "the spline parameters are incorrect",
	96:  "wire positioning failed",
	97:  "the recorded data is empty",
	98:  "the main program is not configured",
	99:  "the security stop has been triggered",
	100: "the job origin has not been configured",
	101: "the robot is not enabled",
	106: "the external shaft is not enabled",
	108: "the starting point of the helix command is incorrect",
	110: "close the drag configuration / impedance callback to enter the interference area",
	111: "please turn off the drag teaching lock-free-degree function",
	112: "the positioning posture cannot be reached",
	114: "the DMP instruction point is incorrect",
	115: "circular motion instruction point error",
	116: "the extended axis peripheral communication driver is not loaded",
	118: "the load weight of the force sensor is incorrect",
	119: "the load center of gravity is wrong under the force sensor",
	120: "the trajectory command point is incorrect",
	121: "the number of trajectory points is 0",
	122: "joint torque exceeds limit",
	123: "please exit drag mode first",
	124: "the extended axis parameters are not configured",
	125: "recovery of welding failed: the original program failed",
	126: "recovery welding failed: unable to obtain the restart arc point",
	127: "restore welding failed: unable to generate restore program",
	128: "not in manual mode / stopped",
	129: "please switch to the new dynamics mode first",
	130: "the point table does not exist",
	133: "please switch to drag mode / force-sensor-assisted drag mode first",
	134: "the force/torque sensor is unloaded",
	135: "the inverse of the force/torque sensor's matrix is abnormal",
	138: "the detection switch DI is not configured",
	139: "please apply the extended axis coordinate system first",
	140: "please activate the current extension axis first",
	143: "the teaching point information does not exist",
	144: "the LUA file does not exist",
	151: "the joint configuration changed",
	152: "the spacing between welding instruction points is too small",
	153: "the spacing between arc instructions is too small",
	154: "the joint command point is incorrect",
	155: "the background program failed to start",
	156: "the background program failed to pause",
	157: "the background program failed to resume",
	158: "the background program deletion failed",
	159: "the number of background programs running exceeds 8",
	160: "the speed profile validation failed",
	161: "load profile validation failed",
	162: "the extended axis in laser tracking cannot move asynchronously",
	163: "the welding procedure contains multiple while statements",
	164: "segment welding information not returned",
	165: "CNC communication error",
	166: "CNC timeout",
	167: "CNC communication connection timed out",
	168: "the number of monitored numeric variables exceeds the limit",
	169: "the number of monitored character variables exceeds the limit",
	170: "workpiece coordinate system not applied",
	171: "all joints must be moved within the soft limit range",
	172: "motion speed cannot be 0",
	173: "acceleration smoothing must be enabled for extended axis blend motion",
	174: "current robot model does not support this function",
	175: "socket not configured",
	176: "socket communication connected",
	177: "socket communication not connected",
	178: "firmware version too high, current software version not supported",
	179: "firmware version too low, current software version not supported",
	180: "G-code file cannot be opened",
	181: "G-code parsing failed",
	182: "given physical speed exceeds limit",
	183: "given physical acceleration exceeds limit",
	184: "external axis enable failed",
	185: "motion stopped by error signal",
	186: "motion stopped by emergency stop signal",
	187: "collision level too low",
	188: "force control and impedance control both enabled",
	189: "kernel upgrade version verification failed",
	190: "kernel version upgrade failed",
	191: "linear rack guide not activated",
	192: "linear rack guide collision detection is only supported for upright installation",
	193: "torque control speed exceeds limit",
	194: "torque control power exceeds limit",
	195: "FR30L base tilt angle must be 0",
	196: "the photoelectric sensor signal has not been triggered",
	197: "the joint torque sensor has not completed zero-point or sensitivity calibration",
	198: "the joint torque sensor exhibits an anomaly",
	199: "error in the interference range set for the multi-interference zone (multiple cubes can only be configured within the specified range)",
	200: "the robot is operating in intermittent mode",
	201: "swinging configuration file check failed",
	202: "interference configuration file check failed",
	203: "end 485 communication error",
	204: "the instruction queue is full; check the instruction sending frequency",
	205: "the endpoint protocol is configured; close it first",
	206: "the adapted devices are configured; clear the current adapted devices first",
	207: "automatic mode safe stop requires three-position enablement with the teaching device",
	208: "the current DI configuration is occupied and cannot be changed",
	209: "not in tracking mode",
	210: "conveyor belt calibration error",
}

func cmdErrorString(code int) string {
	if s, ok := cmdErrorNames[code]; ok {
		return s
	}
	return fmt.Sprintf("unknown error code %d", code)
}
