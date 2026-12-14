package viamfairino

import (
	"context"
	"errors"
	"fmt"
	"slices"
	"time"

	"go.viam.com/utils"
)

const (
	defaultLatencyCount = 2500 // 20 s at the streaming rate, about one sanding work step
	maxLatencyCount     = 15000
)

// measureCommandLatency times controller replies on the streaming schedule without moving the arm.
// Where MoveThroughJointPositionsStreamed sends a ServoJ every maxServoInterval, each after the
// previous reply, this sends GetForwardKin, a query that only computes a pose.
func (s *fairinoArm) measureCommandLatency(ctx context.Context, count int) (map[string]interface{}, error) {
	// Sharing the command port with a move would delay the move's commands.
	if s.opMgr.OpRunning() || s.moveToPosOps.OpRunning() {
		return nil, errors.New("measure_command_latency: the arm is busy with a move")
	}
	fr, err := s.latestFrame(ctx)
	if err != nil {
		return nil, err
	}

	replies := make([]time.Duration, 0, count)
	var total, maxLate time.Duration
	var slow, slowRun, longestSlowRun, overLate int
	start := time.Now()
	for k := 0; k < count; k++ {
		sendAt := start.Add(time.Duration(k) * maxServoInterval)
		if !utils.SelectContextOrWait(ctx, time.Until(sendAt)) {
			return nil, ctx.Err()
		}
		late := time.Since(sendAt)
		maxLate = max(maxLate, late)
		if late > maxStreamLate {
			overLate++
		}
		sent := time.Now()
		if _, err := s.cmd.getForwardKin(ctx, fr.JointDegs); err != nil {
			return nil, fmt.Errorf("GetForwardKin %d/%d: %w", k+1, count, err)
		}
		reply := time.Since(sent)
		replies = append(replies, reply)
		total += reply
		if reply > maxServoInterval {
			slow++
			slowRun++
			longestSlowRun = max(longestSlowRun, slowRun)
		} else {
			slowRun = 0
		}
	}

	slices.Sort(replies)
	ms := func(d time.Duration) float64 { return float64(d) / float64(time.Millisecond) }
	pct := func(p float64) float64 { return ms(replies[int(p*float64(len(replies)-1))]) }
	return map[string]interface{}{
		"count":                       float64(count),
		"mean_reply_ms":               ms(total / time.Duration(count)),
		"p50_reply_ms":                pct(0.5),
		"p90_reply_ms":                pct(0.9),
		"p99_reply_ms":                pct(0.99),
		"max_reply_ms":                ms(replies[len(replies)-1]),
		"replies_slower_than_8ms":     float64(slow),
		"longest_run_slower_than_8ms": float64(longestSlowRun),
		"max_late_ms":                 ms(maxLate),
		"sends_over_16ms_late":        float64(overLate),
	}, nil
}
