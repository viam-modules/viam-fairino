package viamfairino

import (
	"bytes"
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"net"
	"strconv"
	"sync"
	"time"

	"go.viam.com/rdk/logging"
)

const (
	dialTimeout = 5 * time.Second

	// readDeadline is comfortably above the slowest feedback period (100 ms)
	readDeadline = 200 * time.Millisecond

	reconnectBackoffMin = 200 * time.Millisecond
	reconnectBackoffMax = 5 * time.Second

	maxBufferLen = 64 * 1024
)

type statusClient struct {
	host   string
	port   int
	logger logging.Logger

	mu    sync.RWMutex
	frame statusFrame
	have  bool
	err   error

	cancelFn context.CancelFunc
	doneCh   chan struct{}
}

func newStatusClient(host string, port int, logger logging.Logger) *statusClient {
	return &statusClient{host: host, port: port, logger: logger}
}

func (c *statusClient) start(parent context.Context) {
	ctx, cancel := context.WithCancel(parent)
	c.cancelFn = cancel
	c.doneCh = make(chan struct{})
	go c.run(ctx)
}

func (c *statusClient) stop() {
	if c.cancelFn != nil {
		c.cancelFn()
	}
	if c.doneCh != nil {
		<-c.doneCh
	}
}

func (c *statusClient) latest() (statusFrame, bool, error) {
	c.mu.RLock()
	defer c.mu.RUnlock()
	return c.frame, c.have, c.err
}

func (c *statusClient) waitForFrame(ctx context.Context) (statusFrame, error) {
	deadline := time.Now().Add(2 * time.Second)
	if d, ok := ctx.Deadline(); ok && d.Before(deadline) {
		deadline = d
	}
	for {
		fr, ok, err := c.latest()
		if ok {
			return fr, nil
		}
		if err != nil {
			return statusFrame{}, err
		}
		if !time.Now().Before(deadline) {
			return statusFrame{}, errors.New("timed out waiting for status frame")
		}
		select {
		case <-ctx.Done():
			return statusFrame{}, ctx.Err()
		case <-time.After(20 * time.Millisecond):
		}
	}
}

func (c *statusClient) run(ctx context.Context) {
	defer close(c.doneCh)
	backoff := reconnectBackoffMin

	for ctx.Err() == nil {
		d := net.Dialer{Timeout: dialTimeout}
		conn, err := d.DialContext(ctx, "tcp", net.JoinHostPort(c.host, strconv.Itoa(c.port)))
		if err != nil {
			c.recordError(fmt.Errorf("status port dial: %w", err))
			if !sleepCtx(ctx, backoff) {
				return
			}
			backoff = min(backoff*2, reconnectBackoffMax)
			continue
		}
		backoff = reconnectBackoffMin
		c.readLoop(ctx, conn)
		_ = conn.Close()
	}
}

func (c *statusClient) readLoop(ctx context.Context, conn net.Conn) {
	readBuf := make([]byte, maxFrameDataLen)
	var buffer []byte
	loggedLen := false

	var lastCount uint8
	haveLast := false

	for ctx.Err() == nil {
		_ = conn.SetReadDeadline(time.Now().Add(readDeadline))
		n, err := conn.Read(readBuf)
		if err != nil {
			c.recordError(fmt.Errorf("status read: %w", err))
			return
		}
		buffer = append(buffer, readBuf[:n]...)

		frames, rest := extractFrames(buffer)
		buffer = rest
		if len(buffer) > maxBufferLen {
			c.logger.Warnw("status stream corrupt, dropping reassembly buffer", "bytes", len(buffer))
			buffer = nil
		}

		for _, f := range frames {
			payload := f[frameOverheadLen : len(f)-frameChecksumLen]
			if !loggedLen {
				c.logger.Infow("first status frame received", "payload_len", len(payload))
				loggedLen = true
			}
			fr, ok := parseStatus(payload, f[frameHeaderLen])
			if !ok {
				c.logger.Debugw("status payload too short", "payload_len", len(payload))
				continue
			}
			if expected := lastCount + 1; haveLast && fr.FrameCount != expected {
				c.logger.Debugw("status frame count jumped — frames dropped",
					"expected", expected, "got", fr.FrameCount,
					"missed", uint8(fr.FrameCount-expected))
			}
			lastCount = fr.FrameCount
			haveLast = true
			c.mu.Lock()
			c.frame = fr
			c.have = true
			c.err = nil
			c.mu.Unlock()
		}
	}
}

// Drops the cached frame so callers don't treat the last good one as live state.
func (c *statusClient) recordError(err error) {
	c.mu.Lock()
	c.err = err
	c.have = false
	c.mu.Unlock()
}

func extractFrames(buf []byte) (frames [][]byte, rest []byte) {
	header := []byte{frameHeaderByte, frameHeaderByte}
	for {
		idx := bytes.Index(buf, header)
		if idx == -1 {
			// A trailing 0x5A may be the first half of a header split across reads.
			if len(buf) > 0 && buf[len(buf)-1] == frameHeaderByte {
				return frames, buf[len(buf)-1:]
			}
			return frames, nil
		}
		buf = buf[idx:]
		if len(buf) < frameOverheadLen {
			return frames, buf
		}
		dataLen := int(binary.LittleEndian.Uint16(buf[frameHeaderLen+frameCountLen:]))
		if dataLen > maxFrameDataLen {
			buf = buf[frameHeaderLen:]
			continue
		}
		total := frameOverheadLen + dataLen + frameChecksumLen
		if len(buf) < total {
			return frames, buf
		}
		frame := buf[:total]
		received := binary.LittleEndian.Uint16(frame[total-frameChecksumLen:])
		if received != sumChecksum(frame[:total-frameChecksumLen]) {
			buf = buf[frameHeaderLen:]
			continue
		}
		frames = append(frames, frame)
		buf = buf[total:]
	}
}

// manual Table 2-1, Sum Check
func sumChecksum(data []byte) uint16 {
	var sum uint16
	for _, b := range data {
		sum += uint16(b)
	}
	return sum
}

func sleepCtx(ctx context.Context, d time.Duration) bool {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return false
	case <-t.C:
		return true
	}
}

// Shared per host:port: the status port serves one client at a time, and a closed socket sits in FIN_WAIT_2 blocking reconnects for up to a minute.
var (
	sharedStatusMu      sync.Mutex
	sharedStatusClients = map[string]*sharedStatusEntry{}
)

type sharedStatusEntry struct {
	client *statusClient
	refs   int
}

func acquireStatusClient(ctx context.Context, host string, port int, logger logging.Logger) *statusClient {
	key := net.JoinHostPort(host, strconv.Itoa(port))

	sharedStatusMu.Lock()
	defer sharedStatusMu.Unlock()

	if e, ok := sharedStatusClients[key]; ok {
		e.refs++
		logger.Debugw("reusing shared status client", "addr", key, "refs", e.refs)
		return e.client
	}
	// Outlives the acquiring resource's ctx; releaseStatusClient stops it.
	c := newStatusClient(host, port, logger)
	c.start(context.Background())
	sharedStatusClients[key] = &sharedStatusEntry{client: c, refs: 1}
	logger.Debugw("started shared status client", "addr", key)
	return c
}

func releaseStatusClient(host string, port int) {
	key := net.JoinHostPort(host, strconv.Itoa(port))

	sharedStatusMu.Lock()
	e, ok := sharedStatusClients[key]
	if !ok {
		sharedStatusMu.Unlock()
		return
	}
	e.refs--
	if e.refs > 0 {
		sharedStatusMu.Unlock()
		return
	}
	delete(sharedStatusClients, key)
	sharedStatusMu.Unlock()

	// Stop outside the lock: it waits for the reader goroutine to exit.
	e.client.stop()
}
