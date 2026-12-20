package realman

import (
	"bufio"
	"bytes"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"net"
	"strings"
	"sync"
	"time"
)

// RealMan's controller JSON protocol (3rd-generation controllers, V1.4.6 on our arm): one JSON
// object per line, "\r\n" terminated, over TCP port 8080.
//   https://develop.realman-robotics.com/en/robot/json/motionConfig/  movej, set_arm_stop, set_arm_slow_stop
//   https://develop.realman-robotics.com/en/robot/json/systemConfig/  get_arm_power_state
//
// Port of RealManClient in b2atoms/robots src/b2a_robots/adapters/realman.py, with one change: a
// reader goroutine owns the socket, so a query can be answered while a movej waits for its
// trajectory end, which arrives on the same socket as a `current_trajectory_state` message.

// msg is one decoded message from the controller. Numbers are float64.
type msg map[string]any

// errConnLost is wrapped by every error caused by a dropped connection.
var errConnLost = errors.New("connection to the arm lost")

// conn is one TCP connection and the reader that splits its messages.
type conn struct {
	c       net.Conn
	replies chan msg      // everything that is not a trajectory event
	traj    chan msg      // current_trajectory_state events
	dead    chan struct{} // closed when the reader stops
	err     error         // why it stopped, readable after dead is closed
}

func (cn *conn) read() {
	defer close(cn.dead)
	sc := bufio.NewScanner(cn.c)
	sc.Buffer(make([]byte, 64*1024), 1024*1024)
	for sc.Scan() {
		line := bytes.TrimSpace(sc.Bytes())
		if len(line) == 0 {
			continue
		}
		var m msg
		if err := json.Unmarshal(line, &m); err != nil {
			continue // not a JSON object: skip the line, not the conversation
		}
		ch := cn.replies
		if m["state"] == "current_trajectory_state" {
			ch = cn.traj
		}
		select {
		case ch <- m:
		default: // nobody is listening: drop the oldest so the newest is kept
			select {
			case <-ch:
			default:
			}
			select {
			case ch <- m:
			default:
			}
		}
	}
	cn.err = sc.Err()
	if cn.err == nil {
		cn.err = errors.New("arm closed the connection")
	}
}

// client is the connection to one controller. Requests are serialized: one in flight at a time.
type client struct {
	addr    string
	timeout time.Duration
	warnf   func(format string, args ...any) // optional; set by the arm to log through Viam's logger

	reqMu sync.Mutex // one request (send + its reply) at a time

	connMu sync.Mutex
	cur    *conn
	closed bool
}

func newClient(host string, port int, timeout time.Duration) *client {
	return &client{addr: net.JoinHostPort(host, fmt.Sprint(port)), timeout: timeout}
}

// connection returns the open connection, dialing if there is none or the last one died.
func (cl *client) connection(ctx context.Context) (*conn, error) {
	cl.connMu.Lock()
	defer cl.connMu.Unlock()
	if cl.closed {
		return nil, errors.New("client closed")
	}
	if cl.cur != nil {
		select {
		case <-cl.cur.dead:
			cl.cur.c.Close() //nolint:errcheck
			cl.cur = nil
		default:
			return cl.cur, nil
		}
	}
	d := net.Dialer{Timeout: cl.timeout}
	c, err := d.DialContext(ctx, "tcp", cl.addr)
	if err != nil {
		return nil, fmt.Errorf("cannot reach the arm at %s: %w", cl.addr, err)
	}
	cn := &conn{c: c, replies: make(chan msg, 16), traj: make(chan msg, 4), dead: make(chan struct{})}
	go cn.read()
	cl.cur = cn
	return cn, nil
}

// drop closes cn (if it is still current) so the next request redials.
func (cl *client) drop(cn *conn) {
	cl.connMu.Lock()
	defer cl.connMu.Unlock()
	cn.c.Close() //nolint:errcheck
	if cl.cur == cn {
		cl.cur = nil
	}
}

func (cl *client) Close() error {
	cl.connMu.Lock()
	defer cl.connMu.Unlock()
	cl.closed = true
	if cl.cur != nil {
		err := cl.cur.c.Close()
		cl.cur = nil
		return err
	}
	return nil
}

func drain(ch chan msg) {
	for {
		select {
		case <-ch:
		default:
			return
		}
	}
}

func (cl *client) send(cn *conn, payload map[string]any) error {
	b, err := json.Marshal(payload)
	if err != nil {
		return err
	}
	if err := cn.c.SetWriteDeadline(time.Now().Add(cl.timeout)); err != nil {
		return err
	}
	if _, err := cn.c.Write(append(b, '\r', '\n')); err != nil {
		return fmt.Errorf("%w: %v", errConnLost, err)
	}
	return nil
}

// waitReply waits for the first message on ch that match accepts; others are skipped.
func waitReply(ctx context.Context, cn *conn, ch chan msg, match func(msg) bool, timeout time.Duration, what string) (msg, error) {
	t := time.NewTimer(timeout)
	defer t.Stop()
	for {
		select {
		case m := <-ch:
			if match(m) {
				return m, nil
			}
		case <-cn.dead:
			return nil, fmt.Errorf("%w during %s: %v", errConnLost, what, cn.err)
		case <-t.C:
			return nil, fmt.Errorf("no reply to %s within %v", what, timeout)
		case <-ctx.Done():
			return nil, ctx.Err()
		}
	}
}

// replyTo matches the reply to command. Replies name themselves by `command` or by `state`, with or
// without get_: get_current_arm_state -> state current_arm_state; get_arm_software_info -> command
// arm_software_info; movej -> command movej.
func replyTo(command string) func(msg) bool {
	short := strings.TrimPrefix(command, "get_")
	return func(m msg) bool {
		for _, k := range []string{"command", "state"} {
			if s, ok := m[k].(string); ok && (s == command || s == short) {
				return true
			}
		}
		return false
	}
}

// Request sends one command and returns its reply. Replies already waiting are dropped first: they
// answer an earlier request that timed out, never this one. With retry, a request that fails
// because the connection dropped is sent once more on a new connection; never retry motion.
func (cl *client) Request(ctx context.Context, payload map[string]any, retry bool) (msg, error) {
	cl.reqMu.Lock()
	defer cl.reqMu.Unlock()
	cmd, _ := payload["command"].(string)
	for attempt := 0; ; attempt++ {
		cn, err := cl.connection(ctx)
		if err != nil {
			return nil, err
		}
		drain(cn.replies)
		err = cl.send(cn, payload)
		var reply msg
		if err == nil {
			reply, err = waitReply(ctx, cn, cn.replies, replyTo(cmd), cl.timeout, cmd)
		}
		if err == nil {
			return reply, nil
		}
		if !errors.Is(err, errConnLost) {
			return nil, err
		}
		cl.drop(cn)
		if !retry || attempt > 0 {
			return nil, err
		}
	}
}

// Query sends a get_* command, retrying once on a dropped connection.
func (cl *client) Query(ctx context.Context, command string) (msg, error) {
	return cl.Request(ctx, map[string]any{"command": command}, true)
}

// errNoAck means no movej ack (and no trajectory end) arrived within the reply timeout.
var errNoAck = errors.New("no movej ack")

// MoveJ sends one movej and blocks until the controller reports the trajectory finished. It is
// never resent. The request lock is held only until the controller acknowledges (or the ack wait
// gives up), so queries and stops go through while the arm moves. Firmware V1.4.6 has been seen
// not to ack in a shape we recognise while still moving, so a missing ack is not an error: we keep
// waiting for the trajectory end, up to timeout.
func (cl *client) MoveJ(ctx context.Context, mdeg []int64, v int, timeout time.Duration) error {
	payload := map[string]any{"command": "movej", "joint": mdeg, "v": v, "r": 0}
	// An ack is any reply carrying receive_state, with or without "command":"movej".
	isAck := func(m msg) bool { _, ok := m["receive_state"].(bool); return ok }

	cl.reqMu.Lock()
	cn, err := cl.connection(ctx)
	if err != nil {
		cl.reqMu.Unlock()
		return err
	}
	drain(cn.replies)
	drain(cn.traj) // a trajectory end from an earlier move must not end this one
	if err = cl.send(cn, payload); err == nil {
		var ack msg
		// Already at the target, the controller may skip the ack and report the trajectory end.
		ack, err = waitAckOrEnd(ctx, cn, isAck, cl.timeout)
		if errors.Is(err, errNoAck) {
			if cl.warnf != nil {
				cl.warnf("no movej ack within %v; waiting for the trajectory end", cl.timeout)
			}
			err = nil
		} else if err == nil && ack["state"] == "current_trajectory_state" {
			cl.reqMu.Unlock()
			return trajectoryResult(ack, mdeg)
		}
		if err == nil && ack != nil && ack["receive_state"] != true {
			err = fmt.Errorf("arm rejected movej %v: %v", mdeg, map[string]any(ack))
		}
	}
	cl.reqMu.Unlock()
	if err != nil {
		if errors.Is(err, errConnLost) {
			cl.drop(cn)
		}
		return err
	}

	end, err := waitReply(ctx, cn, cn.traj, func(m msg) bool {
		d, _ := m["device"].(float64) // 0 = the arm (others are the lift, the hand, ...)
		return d == 0
	}, timeout, "movej (trajectory end)")
	if err != nil {
		if errors.Is(err, errConnLost) {
			cl.drop(cn)
		}
		return err
	}
	return trajectoryResult(end, mdeg)
}

func waitAckOrEnd(ctx context.Context, cn *conn, isAck func(msg) bool, timeout time.Duration) (msg, error) {
	t := time.NewTimer(timeout)
	defer t.Stop()
	for {
		select {
		case m := <-cn.replies:
			if isAck(m) {
				return m, nil
			}
		case m := <-cn.traj:
			return m, nil
		case <-cn.dead:
			return nil, fmt.Errorf("%w during movej: %v", errConnLost, cn.err)
		case <-t.C:
			return nil, fmt.Errorf("%w within %v", errNoAck, timeout)
		case <-ctx.Done():
			return nil, ctx.Err()
		}
	}
}

func trajectoryResult(m msg, mdeg []int64) error {
	if m["trajectory_state"] != true {
		return fmt.Errorf("movej %v did not complete: %v", mdeg, map[string]any(m))
	}
	return nil
}
