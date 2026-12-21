package realman

import (
	"bufio"
	"encoding/json"
	"net"
	"strconv"
	"sync"
	"testing"
	"time"
)

// fakeRM65 is a RealMan controller over localhost TCP: enough of the JSON protocol for the module,
// with knobs for the failures that matter. Go port of the fake in b2atoms/robots tests/test_realman.py.
type fakeRM65 struct {
	t  *testing.T
	ln net.Listener

	mu         sync.Mutex
	joints     []int64 // 0.001 deg
	power      int
	armErr     int
	sysErr     int
	errFlag    []int
	brake      []int
	moveTime   time.Duration // how long a movej runs
	slowStopOK bool          // false: set_arm_slow_stop answers arm_slow_stop=false
	dropMovej  bool          // close the connection when a movej arrives, before acking
	ackNoCmd   bool          // ack movej as {"receive_state":true}, without "command"
	noAck      bool          // never ack a movej (the trajectory end still follows)
	junkFirst  bool          // send a non-JSON line before every reply
	commands   []string      // every command received, in order
	lastV      int
	moving     chan struct{}             // closed to end the running move early (a stop)
	tools      map[string]map[string]any // tool frames by name: pose, payload, position (wire units)
	curTool    string
}

func newFake(t *testing.T) *fakeRM65 {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	f := &fakeRM65{
		t: t, ln: ln, joints: make([]int64, 6), power: 1, errFlag: make([]int, 6), brake: make([]int, 6),
		moveTime: 50 * time.Millisecond, slowStopOK: true,
	}
	go f.accept()
	t.Cleanup(func() { ln.Close() })
	return f
}

func (f *fakeRM65) port() int { return f.ln.Addr().(*net.TCPAddr).Port }

func (f *fakeRM65) count(cmd string) int {
	f.mu.Lock()
	defer f.mu.Unlock()
	n := 0
	for _, c := range f.commands {
		if c == cmd {
			n++
		}
	}
	return n
}

func (f *fakeRM65) accept() {
	for {
		c, err := f.ln.Accept()
		if err != nil {
			return
		}
		go f.serve(c)
	}
}

func (f *fakeRM65) serve(c net.Conn) {
	defer c.Close()
	var wmu sync.Mutex
	write := func(m map[string]any) {
		b, _ := json.Marshal(m)
		wmu.Lock()
		defer wmu.Unlock()
		c.Write(append(b, '\r', '\n')) //nolint:errcheck
	}
	sc := bufio.NewScanner(c)
	for sc.Scan() {
		var req map[string]any
		if err := json.Unmarshal(sc.Bytes(), &req); err != nil {
			continue
		}
		cmd, _ := req["command"].(string)
		f.mu.Lock()
		f.commands = append(f.commands, cmd)
		junk := f.junkFirst
		f.mu.Unlock()
		if junk {
			wmu.Lock()
			c.Write([]byte("not json\r\n")) //nolint:errcheck
			wmu.Unlock()
		}
		switch cmd {
		case "get_arm_power_state":
			f.mu.Lock()
			write(map[string]any{"state": "arm_power_state", "power_state": f.power})
			f.mu.Unlock()
		case "get_current_arm_state":
			f.mu.Lock()
			write(map[string]any{"state": "current_arm_state", "arm_state": map[string]any{
				"joint": f.joints, "pose": []int{0, 0, 879000, 0, 0, 0}, "arm_err": f.armErr, "sys_err": f.sysErr,
			}})
			f.mu.Unlock()
		case "get_joint_err_flag":
			f.mu.Lock()
			write(map[string]any{"state": "joint_err_flag", "err_flag": f.errFlag, "brake_state": f.brake})
			f.mu.Unlock()
		case "get_joint_max_speed":
			write(map[string]any{"state": "joint_max_speed", "joint_speed": []int{30000, 30000, 37500, 37500, 37500, 37500}})
		case "get_arm_software_info":
			write(map[string]any{"command": "arm_software_info", "Product_version": "RM65-6FI"})
		case "clear_system_err":
			f.mu.Lock()
			f.armErr, f.sysErr = 0, 0
			f.mu.Unlock()
			write(map[string]any{"command": "clear_system_err", "clear_state": true})
		case "movej":
			f.mu.Lock()
			if f.dropMovej {
				f.mu.Unlock()
				return
			}
			var target []int64
			for _, v := range req["joint"].([]any) {
				target = append(target, int64(v.(float64)))
			}
			v, _ := req["v"].(float64)
			f.lastV = int(v)
			stop := make(chan struct{})
			f.moving = stop
			d := f.moveTime
			f.mu.Unlock()
			f.mu.Lock()
			noAck, noCmd := f.noAck, f.ackNoCmd
			f.mu.Unlock()
			if !noAck {
				ack := map[string]any{"command": "movej", "receive_state": true}
				if noCmd {
					delete(ack, "command")
				}
				write(ack)
			}
			go func() {
				ok := true
				select {
				case <-time.After(d):
					f.mu.Lock()
					f.joints = target
					f.mu.Unlock()
				case <-stop:
					ok = false
				}
				write(map[string]any{"state": "current_trajectory_state", "trajectory_state": ok, "device": 0})
			}()
		case "set_arm_slow_stop":
			f.mu.Lock()
			ok := f.slowStopOK
			if ok {
				f.endMove()
			}
			f.mu.Unlock()
			write(map[string]any{"command": "set_arm_slow_stop", "arm_slow_stop": ok})
		case "set_manual_tool_frame", "update_tool_frame":
			f.mu.Lock()
			if f.tools == nil {
				f.tools = map[string]map[string]any{}
			}
			name, _ := req["tool_name"].(string)
			_, exists := f.tools[name]
			okNew := cmd == "set_manual_tool_frame" && !exists
			okUpd := cmd == "update_tool_frame" && exists
			if okNew || okUpd {
				f.tools[name] = map[string]any{"pose": req["tool_pose"], "payload": req["payload"], "position": req["position"]}
			}
			f.mu.Unlock()
			if cmd == "set_manual_tool_frame" {
				write(map[string]any{"command": cmd, "manual_tool_frame": okNew})
			} else {
				write(map[string]any{"command": cmd, "update_state": okUpd})
			}
		case "set_change_tool_frame":
			f.mu.Lock()
			name, _ := req["tool_name"].(string)
			_, ok := f.tools[name]
			if ok {
				f.curTool = name
			}
			f.mu.Unlock()
			write(map[string]any{"command": cmd, "change_tool_frame": ok})
		case "get_current_tool_frame":
			f.mu.Lock()
			r := map[string]any{"state": "current_tool_frame", "tool_name": "Arm_Tip", "pose": []int{0, 0, 0, 0, 0, 0}, "payload": 0, "position": []int{0, 0, 0}}
			if t, ok := f.tools[f.curTool]; ok {
				r = map[string]any{"state": "current_tool_frame", "tool_name": f.curTool, "pose": t["pose"], "payload": t["payload"], "position": t["position"]}
			}
			f.mu.Unlock()
			write(r)
		case "set_arm_stop":
			f.mu.Lock()
			f.endMove()
			f.mu.Unlock()
			write(map[string]any{"command": "set_arm_stop", "arm_stop": true})
		default:
			write(map[string]any{"command": cmd, "error": "unknown command " + strconv.Quote(cmd)})
		}
	}
}

// endMove ends the running move early. Caller holds f.mu.
func (f *fakeRM65) endMove() {
	if f.moving != nil {
		select {
		case <-f.moving:
		default:
			close(f.moving)
		}
	}
}
