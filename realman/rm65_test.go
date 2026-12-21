package realman

import (
	"context"
	"errors"
	"fmt"
	"math"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
)

func newTestArm(t *testing.T, f *fakeRM65, cfg *Config) *rm65 {
	t.Helper()
	if cfg == nil {
		cfg = &Config{}
	}
	cfg.Host, cfg.Port = "127.0.0.1", f.port()
	if cfg.ReplyTimeoutSecs == 0 {
		cfg.ReplyTimeoutSecs = 0.5
	}
	a, err := newRM65(context.Background(), arm.Named("rm65"), cfg, nil, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { a.Close(context.Background()) })
	return a
}

func deg(ds ...float64) []referenceframe.Input {
	out := make([]referenceframe.Input, len(ds))
	for i, d := range ds {
		out[i] = d * math.Pi / 180
	}
	return out
}

func TestJointPositionsConvertMilliDegrees(t *testing.T) {
	f := newFake(t)
	f.joints = []int64{273, -157, 189, -280, 4042, 71}
	a := newTestArm(t, f, nil)
	got, err := a.JointPositions(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	for i, want := range []float64{0.273, -0.157, 0.189, -0.28, 4.042, 0.071} {
		if math.Abs(got[i]*180/math.Pi-want) > 1e-9 {
			t.Errorf("joint %d = %v deg, want %v", i+1, got[i]*180/math.Pi, want)
		}
	}
}

func TestStartRefusesUnpoweredArm(t *testing.T) {
	f := newFake(t)
	f.power = 0
	_, err := newRM65(context.Background(), arm.Named("rm65"), &Config{Host: "127.0.0.1", Port: f.port()}, nil, logging.NewTestLogger(t))
	if err == nil || !strings.Contains(err.Error(), "not powered") {
		t.Fatalf("want a not-powered error, got %v", err)
	}
}

func TestMoveSendsMovejAndWaits(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, &Config{SpeedDegsPerSec: 20})
	if err := a.MoveToJointPositions(context.Background(), deg(10, 0, 0, 0, 0, 0), nil); err != nil {
		t.Fatal(err)
	}
	if f.joints[0] != 10000 {
		t.Errorf("fake joint 1 = %d mdeg, want 10000", f.joints[0])
	}
	// 20 deg/s against the fastest joint's 225 deg/s, rounded down.
	if f.lastV != 8 {
		t.Errorf("movej v = %d, want 8", f.lastV)
	}
	if moving, _ := a.IsMoving(context.Background()); moving {
		t.Error("IsMoving after the move finished")
	}
}

func TestMoveThroughSendsEachWaypoint(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	err := a.MoveThroughJointPositions(context.Background(),
		[][]referenceframe.Input{deg(5, 0, 0, 0, 0, 0), deg(5, 5, 0, 0, 0, 0), deg(0, 0, 0, 0, 0, 0)}, nil, nil)
	if err != nil {
		t.Fatal(err)
	}
	if n := f.count("movej"); n != 3 {
		t.Errorf("want 3 movej, got %d", n)
	}
}

func TestJointsReadableDuringMove(t *testing.T) {
	f := newFake(t)
	f.moveTime = 400 * time.Millisecond
	a := newTestArm(t, f, nil)
	errc := make(chan error, 1)
	go func() { errc <- a.MoveToJointPositions(context.Background(), deg(10, 0, 0, 0, 0, 0), nil) }()
	time.Sleep(100 * time.Millisecond)
	if moving, _ := a.IsMoving(context.Background()); !moving {
		t.Error("IsMoving false during a move")
	}
	if _, err := a.JointPositions(context.Background(), nil); err != nil {
		t.Errorf("JointPositions during a move: %v", err)
	}
	if err := <-errc; err != nil {
		t.Fatal(err)
	}
}

func TestFaultsAndBrakesRefuseMotion(t *testing.T) {
	for name, set := range map[string]func(f *fakeRM65){
		"arm_err":     func(f *fakeRM65) { f.armErr = 0x1001 },
		"sys_err":     func(f *fakeRM65) { f.sysErr = 0x2 },
		"joint error": func(f *fakeRM65) { f.errFlag[2] = 0x8 },
		"brake":       func(f *fakeRM65) { f.brake[4] = 1 },
	} {
		t.Run(name, func(t *testing.T) {
			f := newFake(t)
			a := newTestArm(t, f, nil)
			f.mu.Lock()
			set(f)
			f.mu.Unlock()
			err := a.MoveToJointPositions(context.Background(), deg(5, 0, 0, 0, 0, 0), nil)
			var fe *FaultError
			if !errors.As(err, &fe) {
				t.Fatalf("want FaultError, got %v", err)
			}
			if n := f.count("movej"); n != 0 {
				t.Errorf("movej sent despite %s", name)
			}
		})
	}
}

func TestOutOfLimitsRejected(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	if err := a.MoveToJointPositions(context.Background(), deg(0, 140, 0, 0, 0, 0), nil); err == nil {
		t.Fatal("joint 2 to 140 deg (limit 130) was accepted")
	}
	if err := a.MoveToJointPositions(context.Background(), deg(0, 0, 0), nil); err == nil {
		t.Fatal("a 3-joint waypoint was accepted")
	}
	if n := f.count("movej"); n != 0 {
		t.Errorf("movej sent for a rejected target")
	}
}

func TestStopInterruptsMove(t *testing.T) {
	f := newFake(t)
	f.moveTime = 5 * time.Second
	a := newTestArm(t, f, nil)
	errc := make(chan error, 1)
	go func() { errc <- a.MoveToJointPositions(context.Background(), deg(10, 0, 0, 0, 0, 0), nil) }()
	time.Sleep(100 * time.Millisecond)
	start := time.Now()
	if err := a.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	if err := <-errc; err == nil {
		t.Fatal("interrupted move returned no error")
	}
	if d := time.Since(start); d > time.Second {
		t.Errorf("stop took %v", d)
	}
	if f.count("set_arm_slow_stop") == 0 {
		t.Error("no slow stop sent")
	}
	if f.joints[0] != 0 {
		t.Error("the fake finished the move despite the stop")
	}
}

func TestStopFallsBackToQuickStop(t *testing.T) {
	f := newFake(t)
	f.slowStopOK = false
	a := newTestArm(t, f, nil)
	if err := a.Stop(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	if f.count("set_arm_stop") != 1 {
		t.Error("no quick stop after the slow stop was refused")
	}
}

func TestStopAllowedWhileFaulted(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	f.mu.Lock()
	f.armErr = 1
	f.mu.Unlock()
	if err := a.Stop(context.Background(), nil); err != nil {
		t.Fatalf("stop refused on a faulted arm: %v", err)
	}
}

func TestMovejNeverResent(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	f.mu.Lock()
	f.dropMovej = true
	f.mu.Unlock()
	err := a.MoveToJointPositions(context.Background(), deg(5, 0, 0, 0, 0, 0), nil)
	if err == nil {
		t.Fatal("move over a dropped connection succeeded")
	}
	if n := f.count("movej"); n != 1 {
		t.Errorf("movej sent %d times, want exactly 1", n)
	}
	// Queries reconnect, and the failed move was followed by a stop.
	if _, err := a.JointPositions(context.Background(), nil); err != nil {
		t.Errorf("no reconnect after the drop: %v", err)
	}
	if f.count("set_arm_slow_stop") == 0 {
		t.Error("no stop after the failed move")
	}
}

func TestNonJSONLinesSkipped(t *testing.T) {
	f := newFake(t)
	f.junkFirst = true
	a := newTestArm(t, f, nil)
	if _, err := a.JointPositions(context.Background(), nil); err != nil {
		t.Fatal(err)
	}
	if err := a.MoveToJointPositions(context.Background(), deg(1, 0, 0, 0, 0, 0), nil); err != nil {
		t.Fatal(err)
	}
}

func TestMoveTimeoutStopsArm(t *testing.T) {
	f := newFake(t)
	f.moveTime = 5 * time.Second
	a := newTestArm(t, f, &Config{MoveTimeoutSecs: 0.2})
	err := a.MoveToJointPositions(context.Background(), deg(5, 0, 0, 0, 0, 0), nil)
	if err == nil || !strings.Contains(err.Error(), "trajectory end") {
		t.Fatalf("want a trajectory-end timeout, got %v", err)
	}
	if f.count("set_arm_slow_stop") == 0 {
		t.Error("arm not stopped after the timeout")
	}
}

func TestSpeedClampedToCeiling(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, &Config{SpeedDegsPerSec: 20, MaxSpeedDegsPerSec: 30})
	out, err := a.DoCommand(context.Background(), map[string]any{"set_speed": 90.0})
	if err != nil {
		t.Fatal(err)
	}
	if out["set_speed"] != 30.0 {
		t.Errorf("set_speed 90 gave %v, want the 30 ceiling", out["set_speed"])
	}
	// MoveOptions can lower the speed for one move, never raise it.
	if s := a.moveSpeed(&arm.MoveOptions{MaxVelRads: 10 * math.Pi / 180}); math.Abs(s-10) > 1e-9 {
		t.Errorf("MoveOptions 10 deg/s gave %v", s)
	}
	if s := a.moveSpeed(&arm.MoveOptions{MaxVelRads: math.Pi}); s != 30 {
		t.Errorf("MoveOptions 180 deg/s gave %v, want 30", s)
	}
	if _, err := a.DoCommand(context.Background(), map[string]any{"set_speed": -1.0}); err == nil {
		t.Error("negative speed accepted")
	}
}

func TestDoCommandStateAndErrors(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	f.mu.Lock()
	f.sysErr = 3
	f.mu.Unlock()
	out, err := a.DoCommand(context.Background(), map[string]any{"get_state": true, "get_errors": true, "clear_error": true})
	if err != nil {
		t.Fatal(err)
	}
	for _, k := range []string{"get_state", "get_errors", "clear_error"} {
		if _, ok := out[k]; !ok {
			t.Errorf("no %s in %v", k, out)
		}
	}
	if f.sysErr != 0 {
		t.Error("clear_error did not reach the controller")
	}
	if _, err := a.DoCommand(context.Background(), map[string]any{"nope": true}); err == nil {
		t.Error("unknown command accepted")
	}
}

func TestEndPositionIsForwardKinematics(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	p, err := a.EndPosition(context.Background(), nil)
	if err != nil {
		t.Fatal(err)
	}
	if math.Abs(p.Point().Z-879) > 0.5 {
		t.Errorf("EndPosition at zero = %v", p.Point())
	}
}

func TestMoveToPositionNeedsMotionService(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	p, _ := a.EndPosition(context.Background(), nil)
	if err := a.MoveToPosition(context.Background(), p, nil); err == nil || !strings.Contains(err.Error(), "motion service") {
		t.Errorf("want a motion-service error, got %v", err)
	}
}

func TestConfigValidate(t *testing.T) {
	for name, c := range map[string]struct {
		cfg Config
		ok  bool
	}{
		"minimal":           {Config{Host: "192.168.1.18"}, true},
		"no host":           {Config{}, false},
		"speed above max":   {Config{Host: "h", SpeedDegsPerSec: 40, MaxSpeedDegsPerSec: 30}, false},
		"max above joints":  {Config{Host: "h", MaxSpeedDegsPerSec: 300}, false},
		"negative timeout":  {Config{Host: "h", MoveTimeoutSecs: -1}, false},
		"speed raises max":  {Config{Host: "h", SpeedDegsPerSec: 45}, true},
		"named motion":      {Config{Host: "h", Motion: "planner"}, true},
		"port out of range": {Config{Host: "h", Port: 70000}, false},
	} {
		_, _, err := c.cfg.Validate("components.0")
		if (err == nil) != c.ok {
			t.Errorf("%s: err = %v", name, err)
		}
	}
	req, opt, _ := (&Config{Host: "h"}).Validate("p")
	if len(req) != 0 || len(opt) != 1 {
		t.Errorf("default motion should be one optional dep, got req %v opt %v", req, opt)
	}
}

func TestMovejAckWithoutCommandKey(t *testing.T) {
	f := newFake(t)
	f.ackNoCmd = true
	a := newTestArm(t, f, nil)
	if err := a.MoveToJointPositions(context.Background(), deg(5, 0, 0, 0, 0, 0), nil); err != nil {
		t.Fatal(err)
	}
}

func TestNoAckWaitsForTrajectoryEnd(t *testing.T) {
	f := newFake(t)
	f.noAck = true
	f.moveTime = 800 * time.Millisecond // longer than the 0.5 s reply timeout
	a := newTestArm(t, f, nil)
	if err := a.MoveToJointPositions(context.Background(), deg(5, 0, 0, 0, 0, 0), nil); err != nil {
		t.Fatal(err)
	}
	if n := f.count("set_arm_slow_stop") + f.count("set_arm_stop"); n != 0 {
		t.Errorf("%d stops sent for a move that completed", n)
	}
	if n := f.count("movej"); n != 1 {
		t.Errorf("movej sent %d times, want 1", n)
	}
}

func TestNoAckNoEndFailsAtMoveTimeoutAndStops(t *testing.T) {
	f := newFake(t)
	f.noAck = true
	f.moveTime = 5 * time.Second
	a := newTestArm(t, f, &Config{ReplyTimeoutSecs: 0.2, MoveTimeoutSecs: 0.4})
	err := a.MoveToJointPositions(context.Background(), deg(5, 0, 0, 0, 0, 0), nil)
	if err == nil || !strings.Contains(err.Error(), "trajectory end") {
		t.Fatalf("want a trajectory-end timeout, got %v", err)
	}
	if f.count("set_arm_slow_stop") == 0 {
		t.Error("arm not stopped after the move timeout")
	}
}

func TestJointsReadableWhileWaitingWithoutAck(t *testing.T) {
	f := newFake(t)
	f.noAck = true
	f.moveTime = 1200 * time.Millisecond
	a := newTestArm(t, f, nil)
	errc := make(chan error, 1)
	go func() { errc <- a.MoveToJointPositions(context.Background(), deg(10, 0, 0, 0, 0, 0), nil) }()
	time.Sleep(700 * time.Millisecond) // past the reply timeout: the ack wait has given up
	if _, err := a.JointPositions(context.Background(), nil); err != nil {
		t.Errorf("JointPositions while waiting without an ack: %v", err)
	}
	if err := <-errc; err != nil {
		t.Fatal(err)
	}
}

func TestQueryOnlyReadOnlyCommands(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	for _, bad := range []any{"movej", "set_collision_stage", "clear_force_data", "change_tool_frame", 7, ""} {
		if _, err := a.DoCommand(context.Background(), map[string]any{"query": bad}); err == nil {
			t.Errorf("query %v accepted", bad)
		}
	}
	for name := range readOnlyQueries {
		if !strings.HasPrefix(name, "get_") {
			t.Errorf("allow-list has %q, not a get_ command", name)
		}
	}
}

func TestSetToolWritesWireUnitsAndActivates(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	spec := map[string]any{"name": "grip1", "tool_mm": []any{0.0, 0.0, 90.0}, "tool_rad": []any{0.0, 0.0, 0.0},
		"payload_kg": 0.37, "com_mm": []any{-28.0, 7.0, 17.0}}
	for i := 0; i < 2; i++ { // second time: the frame exists, so it is updated
		out, err := a.DoCommand(context.Background(), map[string]any{"set_tool": spec})
		if err != nil {
			t.Fatal(i, err)
		}
		cur := out["set_tool"].(map[string]any)
		if cur["tool_name"] != "grip1" {
			t.Fatalf("active tool %v", cur)
		}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	tool := f.tools["grip1"]
	if fmt.Sprint(tool["pose"]) != "[0 0 90000 0 0 0]" || fmt.Sprint(tool["payload"]) != "370" ||
		fmt.Sprint(tool["position"]) != "[-28000 7000 17000]" {
		t.Errorf("wire values %v", tool)
	}
}

func TestSetToolRefusesBadValues(t *testing.T) {
	f := newFake(t)
	a := newTestArm(t, f, nil)
	good := func() map[string]any {
		return map[string]any{"name": "grip1", "tool_mm": []any{0.0, 0.0, 90.0}, "tool_rad": []any{0.0, 0.0, 0.0},
			"payload_kg": 0.37, "com_mm": []any{0.0, 0.0, 10.0}}
	}
	bad := []func(m map[string]any){
		func(m map[string]any) { m["payload_kg"] = 6.0 },
		func(m map[string]any) { m["payload_kg"] = -0.1 },
		func(m map[string]any) { m["tool_mm"] = []any{0.0, 0.0, 900.0} },
		func(m map[string]any) { m["com_mm"] = []any{0.0, 0.0} },
		func(m map[string]any) { m["name"] = "much_too_long_name" },
		func(m map[string]any) { m["name"] = "" },
		func(m map[string]any) { m["extra"] = 1.0 },
		func(m map[string]any) { m["tool_rad"] = []any{0.0, 4.0, 0.0} },
	}
	for i, mutate := range bad {
		m := good()
		mutate(m)
		if _, err := a.DoCommand(context.Background(), map[string]any{"set_tool": m}); err == nil {
			t.Errorf("case %d accepted: %v", i, m)
		}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	if len(f.tools) != 0 {
		t.Errorf("a refused spec reached the controller: %v", f.tools)
	}
}
