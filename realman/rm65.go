// Package realman is a Viam arm module for RealMan arms driven by the controller's JSON protocol
// over TCP. Written for the RM65-6FI on controller V1.4.6.
package realman

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sort"
	"strings"
	"sync"
	"time"

	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
)

// RM65Model is the model triplet in the Viam registry.
var RM65Model = resource.NewModel("b2a", "realman", "rm65")

func init() {
	resource.RegisterComponent(arm.API, RM65Model, resource.Registration[arm.Arm, *Config]{
		Constructor: func(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (arm.Arm, error) {
			cfg, err := resource.NativeConfig[*Config](conf)
			if err != nil {
				return nil, err
			}
			ms, err := motionService(deps, cfg)
			if err != nil {
				return nil, err
			}
			return newRM65(ctx, conf.ResourceName(), cfg, ms, logger)
		},
	})
}

func motionService(deps resource.Dependencies, cfg *Config) (motion.Service, error) {
	ms, err := motion.FromProvider(deps, cfg.motionName())
	if err == nil {
		return ms, nil
	}
	if cfg.Motion != "" {
		return nil, fmt.Errorf("motion service %q: %w", cfg.Motion, err)
	}
	return nil, nil // the optional builtin is absent: MoveToPosition reports it when called
}

type rm65 struct {
	resource.Named
	resource.AlwaysRebuild

	logger logging.Logger
	client *client
	model  referenceframe.Model
	motion motion.Service
	opMgr  *operation.SingleOperationManager

	moveTimeout      time.Duration
	maxSpeed         float64 // deg/s, the ceiling
	fastestJointDegs float64 // what movej v=100 means for the fastest joint

	mu    sync.Mutex
	speed float64 // deg/s, the working speed
}

func newRM65(ctx context.Context, name resource.Name, cfg *Config, ms motion.Service, logger logging.Logger) (*rm65, error) {
	model, err := makeModel(name.ShortName(), cfg.speed())
	if err != nil {
		return nil, err
	}
	a := &rm65{
		Named:            name.AsNamed(),
		logger:           logger,
		client:           newClient(cfg.Host, cfg.port(), secs(cfg.replyTimeout())),
		model:            model,
		motion:           ms,
		opMgr:            operation.NewSingleOperationManager(),
		moveTimeout:      secs(cfg.moveTimeout()),
		maxSpeed:         cfg.maxSpeed(),
		fastestJointDegs: defaultJointMaxSpeedDegs,
		speed:            cfg.speed(),
	}
	if err := a.start(ctx); err != nil {
		a.client.Close() //nolint:errcheck
		return nil, err
	}
	return a, nil
}

// start fails now, not on the first move, if the arm is unpowered or cannot report its joints.
func (a *rm65) start(ctx context.Context) error {
	power, err := a.client.Query(ctx, "get_arm_power_state")
	if err != nil {
		return err
	}
	if p, _ := power["power_state"].(float64); p != 1 {
		return fmt.Errorf("the arm is not powered (power_state=%v): power it from the teach pendant, then restart the module",
			power["power_state"])
	}
	if _, err := a.JointPositions(ctx, nil); err != nil {
		return err
	}
	// Joint top speeds come in 0.001 RPM (37500 = 37.5 RPM = 225 deg/s).
	if r, err := a.client.Query(ctx, "get_joint_max_speed"); err == nil {
		if fastest := maxNumber(r["joint_speed"]) / 1000 * 6; fastest > 0 {
			a.fastestJointDegs = fastest
		}
	} else {
		a.logger.Warnf("no joint max speed from the arm (%v); assuming %v deg/s", err, defaultJointMaxSpeedDegs)
	}
	a.client.warnf = a.logger.Warnf
	a.logger.Infof("connected; speed %v deg/s (movej v=%d), ceiling %v deg/s",
		a.speed, speedToV(a.speed, a.fastestJointDegs), a.maxSpeed)
	return nil
}

func secs(s float64) time.Duration { return time.Duration(s * float64(time.Second)) }

// ---- state ----

// armState is the controller's get_current_arm_state: joints in 0.001 deg, pose, error codes.
func (a *rm65) armState(ctx context.Context) (msg, error) {
	r, err := a.client.Query(ctx, "get_current_arm_state")
	if err != nil {
		return nil, err
	}
	st, ok := r["arm_state"].(map[string]any)
	if !ok {
		return nil, fmt.Errorf("unexpected arm state reply: %v", map[string]any(r))
	}
	return st, nil
}

func jointsOf(st msg) ([]referenceframe.Input, error) {
	raw, ok := st["joint"].([]any)
	if !ok || len(raw) != len(jointNames) {
		return nil, fmt.Errorf("arm reported joints %v, expected %d numbers", st["joint"], len(jointNames))
	}
	out := make([]referenceframe.Input, len(raw))
	for i, v := range raw {
		f, ok := v.(float64)
		if !ok {
			return nil, fmt.Errorf("arm reported joints %v, expected %d numbers", st["joint"], len(jointNames))
		}
		out[i] = mdegToRad(f)
	}
	return out, nil
}

// JointPositions reads the joints fresh from the controller every call; never a guessed value.
func (a *rm65) JointPositions(ctx context.Context, extra map[string]any) ([]referenceframe.Input, error) {
	st, err := a.armState(ctx)
	if err != nil {
		return nil, err
	}
	return jointsOf(st)
}

func (a *rm65) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return a.JointPositions(ctx, nil)
}

// EndPosition is forward kinematics on the current joints, in mm, in the arm's base frame.
func (a *rm65) EndPosition(ctx context.Context, extra map[string]any) (spatialmath.Pose, error) {
	joints, err := a.JointPositions(ctx, extra)
	if err != nil {
		return nil, err
	}
	return a.model.Transform(joints)
}

// checkCanMove refuses motion while the arm reports an error or an engaged brake. Port of
// check_can_move in b2atoms/robots src/b2a_robots/adapters/realman.py.
func (a *rm65) checkCanMove(ctx context.Context) error {
	st, err := a.armState(ctx)
	if err != nil {
		return err
	}
	var problems []string
	for _, k := range []string{"arm_err", "sys_err"} {
		if v, _ := st[k].(float64); v != 0 {
			problems = append(problems, fmt.Sprintf("%s=%#x", k, int(v)))
		}
	}
	flags, err := a.client.Query(ctx, "get_joint_err_flag")
	if err != nil {
		return fmt.Errorf("cannot confirm joint errors and brakes, not moving: %w", err)
	}
	errs, ok1 := flags["err_flag"].([]any)
	brakes, ok2 := flags["brake_state"].([]any)
	if !ok1 || !ok2 {
		return fmt.Errorf("cannot confirm joint errors and brakes (reply %v), not moving", map[string]any(flags))
	}
	for i, v := range errs {
		if f, _ := v.(float64); f != 0 {
			problems = append(problems, fmt.Sprintf("joint %d error %#x", i+1, int(f)))
		}
	}
	// 0 = released: what our arm reported with its brakes released (2026-11-27).
	for i, v := range brakes {
		if f, _ := v.(float64); f != 0 {
			problems = append(problems, fmt.Sprintf("joint %d brake engaged (%v)", i+1, f))
		}
	}
	if len(problems) > 0 {
		return &FaultError{Problems: problems}
	}
	return nil
}

// FaultError is returned when the arm reports a fault or an engaged brake: no motion was sent.
type FaultError struct{ Problems []string }

func (e *FaultError) Error() string {
	return "arm not moving: " + strings.Join(e.Problems, "; ") +
		". Clear it on the pendant (or DoCommand clear_error) and check the e-stop."
}

// ---- motion ----

func (a *rm65) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, extra map[string]any) error {
	return a.MoveThroughJointPositions(ctx, [][]referenceframe.Input{positions}, nil, extra)
}

func (a *rm65) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return a.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

// MoveThroughJointPositions sends one movej per waypoint and waits for each to finish. A cancelled
// context (Stop, a newer move, the caller gone) or any failure stops the arm before returning.
func (a *rm65) MoveThroughJointPositions(
	ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, extra map[string]any,
) error {
	ctx, done := a.opMgr.New(ctx)
	defer done()
	if len(positions) == 0 {
		return nil
	}
	for i, p := range positions {
		if len(p) != len(jointNames) {
			return fmt.Errorf("waypoint %d has %d joints, the RM65 has %d", i, len(p), len(jointNames))
		}
		for _, q := range p {
			if math.IsNaN(q) || math.IsInf(q, 0) {
				return fmt.Errorf("waypoint %d is not a number: %v", i, p)
			}
		}
		if err := arm.CheckDesiredJointPositions(ctx, a, p); err != nil {
			return err
		}
	}
	v := speedToV(a.moveSpeed(options), a.fastestJointDegs)
	for _, p := range positions {
		if err := a.checkCanMove(ctx); err != nil {
			return err
		}
		target := make([]int64, len(p))
		for i, q := range p {
			target[i] = radToMdeg(q)
		}
		if err := a.client.MoveJ(ctx, target, v, a.moveTimeout); err != nil {
			a.stopAfter(err)
			return err
		}
	}
	return nil
}

// moveSpeed is the working speed, lowered (never raised) by the move's options, within the ceiling.
func (a *rm65) moveSpeed(options *arm.MoveOptions) float64 {
	a.mu.Lock()
	s := a.speed
	a.mu.Unlock()
	if options != nil && options.MaxVelRads > 0 {
		s = math.Min(s, options.MaxVelRads*180/math.Pi)
	}
	return math.Min(s, a.maxSpeed)
}

// stopAfter stops the arm after a failed or cancelled move, whatever the move's context says.
func (a *rm65) stopAfter(cause error) {
	ctx, cancel := context.WithTimeout(context.Background(), 3*a.client.timeout)
	defer cancel()
	if err := a.sendStop(ctx); err != nil {
		a.logger.Errorw("could not stop the arm after a failed move", "move_error", cause, "stop_error", err)
	}
}

// sendStop: set_arm_slow_stop (decelerate along the trajectory and hold), else set_arm_stop (quick
// stop). Neither commands a position. A soft stop: the e-stop is the real one.
func (a *rm65) sendStop(ctx context.Context) error {
	r, err := a.client.Request(ctx, map[string]any{"command": "set_arm_slow_stop"}, true)
	if err == nil && r["arm_slow_stop"] == true {
		return nil
	}
	r, err = a.client.Request(ctx, map[string]any{"command": "set_arm_stop"}, true)
	if err != nil {
		return err
	}
	if r["arm_stop"] != true {
		return fmt.Errorf("arm did not acknowledge stop: %v", map[string]any(r))
	}
	return nil
}

// Stop cancels any running move (which stops the arm as it ends) and sends a stop. Never refused on
// faults: stopping is always allowed.
func (a *rm65) Stop(ctx context.Context, extra map[string]any) error {
	_, done := a.opMgr.New(ctx)
	defer done()
	if _, ok := ctx.Deadline(); !ok {
		var cancel context.CancelFunc
		ctx, cancel = context.WithTimeout(ctx, 3*a.client.timeout)
		defer cancel()
	}
	return a.sendStop(ctx)
}

func (a *rm65) IsMoving(ctx context.Context) (bool, error) {
	return a.opMgr.OpRunning(), nil
}

// MoveToPosition plans with the motion service, which then moves the arm through joint waypoints.
// Not an operation of its own: the motion service's calls back into this arm are the operation.
func (a *rm65) MoveToPosition(ctx context.Context, pose spatialmath.Pose, extra map[string]any) error {
	if a.motion == nil {
		return errors.New("no motion service: add one (builtin) to the machine to move the RM65 to a pose")
	}
	_, err := a.motion.Move(ctx, motion.MoveReq{
		ComponentName: a.Name().ShortName(),
		Destination:   referenceframe.NewPoseInFrame(a.Name().ShortName()+"_origin", pose),
		Extra:         extra,
	})
	return err
}

// MoveThroughJointPositionsStreamed is not supported: the RM65 runs one planned movej at a time.
func (a *rm65) MoveThroughJointPositionsStreamed(
	ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, extra map[string]any,
) error {
	return errors.New("streamed trajectories are not supported by the RM65 module; use MoveThroughJointPositions")
}

// ---- model ----

func (a *rm65) Kinematics(ctx context.Context) (referenceframe.Model, error) { return a.model, nil }

func (a *rm65) Geometries(ctx context.Context, extra map[string]any) ([]spatialmath.Geometry, error) {
	joints, err := a.JointPositions(ctx, extra)
	if err != nil {
		return nil, err
	}
	g, err := a.model.Geometries(joints)
	if err != nil {
		return nil, err
	}
	return g.Geometries(), nil
}

func (a *rm65) Get3DModels(ctx context.Context, extra map[string]any) (map[string]*commonpb.Mesh, error) {
	return map[string]*commonpb.Mesh{}, nil
}

func (a *rm65) Properties(ctx context.Context, extra map[string]any) (arm.Properties, error) {
	return arm.Properties{SupportManualMode: false, SupportCartesianCommands: true}, nil
}

func (a *rm65) SetManualMode(ctx context.Context, manualMode bool, enabledFor time.Duration, extra map[string]any) error {
	return grpc.UnimplementedError
}

func (a *rm65) ManualMode(ctx context.Context, extra map[string]any) (bool, error) {
	return false, grpc.UnimplementedError
}

// ---- DoCommand ----

// DoCommand handles one or more of:
//
//	{"set_speed": 15}       working speed in deg/s, clamped to max_speed_degs_per_sec
//	{"get_speed": true}     working speed, ceiling and the movej v they give
//	{"get_state": true}     the controller's arm_state: joints, pose, arm_err, sys_err
//	{"get_errors": true}    joint error flags and brake states
//	{"clear_error": true}   clear_system_err
//	{"get_versions": true}  get_arm_software_info
//	{"query": "get_force_data"}  one read-only controller query from readOnlyQueries, reply as-is
//	{"set_tool": {"name": "grip1", "tool_mm": [0,0,90], "tool_rad": [0,0,0], "payload_kg": 0.37,
//	              "com_mm": [-28,7,17]}}  create (or update) a manual tool frame and make it the active one;
//	              refused while the arm moves; returns the controller's active frame read back
func (a *rm65) DoCommand(ctx context.Context, cmd map[string]any) (map[string]any, error) {
	out := map[string]any{}
	handled := false
	if v, ok := cmd["set_speed"]; ok {
		handled = true
		s, ok := v.(float64)
		if !ok || s <= 0 || math.IsNaN(s) || math.IsInf(s, 0) {
			return nil, errNoSpeed
		}
		s = math.Min(s, a.maxSpeed)
		a.mu.Lock()
		a.speed = s
		a.mu.Unlock()
		out["set_speed"] = s
	}
	if _, ok := cmd["get_speed"]; ok {
		handled = true
		s := a.moveSpeed(nil)
		out["get_speed"] = map[string]any{"speed_degs_per_sec": s, "max_speed_degs_per_sec": a.maxSpeed,
			"movej_v": speedToV(s, a.fastestJointDegs), "fastest_joint_degs_per_sec": a.fastestJointDegs}
	}
	if _, ok := cmd["get_state"]; ok {
		handled = true
		st, err := a.armState(ctx)
		if err != nil {
			return nil, err
		}
		out["get_state"] = map[string]any(st)
	}
	if _, ok := cmd["get_errors"]; ok {
		handled = true
		r, err := a.client.Query(ctx, "get_joint_err_flag")
		if err != nil {
			return nil, err
		}
		out["get_errors"] = map[string]any{"err_flag": r["err_flag"], "brake_state": r["brake_state"]}
	}
	if _, ok := cmd["clear_error"]; ok {
		handled = true
		r, err := a.client.Request(ctx, map[string]any{"command": "clear_system_err"}, true)
		if err != nil {
			return nil, err
		}
		out["clear_error"] = map[string]any(r)
	}
	if _, ok := cmd["get_versions"]; ok {
		handled = true
		r, err := a.client.Query(ctx, "get_arm_software_info")
		if err != nil {
			return nil, err
		}
		out["get_versions"] = map[string]any(r)
	}
	if v, ok := cmd["set_tool"]; ok {
		handled = true
		r, err := a.setTool(ctx, v)
		if err != nil {
			return nil, err
		}
		out["set_tool"] = r
	}
	if v, ok := cmd["query"]; ok {
		handled = true
		name, _ := v.(string)
		if !readOnlyQueries[name] {
			return nil, fmt.Errorf("query %q is not an allowed read-only query (%v)", v, sortedKeys(readOnlyQueries))
		}
		r, err := a.client.Query(ctx, name)
		if err != nil {
			return nil, err
		}
		out["query"] = map[string]any(r)
	}
	if !handled {
		return nil, fmt.Errorf("unknown command %v: see the README's DoCommand reference", cmd)
	}
	return out, nil
}

// Close stops a running move, then closes the connection. Nothing is parked: the RM65 holds its
// position on its brakes.
func (a *rm65) Close(ctx context.Context) error {
	if a.opMgr.OpRunning() {
		if err := a.Stop(ctx, nil); err != nil {
			a.logger.Errorw("stop on close failed", "error", err)
		}
	}
	return a.client.Close()
}

func maxNumber(v any) float64 {
	list, _ := v.([]any)
	m := 0.0
	for _, x := range list {
		if f, ok := x.(float64); ok && f > m {
			m = f
		}
	}
	return m
}

// readOnlyQueries are the controller commands DoCommand's "query" may send: reads only. Nothing that moves the
// arm or changes a setting (tool frames, payload, collision level, zeroing the sensor) belongs here.
var readOnlyQueries = map[string]bool{
	"get_force_data":         true, // six-axis force/torque at the flange (RM65-6FI): raw, zeroed, work and tool frame
	"get_current_tool_frame": true, // active tool frame: offset, payload mass and centre of mass
	"get_total_tool_frame":   true,
	"get_current_work_frame": true,
	"get_collision_stage":    true, // collision sensitivity level
	"get_joint_degree":       true,
	"get_arm_power_state":    true,
	"get_joint_max_speed":    true,
}

func sortedKeys(m map[string]bool) []string {
	out := make([]string, 0, len(m))
	for k := range m {
		out = append(out, k)
	}
	sort.Strings(out)
	return out
}

// Tool frame limits: the RM65 carries at most 5 kg; a tool point or centre of mass farther than 300 mm from the
// flange is a typo, not a tool.
const (
	maxToolMM      = 300.0
	maxPayloadKg   = 5.0
	maxToolNameLen = 10 // bytes, the controller's limit
)

type toolSpec struct {
	Name      string
	ToolMM    [3]float64
	ToolRad   [3]float64
	PayloadKg float64
	ComMM     [3]float64
}

func parseTool(v any) (toolSpec, error) {
	var t toolSpec
	m, ok := v.(map[string]any)
	if !ok {
		return t, errors.New("set_tool wants an object: name, tool_mm, tool_rad, payload_kg, com_mm")
	}
	for k := range m {
		switch k {
		case "name", "tool_mm", "tool_rad", "payload_kg", "com_mm":
		default:
			return t, fmt.Errorf("set_tool: unknown key %q", k)
		}
	}
	t.Name, _ = m["name"].(string)
	if t.Name == "" || len(t.Name) > maxToolNameLen || strings.ContainsAny(t.Name, " \"\\") {
		return t, fmt.Errorf("set_tool: name must be 1-%d bytes, no spaces or quotes", maxToolNameLen)
	}
	vec := func(key string, limit float64, out *[3]float64) error {
		l, ok := m[key].([]any)
		if !ok || len(l) != 3 {
			return fmt.Errorf("set_tool: %s must be 3 numbers", key)
		}
		for i, x := range l {
			f, ok := x.(float64)
			if !ok || math.IsNaN(f) || math.IsInf(f, 0) || math.Abs(f) > limit {
				return fmt.Errorf("set_tool: %s[%d] must be a number within +-%g", key, i, limit)
			}
			out[i] = f
		}
		return nil
	}
	if err := vec("tool_mm", maxToolMM, &t.ToolMM); err != nil {
		return t, err
	}
	if err := vec("tool_rad", math.Pi, &t.ToolRad); err != nil {
		return t, err
	}
	if err := vec("com_mm", maxToolMM, &t.ComMM); err != nil {
		return t, err
	}
	p, ok := m["payload_kg"].(float64)
	if !ok || math.IsNaN(p) || p < 0 || p > maxPayloadKg {
		return t, fmt.Errorf("set_tool: payload_kg must be 0-%g", maxPayloadKg)
	}
	t.PayloadKg = p
	return t, nil
}

// setTool writes a manual tool frame and activates it. Units on the wire (RealMan JSON, gen 3): tool_pose in
// 0.001 mm and 0.001 rad, payload in g, centre of mass in 0.001 mm.
func (a *rm65) setTool(ctx context.Context, v any) (map[string]any, error) {
	t, err := parseTool(v)
	if err != nil {
		return nil, err
	}
	if a.opMgr.OpRunning() {
		return nil, errors.New("set_tool: refused while the arm is moving")
	}
	um := func(mm float64) int { return int(math.Round(mm * 1000)) }
	pose := []int{um(t.ToolMM[0]), um(t.ToolMM[1]), um(t.ToolMM[2]),
		int(math.Round(t.ToolRad[0] * 1000)), int(math.Round(t.ToolRad[1] * 1000)), int(math.Round(t.ToolRad[2] * 1000))}
	r, err := a.client.Request(ctx, map[string]any{"command": "set_manual_tool_frame", "tool_name": t.Name,
		"tool_pose": pose, "payload": int(math.Round(t.PayloadKg * 1000)),
		"position": []int{um(t.ComMM[0]), um(t.ComMM[1]), um(t.ComMM[2])}}, false)
	if err != nil {
		return nil, err
	}
	if ok, _ := r["manual_tool_frame"].(bool); !ok {
		// an existing frame of that name: update it instead
		r, err = a.client.Request(ctx, map[string]any{"command": "update_tool_frame", "tool_name": t.Name,
			"tool_pose": pose, "payload": int(math.Round(t.PayloadKg * 1000)),
			"position": []int{um(t.ComMM[0]), um(t.ComMM[1]), um(t.ComMM[2])}}, false)
		if err != nil {
			return nil, err
		}
		if ok, _ := r["update_state"].(bool); !ok {
			return nil, fmt.Errorf("set_tool: controller refused the frame: %v", r)
		}
	}
	r, err = a.client.Request(ctx, map[string]any{"command": "set_change_tool_frame", "tool_name": t.Name}, false)
	if err != nil {
		return nil, err
	}
	if ok, _ := r["change_tool_frame"].(bool); !ok {
		return nil, fmt.Errorf("set_tool: controller did not switch to %s: %v", t.Name, r)
	}
	cur, err := a.client.Query(ctx, "get_current_tool_frame")
	if err != nil {
		return nil, err
	}
	a.logger.Infow("tool frame set", "tool", map[string]any(cur))
	return map[string]any(cur), nil
}
