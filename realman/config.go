package realman

import (
	"errors"
	"fmt"
	"math"

	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/motion"
)

const (
	defaultPort        = 8080
	defaultSpeedDegs   = 20.0
	defaultMaxSpeed    = 30.0
	defaultMoveTimeout = 30.0
	defaultReplyTimout = 1.0

	// defaultJointMaxSpeedDegs is the fastest joint's top speed when the controller does not report
	// it: RM65 J3..J6, 225 deg/s (get_joint_max_speed 37500 in 0.001 RPM). movej's `v` is a percent of it.
	defaultJointMaxSpeedDegs = 225.0
)

// Config is the arm's attributes in the Viam machine config.
type Config struct {
	Host string `json:"host"`
	Port int    `json:"port,omitempty"`

	// SpeedDegsPerSec is the working joint speed; DoCommand set_speed changes it at runtime.
	SpeedDegsPerSec float64 `json:"speed_degs_per_sec,omitempty"`
	// MaxSpeedDegsPerSec is the ceiling every speed is clamped to: config, DoCommand and MoveOptions.
	MaxSpeedDegsPerSec float64 `json:"max_speed_degs_per_sec,omitempty"`

	// MoveTimeoutSecs is the longest one movej may run before the arm is stopped and the move fails.
	MoveTimeoutSecs float64 `json:"move_timeout_secs,omitempty"`
	// ReplyTimeoutSecs bounds every query's reply.
	ReplyTimeoutSecs float64 `json:"reply_timeout_secs,omitempty"`

	// Motion names the motion service MoveToPosition uses; default "builtin".
	Motion string `json:"motion,omitempty"`
}

// Validate checks the attributes and returns the motion service as a dependency.
func (c *Config) Validate(path string) ([]string, []string, error) {
	if c.Host == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "host")
	}
	if c.Port < 0 || c.Port > 65535 {
		return nil, nil, fmt.Errorf("%s: port must be 1..65535, got %d", path, c.Port)
	}
	for name, v := range map[string]float64{
		"speed_degs_per_sec":     c.SpeedDegsPerSec,
		"max_speed_degs_per_sec": c.MaxSpeedDegsPerSec,
		"move_timeout_secs":      c.MoveTimeoutSecs,
		"reply_timeout_secs":     c.ReplyTimeoutSecs,
	} {
		if v < 0 || math.IsNaN(v) || math.IsInf(v, 0) {
			return nil, nil, fmt.Errorf("%s: %s must be a positive number, got %v", path, name, v)
		}
	}
	if c.maxSpeed() > defaultJointMaxSpeedDegs {
		return nil, nil, fmt.Errorf("%s: max_speed_degs_per_sec must be at most %v, got %v", path, defaultJointMaxSpeedDegs, c.maxSpeed())
	}
	if c.speed() > c.maxSpeed() {
		return nil, nil, fmt.Errorf("%s: speed_degs_per_sec (%v) is above max_speed_degs_per_sec (%v)", path, c.speed(), c.maxSpeed())
	}
	if c.Motion != "" {
		return []string{motion.Named(c.Motion).String()}, nil, nil
	}
	return nil, []string{motion.Named("builtin").String()}, nil
}

func (c *Config) port() int {
	if c.Port == 0 {
		return defaultPort
	}
	return c.Port
}

func (c *Config) speed() float64 { return orDefault(c.SpeedDegsPerSec, defaultSpeedDegs) }

func (c *Config) maxSpeed() float64 {
	if c.MaxSpeedDegsPerSec == 0 {
		// A configured speed above the default ceiling raises the ceiling with it.
		return math.Max(defaultMaxSpeed, c.speed())
	}
	return c.MaxSpeedDegsPerSec
}

func (c *Config) moveTimeout() float64  { return orDefault(c.MoveTimeoutSecs, defaultMoveTimeout) }
func (c *Config) replyTimeout() float64 { return orDefault(c.ReplyTimeoutSecs, defaultReplyTimout) }

func (c *Config) motionName() string {
	if c.Motion == "" {
		return "builtin"
	}
	return c.Motion
}

func orDefault(v, d float64) float64 {
	if v == 0 {
		return d
	}
	return v
}

// speedToV turns deg/s into movej's `v`, a percent of each joint's own top speed. It is taken
// against the fastest joint and rounded down, so no joint moves faster than degs. At least 1.
func speedToV(degs, fastestJointDegs float64) int {
	v := int(math.Floor(degs / fastestJointDegs * 100))
	return max(1, min(100, v))
}

var errNoSpeed = errors.New("speed must be a positive number of degrees per second")
