package realman

import (
	_ "embed"
	"fmt"

	"go.viam.com/rdk/referenceframe"
)

//go:embed rm65.urdf
var rm65URDF []byte

// jointNames are the URDF's joints, in the controller's J1..J6 order.
var jointNames = []string{"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"}

// makeModel reads the embedded URDF and narrows every joint's max velocity to speedDegs, so the
// motion planner times paths at the speed the arm will move. Position limits stay the URDF's.
func makeModel(name string, speedDegs float64) (referenceframe.Model, error) {
	cfg, err := referenceframe.UnmarshalModelXML(rm65URDF, name, nil, nil)
	if err != nil {
		return nil, fmt.Errorf("rm65 kinematics: %w", err)
	}
	model, err := cfg.ParseConfig(name)
	if err != nil {
		return nil, fmt.Errorf("rm65 kinematics: %w", err)
	}
	simple, ok := model.(*referenceframe.SimpleModel)
	if !ok {
		return nil, fmt.Errorf("rm65 kinematics: unexpected model type %T", model)
	}
	limits := make(map[string]referenceframe.JointLimits, len(jointNames))
	for _, j := range jointNames {
		v := speedDegs
		limits[j] = referenceframe.JointLimits{MaxVelocity: &v}
	}
	if err := simple.NarrowJointLimits(limits); err != nil {
		return nil, fmt.Errorf("rm65 kinematics: %w", err)
	}
	return simple, nil
}
