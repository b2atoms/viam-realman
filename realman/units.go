package realman

import "math"

// The controller speaks joint angles as integers in 0.001 degree; Viam speaks radians.

func mdegToRad(v float64) float64 { return v / 1000 * math.Pi / 180 }

func radToMdeg(q float64) int64 { return int64(math.Round(q * 180 / math.Pi * 1000)) }
