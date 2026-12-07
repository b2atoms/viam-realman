// Command viam-realman is the Viam module for RealMan arms (b2a:realman).
package main

import (
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"

	"github.com/b2atoms/viam-realman/realman"
)

func main() {
	module.ModularMain(resource.APIModel{API: arm.API, Model: realman.RM65Model})
}
