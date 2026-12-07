BIN_OUTPUT_PATH = bin
BIN = $(BIN_OUTPUT_PATH)/viam-realman

build:
	rm -rf $(BIN_OUTPUT_PATH)
	go build -o $(BIN) .

# The tarball Viam's cloud build uploads (meta.json "build"). The URDF is embedded in the binary.
module: build
	rm -f $(BIN_OUTPUT_PATH)/module.tar.gz
	tar czf $(BIN_OUTPUT_PATH)/module.tar.gz $(BIN) meta.json

test:
	go test -race -count=1 ./...

lint:
	gofmt -l -s . | tee /dev/stderr | (! read)
	go vet ./...
	go mod tidy -diff

update-rdk:
	go get go.viam.com/rdk@latest
	go mod tidy

clean:
	rm -rf $(BIN_OUTPUT_PATH)

.PHONY: build module test lint update-rdk clean
