# All reproduce commands. Targets that need F Prime run inside Docker.
IMAGE ?= cubesat-fdir:dev
DOCKER = docker run --rm -v $(CURDIR):/repo -w /repo $(IMAGE)
# F Prime tooling must see its own python first
FPENV = export PATH=/opt/fprime-venv/bin:$$PATH;
SCENARIO ?= scenarios/nominal_1orbit.yaml

.PHONY: image shell fsw test test-host test-all gate run clean

image:            ## build the pinned toolchain image
	docker build -f docker/Dockerfile -t $(IMAGE) .

shell:
	docker run --rm -it -v $(CURDIR):/repo -w /repo $(IMAGE) bash

fsw:              ## build the F Prime flight software (inside Docker)
	$(DOCKER) bash -c "$(FPENV) cd fsw && (test -d build-fprime-automatic-native || fprime-util generate) && fprime-util build -j8"

test-host:        ## fast Python tests that need no FSW (runs on the host venv)
	uv run pytest -m "not fsw and not slow" -q

test-all: fsw     ## every test, including FSW-in-the-loop, inside Docker
	$(DOCKER) pytest -q

run: fsw          ## run one scenario closed-loop
	$(DOCKER) python -m fdirsim.run $(SCENARIO)

gate: fsw         ## regenerate realism-gate evidence (docs/realism_report.md inputs)
	$(DOCKER) python -m fdirsim.analysis.gate

clean:
	rm -rf fsw/build-fprime-* runs
