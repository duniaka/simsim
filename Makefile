.PHONY: install build flash env

WEST := .venv/bin/west

install:
	# TODO: check deps
	mkdir -p deps
	cd deps && uv run west init '-o=--depth=1' && uv run west update '-o=--depth=1'

build:
	$(WEST) build -p .

flash:
	$(WEST) flash

# ponytail: make can't mutate the parent shell — a recipe that `source`s runs in
# a subshell that exits, so this just prints the command for you to run.
env:
	@echo 'source .venv/bin/activate'
