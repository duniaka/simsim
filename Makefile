install:
	# TODO: check deps
	mkdir "deps"
	cd deps && uv run west init '-o=--depth=1' && uv run west update '-o=--depth=1'

env:
	source ~/zephyrproject/.venv/bin/activate
	source ~/zephyrproject/zephyr/zephyr-env.sh


build:
