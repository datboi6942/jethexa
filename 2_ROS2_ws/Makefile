.PHONY: build sim sim-gui rviz dev shell clean clean-all

IMAGE := jethexa-ros2:humble
COMPOSE := docker compose

help:
	@echo "JetHexa ROS 2 Docker targets:"
	@echo "  make build       Build Docker image with all ROS 2 dependencies"
	@echo "  make dev         Interactive development shell in Docker"
	@echo "  make sim         Run headless simulation (no GUI required)"
	@echo "  make sim-gui     Run simulation with Ignition Gazebo GUI"
	@echo "  make rviz        Run headless sim + RViz2 visualization"
	@echo "  make clean       Remove containers and build artifacts"
	@echo "  make clean-all   Remove containers, image, and build artifacts"

build:
	$(COMPOSE) build

dev:
	$(COMPOSE) run --rm dev

sim:
	$(COMPOSE) run --rm sim

sim-gui:
	xhost +local:docker
	$(COMPOSE) run --rm sim-gui

rviz:
	xhost +local:docker
	$(COMPOSE) run --rm rviz

shell:
	docker run -it --rm \
		-v $(PWD):/ws \
		-v /tmp/.X11-unix:/tmp/.X11-unix \
		-e DISPLAY=$${DISPLAY:-:0} \
		--network host \
		$(IMAGE) \
		bash

clean:
	$(COMPOSE) down --remove-orphans 2>/dev/null || true
	rm -rf build/ install/ log/

clean-all: clean
	docker rmi $(IMAGE) 2>/dev/null || true
