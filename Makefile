PYTHON ?= apps/api/.venv/bin/python
DEMO ?= aic_cable_insertion_baseline
MODE ?= smoke
RUN ?=
WORKER ?=
RUN_DIR ?=
ZONE ?= $(shell gcloud config get-value compute/zone 2>/dev/null || printf us-west1-b)
TASK ?= smoke
IMAGE_TAG ?= $(shell date -u +%Y%m%d)
PUSH_IMAGE ?= false

.PHONY: setup docs test smoke run replay validate-episode verify-mercury verify-mercury-scene-planner verify-mercury-pose-planner summarize-mercury sim-image sim-image-push sim-start sim-stop sim-status mercury-ros-start mercury-ros-build mercury-rviz mercury-moveit-rviz mercury-moveit-replay mercury-gazebo mercury-gazebo-b1 mercury-gazebo-b1-check mercury-gazebo-b1-demo mercury-gazebo-b1-replay mercury-rviz-scene-replay mercury-mujoco-gui mercury-ros-logs cloud-bootstrap cloud-plan-gazebo cloud-plan-isaac cloud-start-isaac cloud-worker-status cloud-stage-repo cloud-run-mujoco cloud-stop

setup:
	cd apps/frontend && npm install
	cd apps/api && $(PYTHON) -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt

docs:
	@find demos -maxdepth 2 -name README.md -print
	@printf "Docs index: docs/ARCHITECTURE.md\n"

test:
	$(PYTHON) -m py_compile scripts/run_demo.py scripts/validate_episode_dataset.py scripts/verify_mercury_stack.py scripts/summarize_mercury_verification.py scripts/verify_mercury_scene_planner.py scripts/verify_mercury_pose_planner.py mercury/sim/ros2/run_scene_marker_publisher.py apps/api/main.py workers/sim_worker/worker.py workers/train_worker/worker.py
	cd apps/frontend && npm run build

smoke:
	$(PYTHON) scripts/run_demo.py --demo aic_cable_insertion_baseline --mode artifact_only
	$(PYTHON) scripts/run_demo.py --demo vision_goal_provider --mode smoke

run:
	$(PYTHON) scripts/run_demo.py --demo $(DEMO) --mode $(MODE)

replay:
	@if [ -z "$(RUN)" ]; then echo "Usage: make replay DEMO=<id> RUN=<run_id>"; exit 1; fi
	@cat runs/$(DEMO)/$(RUN)/manifest.json

validate-episode:
	@if [ -z "$(RUN_DIR)" ]; then echo "Usage: make validate-episode RUN_DIR=runs/sim_gazebo_mercury/<run_id>"; exit 1; fi
	$(PYTHON) scripts/validate_episode_dataset.py $(RUN_DIR)

verify-mercury:
	$(PYTHON) scripts/verify_mercury_stack.py

verify-mercury-scene-planner:
	$(PYTHON) scripts/verify_mercury_scene_planner.py

verify-mercury-pose-planner:
	$(PYTHON) scripts/verify_mercury_pose_planner.py

summarize-mercury:
	@if [ -z "$(REPORT)" ]; then echo "Usage: make summarize-mercury REPORT=runs/mercury_verification/<run_id>/verification_report.json"; exit 1; fi
	$(PYTHON) scripts/summarize_mercury_verification.py $(REPORT)

sim-image:
	MERCURY_SIM_IMAGE_TAG=$(IMAGE_TAG) PUSH_IMAGE=false infra/gcp/build_sim_image.sh

sim-image-push:
	MERCURY_SIM_IMAGE_TAG=$(IMAGE_TAG) PUSH_IMAGE=true infra/gcp/build_sim_image.sh

sim-start:
	docker compose --profile sim up -d gazebo-teleop
	@printf "Gazebo/noVNC viewer: http://localhost:6080/vnc.html?autoconnect=true\n"

sim-stop:
	docker compose --profile sim stop gazebo-teleop

sim-status:
	curl -s http://localhost:8000/sim/gazebo/status | python3 -m json.tool

mercury-ros-start:
	docker compose --profile sim up -d --build gazebo-teleop
	@printf "Mercury ROS2 noVNC desktop: http://localhost:6080/vnc.html?autoconnect=true\n"
	@printf "Password: ubuntu\n"

mercury-ros-build:
	docker compose --profile sim exec gazebo-teleop bash /workspace/mercury_sim_ros2/setup_workspace.sh

mercury-rviz:
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_rviz_b1.sh

mercury-moveit-rviz:
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_moveit_rviz.sh

mercury-moveit-replay:
	@if [ -z "$(REPORT)" ]; then echo "Usage: make mercury-moveit-replay REPORT=runs/planning_mercury/<run_id>/pose_plan_report.json"; exit 1; fi
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_moveit_trajectory_replay.sh /workspace/$(REPORT)

mercury-gazebo:
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_gazebo_world.sh

mercury-gazebo-b1: mercury-gazebo

mercury-gazebo-b1-check:
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/check_gazebo_b1.sh

mercury-gazebo-b1-demo:
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_b1_joint_state_demo.sh

mercury-gazebo-b1-replay:
	@if [ -z "$(REPORT)" ]; then echo "Usage: make mercury-gazebo-b1-replay REPORT=runs/mercury_verification/<run_id>/verification_report.json"; exit 1; fi
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_b1_trajectory_replay.sh /workspace/$(REPORT)

mercury-rviz-scene-replay:
	@if [ -z "$(REPORT)" ]; then echo "Usage: make mercury-rviz-scene-replay REPORT=runs/planning_mercury/<run_id>/scene_plan_report.json"; exit 1; fi
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_scene_replay.sh /workspace/$(REPORT)

mercury-mujoco-gui:
	docker compose --profile sim exec --user ubuntu gazebo-teleop bash /workspace/mercury_sim_ros2/run_mujoco_gui.sh

mercury-ros-logs:
	docker compose --profile sim logs -f gazebo-teleop

cloud-bootstrap:
	infra/gcp/bootstrap_gcp.sh

cloud-plan-gazebo:
	infra/gcp/start_worker.sh gazebo_rviz "" 30 true | python3 -m json.tool

cloud-plan-isaac:
	infra/gcp/start_worker.sh isaac_lab "" 120 true | python3 -m json.tool

cloud-start-isaac:
	GCP_ZONE=$(ZONE) infra/gcp/start_worker.sh isaac_lab "" 120 false | python3 -m json.tool

cloud-worker-status:
	@if [ -z "$(WORKER)" ]; then echo "Usage: make cloud-worker-status WORKER=<instance-name> ZONE=<zone>"; exit 1; fi
	GCP_ZONE=$(ZONE) infra/gcp/worker_status.sh $(WORKER) $(ZONE)

cloud-stage-repo:
	@if [ -z "$(WORKER)" ]; then echo "Usage: make cloud-stage-repo WORKER=<instance-name> ZONE=<zone>"; exit 1; fi
	GCP_ZONE=$(ZONE) infra/gcp/stage_repo.sh $(WORKER) $(ZONE)

cloud-run-mujoco:
	@if [ -z "$(WORKER)" ]; then echo "Usage: make cloud-run-mujoco WORKER=<instance-name> ZONE=<zone> TASK=smoke"; exit 1; fi
	GCP_ZONE=$(ZONE) infra/gcp/cloud_run_mujoco.sh $(WORKER) $(ZONE) $(TASK)

cloud-stop:
	@if [ -z "$(WORKER)" ]; then echo "Usage: make cloud-stop WORKER=<instance-name>"; exit 1; fi
	GCP_ZONE=$(ZONE) infra/gcp/stop_worker.sh $(WORKER) | python3 -m json.tool
