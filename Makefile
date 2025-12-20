# Makefile for NDT + EKF Localization System
# ROS2 Humble | Ubuntu 22.04

.PHONY: help setup prepare build run clean test info

# Default target
.DEFAULT_GOAL := help

# Colors for output
RED := \033[0;31m
GREEN := \033[0;32m
YELLOW := \033[1;33m
BLUE := \033[0;34m
NC := \033[0m # No Color

# ROS2 setup
ROS_DISTRO := humble
ROS_SETUP := /opt/ros/$(ROS_DISTRO)/setup.bash
WORKSPACE := $(shell pwd)
WS_SETUP := $(WORKSPACE)/install/setup.bash

# Package name
PKG_NAME := ndt_ekf_localization

# Python packages
PYTHON_DEPS := gdown

##@ Help

help: ## Display this help message
	@echo ""
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)  NDT + EKF Localization System$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@awk 'BEGIN {FS = ":.*##"; printf "Usage:\n  make $(BLUE)<target>$(NC)\n"} /^[a-zA-Z_-]+:.*?##/ { printf "  $(BLUE)%-15s$(NC) %s\n", $$1, $$2 } /^##@/ { printf "\n$(YELLOW)%s$(NC)\n", substr($$0, 5) } ' $(MAKEFILE_LIST)
	@echo ""

##@ Setup & Installation

setup: ## Install all required packages (ROS2, PCL, Eigen, etc.)
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Installing Required Packages$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@echo "$(YELLOW)Installing system dependencies...$(NC)"
	sudo apt update
	sudo apt install -y \
		libpcl-dev \
		libeigen3-dev \
		python3-pip
	@echo ""
	@echo "$(YELLOW)Installing ROS2 packages...$(NC)"
	sudo apt install -y \
		ros-$(ROS_DISTRO)-robot-localization \
		ros-$(ROS_DISTRO)-pcl-ros \
		ros-$(ROS_DISTRO)-pcl-conversions \
		ros-$(ROS_DISTRO)-tf2-geometry-msgs \
		ros-$(ROS_DISTRO)-tf2-sensor-msgs \
		ros-$(ROS_DISTRO)-rviz2
	@echo ""
	@echo "$(YELLOW)Installing Python dependencies...$(NC)"
	pip3 install $(PYTHON_DEPS)
	@echo ""
	@echo "$(YELLOW)Checking if NDT OMP is installed...$(NC)"
	@if [ ! -d "$(WORKSPACE)/src/ndt_omp" ]; then \
		echo "$(YELLOW)Cloning NDT OMP repository...$(NC)"; \
		cd $(WORKSPACE)/src && \
		git clone https://github.com/koide3/ndt_omp.git; \
	else \
		echo "$(GREEN)NDT OMP already exists$(NC)"; \
	fi
	@echo ""
	@echo "$(GREEN)✓ Setup complete!$(NC)"
	@echo "$(YELLOW)Next step: Run 'make prepare' to download dataset$(NC)"

prepare: ## Download M2DGR dataset and map files
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Downloading Dataset$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@if [ ! -f "scripts/download_dataset.sh" ]; then \
		echo "$(RED)Error: Download script not found!$(NC)"; \
		exit 1; \
	fi
	@bash scripts/download_dataset.sh
	@echo ""
	@echo "$(GREEN)✓ Dataset preparation complete!$(NC)"
	@echo "$(YELLOW)Next step: Run 'make build' to build the package$(NC)"

##@ Build & Development

build: ## Build the ROS2 package
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Building Package$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@echo "$(YELLOW)Sourcing ROS2 environment...$(NC)"
	@bash -c "source $(ROS_SETUP) && \
		echo -e '$(YELLOW)Building $(PKG_NAME)...$(NC)' && \
		colcon build --packages-select ndt_omp $(PKG_NAME) --symlink-install"
	@echo ""
	@echo "$(GREEN)✓ Build complete!$(NC)"
	@echo "$(YELLOW)Next step: Run 'make run' to start the system$(NC)"

rebuild: ## Clean and rebuild the package
	@echo "$(YELLOW)Cleaning build artifacts...$(NC)"
	@rm -rf build/ install/ log/
	@echo "$(YELLOW)Rebuilding...$(NC)"
	@$(MAKE) build

clean: ## Clean build artifacts
	@echo "$(YELLOW)Cleaning build, install, and log directories...$(NC)"
	@rm -rf build/ install/ log/
	@echo "$(GREEN)✓ Clean complete!$(NC)"

##@ Run & Execute

run: ## Run Single-EKF localization system with RViz visualization
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Launching Single-EKF System$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@echo "$(YELLOW)Starting system with RViz visualization...$(NC)"
	@echo ""
	@if [ ! -f "$(WS_SETUP)" ]; then \
		echo "$(RED)Error: Workspace not built! Run 'make build' first.$(NC)"; \
		exit 1; \
	fi
	@bash -c "source $(ROS_SETUP) && \
		source $(WS_SETUP) && \
		ros2 launch $(PKG_NAME) ndt_single_ekf.launch.py enable_rviz:=true"

##@ Testing & Evaluation

test: ## Run evaluation script
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Running Evaluation$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@if [ ! -f "scripts/run_evaluation.sh" ]; then \
		echo "$(RED)Error: Evaluation script not found!$(NC)"; \
		exit 1; \
	fi
	@bash scripts/run_evaluation.sh

##@ Information

info: ## Display system and workspace information
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)System Information$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@echo "$(BLUE)ROS2 Distribution:$(NC) $(ROS_DISTRO)"
	@echo "$(BLUE)Workspace Path:$(NC)    $(WORKSPACE)"
	@echo "$(BLUE)Package Name:$(NC)      $(PKG_NAME)"
	@echo ""
	@echo "$(YELLOW)ROS2 Environment:$(NC)"
	@bash -c "source $(ROS_SETUP) 2>/dev/null && which ros2 >/dev/null && echo -e '  $(GREEN)✓ ROS2 Humble$(NC)' || echo -e '  $(RED)✗ ROS2 not found$(NC)'"
	@echo ""
	@echo "$(YELLOW)Build Status:$(NC)"
	@if [ -d "install" ]; then \
		echo "  $(GREEN)✓ Workspace built$(NC)"; \
	else \
		echo "  $(RED)✗ Workspace not built (run 'make build')$(NC)"; \
	fi
	@echo ""
	@echo "$(YELLOW)Dataset Status:$(NC)"
	@if [ -f "maps/gate_01_map_M2DGR_CALIB.pcd" ]; then \
		MAP_SIZE=$$(du -h maps/gate_01_map_M2DGR_CALIB.pcd | cut -f1); \
		echo "  $(GREEN)✓ Map file: $$MAP_SIZE$(NC)"; \
	else \
		echo "  $(RED)✗ Map file not found (run 'make prepare')$(NC)"; \
	fi
	@if [ -d "M2DGR_dataset/ros2_bags/gate_01" ]; then \
		BAG_SIZE=$$(du -sh M2DGR_dataset/ros2_bags/gate_01 | cut -f1); \
		echo "  $(GREEN)✓ Bag data: $$BAG_SIZE$(NC)"; \
	else \
		echo "  $(RED)✗ Bag data not found (run 'make prepare')$(NC)"; \
	fi
	@if [ -f "M2DGR_dataset/gate_01_gt_enu.txt" ]; then \
		echo "  $(GREEN)✓ Ground truth data$(NC)"; \
	else \
		echo "  $(RED)✗ Ground truth not found$(NC)"; \
	fi
	@echo ""
	@echo "$(YELLOW)Dependencies:$(NC)"
	@command -v gdown >/dev/null 2>&1 && echo "  $(GREEN)✓ gdown$(NC)" || echo "  $(RED)✗ gdown (run 'make setup')$(NC)"
	@dpkg -l | grep -q libpcl-dev && echo "  $(GREEN)✓ PCL$(NC)" || echo "  $(RED)✗ PCL (run 'make setup')$(NC)"
	@dpkg -l | grep -q libeigen3-dev && echo "  $(GREEN)✓ Eigen3$(NC)" || echo "  $(RED)✗ Eigen3 (run 'make setup')$(NC)"
	@dpkg -l | grep -q ros-$(ROS_DISTRO)-robot-localization && echo "  $(GREEN)✓ robot_localization$(NC)" || echo "  $(RED)✗ robot_localization (run 'make setup')$(NC)"
	@echo ""

status: info ## Alias for 'info'

##@ Quick Start

all: setup prepare build ## Complete setup: install, download, and build
	@echo ""
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Setup Complete!$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@echo "You can now run the system with:"
	@echo "  $(BLUE)make run$(NC)"
	@echo ""

quick-start: ## Quick start guide
	@echo ""
	@echo "$(GREEN)========================================$(NC)"
	@echo "$(GREEN)Quick Start Guide$(NC)"
	@echo "$(GREEN)========================================$(NC)"
	@echo ""
	@echo "$(YELLOW)For first-time setup:$(NC)"
	@echo "  1. $(BLUE)make setup$(NC)    - Install dependencies"
	@echo "  2. $(BLUE)make prepare$(NC)  - Download dataset"
	@echo "  3. $(BLUE)make build$(NC)    - Build the package"
	@echo "  4. $(BLUE)make run$(NC)      - Launch the system"
	@echo ""
	@echo "$(YELLOW)Or use the all-in-one command:$(NC)"
	@echo "  $(BLUE)make all$(NC)         - Do steps 1-3 automatically"
	@echo ""
	@echo "$(YELLOW)Other useful commands:$(NC)"
	@echo "  $(BLUE)make info$(NC)        - Check system status"
	@echo "  $(BLUE)make test$(NC)        - Run evaluation"
	@echo "  $(BLUE)make clean$(NC)       - Clean build artifacts"
	@echo ""
