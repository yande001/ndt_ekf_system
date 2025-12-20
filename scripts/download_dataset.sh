#!/bin/bash
#
# Download M2DGR Dataset and Map from Google Drive
#
# Downloads:
#   1. Pre-built PCD map: gate_01_map_M2DGR_CALIB.pcd
#   2. ROS2 bag data: gate_01 sequence
#
# Requirements:
#   - gdown (Python package for Google Drive downloads)
#   - ~630 MB for map file
#   - ~several GB for bag data
#
# Usage:
#   bash scripts/download_dataset.sh

set -e  # Exit on error

# Color output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}M2DGR Dataset Download Script${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""

# Check if we're in the correct directory
if [ ! -f "README.md" ]; then
    echo -e "${RED}Error: Please run this script from the ndt_ekf_test directory${NC}"
    echo "Usage: bash scripts/download_dataset.sh"
    exit 1
fi

# Check if gdown is installed
echo -e "${YELLOW}Checking for gdown...${NC}"
if ! command -v gdown &> /dev/null; then
    echo -e "${YELLOW}gdown not found. Installing...${NC}"
    pip3 install gdown
    if [ $? -ne 0 ]; then
        echo -e "${RED}Failed to install gdown. Please install manually:${NC}"
        echo "  pip3 install gdown"
        exit 1
    fi
    echo -e "${GREEN}gdown installed successfully${NC}"
else
    echo -e "${GREEN}gdown is already installed${NC}"
fi
echo ""

# Create directories
echo -e "${YELLOW}Creating directories...${NC}"
mkdir -p maps
mkdir -p M2DGR_dataset/ros2_bags
echo -e "${GREEN}Directories created${NC}"
echo ""

# Download 1: Map file
MAP_FILE="maps/gate_01_map_M2DGR_CALIB.pcd"
MAP_ID="1At58hDahMhKE7k5GG8nfDqLLVLrCAvbB"

if [ -f "$MAP_FILE" ]; then
    echo -e "${YELLOW}Map file already exists: $MAP_FILE${NC}"
    read -p "Do you want to re-download it? (y/N): " -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        echo -e "${GREEN}Skipping map download${NC}"
    else
        echo -e "${YELLOW}Downloading map file (628 MB)...${NC}"
        gdown "https://drive.google.com/uc?id=$MAP_ID" -O "$MAP_FILE"
        echo -e "${GREEN}Map file downloaded: $MAP_FILE${NC}"
    fi
else
    echo -e "${YELLOW}Downloading map file (628 MB)...${NC}"
    echo "This may take several minutes depending on your connection..."
    gdown "https://drive.google.com/uc?id=$MAP_ID" -O "$MAP_FILE"
    if [ $? -eq 0 ]; then
        echo -e "${GREEN}Map file downloaded successfully: $MAP_FILE${NC}"
    else
        echo -e "${RED}Failed to download map file${NC}"
        exit 1
    fi
fi
echo ""

# Download 2: ROS2 bag folder
BAG_DIR="M2DGR_dataset/ros2_bags/gate_01"
FOLDER_ID="1OVsHHHU75IYoQyJRxqQymlo79IpOB_DT"

if [ -d "$BAG_DIR" ] && [ "$(ls -A $BAG_DIR)" ]; then
    echo -e "${YELLOW}Bag directory already exists and is not empty: $BAG_DIR${NC}"
    read -p "Do you want to re-download it? (y/N): " -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        echo -e "${GREEN}Skipping bag download${NC}"
    else
        echo -e "${YELLOW}Downloading ROS2 bag data (this may take a while)...${NC}"
        rm -rf "$BAG_DIR"
        gdown "https://drive.google.com/drive/folders/$FOLDER_ID" -O "$BAG_DIR" --folder
        echo -e "${GREEN}Bag data downloaded: $BAG_DIR${NC}"
    fi
else
    echo -e "${YELLOW}Downloading ROS2 bag data (this may take a while)...${NC}"
    echo "This may take 10-30 minutes depending on your connection..."
    gdown "https://drive.google.com/drive/folders/$FOLDER_ID" -O "$BAG_DIR" --folder
    if [ $? -eq 0 ]; then
        echo -e "${GREEN}Bag data downloaded successfully: $BAG_DIR${NC}"
    else
        echo -e "${RED}Failed to download bag data${NC}"
        echo -e "${YELLOW}Note: You may need to authenticate with Google Drive for large downloads${NC}"
        exit 1
    fi
fi
echo ""

# Verify downloads
echo -e "${YELLOW}Verifying downloads...${NC}"
echo ""

if [ -f "$MAP_FILE" ]; then
    MAP_SIZE=$(du -h "$MAP_FILE" | cut -f1)
    echo -e "${GREEN}✓ Map file: $MAP_FILE ($MAP_SIZE)${NC}"
else
    echo -e "${RED}✗ Map file not found: $MAP_FILE${NC}"
fi

if [ -d "$BAG_DIR" ] && [ "$(ls -A $BAG_DIR)" ]; then
    BAG_SIZE=$(du -sh "$BAG_DIR" | cut -f1)
    echo -e "${GREEN}✓ Bag directory: $BAG_DIR ($BAG_SIZE)${NC}"
    echo "  Contents:"
    ls -lh "$BAG_DIR" | tail -n +2 | awk '{printf "    %s  %s\n", $5, $9}'
else
    echo -e "${RED}✗ Bag directory not found or empty: $BAG_DIR${NC}"
fi

echo ""
echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}Download complete!${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""
echo "Next steps:"
echo "  1. Build the package:"
echo "     colcon build --packages-select ndt_ekf_localization"
echo ""
echo "  2. Run the single-EKF localization system:"
echo "     ros2 launch ndt_ekf_localization ndt_single_ekf.launch.py enable_rviz:=true"
echo ""
