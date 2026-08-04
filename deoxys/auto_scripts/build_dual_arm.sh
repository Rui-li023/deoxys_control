#!/bin/bash
# Build script for dual arm mirror control

# Color codes for output
source "$(dirname "$0")/color_variables.sh" 2>/dev/null || {
    RED='\033[0;31m'
    GREEN='\033[0;32m'
    YELLOW='\033[1;33m'
    BLUE='\033[0;34m'
    NC='\033[0m' # No Color
}

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}   Dual Arm Mirror Control Builder${NC}"
echo -e "${BLUE}========================================${NC}"

# Get the script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo -e "${YELLOW}Project root: ${PROJECT_ROOT}${NC}"

# Navigate to build directory
cd "$PROJECT_ROOT"

if [ ! -d "build" ]; then
    echo -e "${YELLOW}Creating build directory...${NC}"
    mkdir build
fi

cd build

# Run CMake if needed
if [ ! -f "Makefile" ]; then
    echo -e "${YELLOW}Running CMake configuration...${NC}"
    cmake .. -DBUILD_FRANKA=ON -DBUILD_DEOXYS=ON
    
    if [ $? -ne 0 ]; then
        echo -e "${RED}CMake configuration failed!${NC}"
        exit 1
    fi
fi

# Build the dual-arm-mirror target
echo -e "${YELLOW}Building dual-arm-mirror...${NC}"
make dual-arm-mirror -j$(nproc)

if [ $? -eq 0 ]; then
    echo -e "${GREEN}========================================${NC}"
    echo -e "${GREEN}   Build successful!${NC}"
    echo -e "${GREEN}========================================${NC}"
    echo -e "${GREEN}Executable location: ${PROJECT_ROOT}/build/dual-arm-mirror${NC}"
    echo -e "${GREEN}Or after install: ${PROJECT_ROOT}/bin/dual-arm-mirror${NC}"
    echo ""
    echo -e "${BLUE}To install, run:${NC}"
    echo -e "  cd ${PROJECT_ROOT}/build && make install"
    echo ""
    echo -e "${BLUE}To run:${NC}"
    echo -e "  ${PROJECT_ROOT}/bin/dual-arm-mirror ${PROJECT_ROOT}/config/dual-arm-mirror.yml"
else
    echo -e "${RED}========================================${NC}"
    echo -e "${RED}   Build failed!${NC}"
    echo -e "${RED}========================================${NC}"
    exit 1
fi

