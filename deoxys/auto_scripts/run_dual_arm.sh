#!/bin/bash
# Run script for dual arm mirror control

# Color codes for output
source "$(dirname "$0")/color_variables.sh" 2>/dev/null || {
    RED='\033[0;31m'
    GREEN='\033[0;32m'
    YELLOW='\033[1;33m'
    BLUE='\033[0;34m'
    NC='\033[0m' # No Color
}

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}   Dual Arm Mirror Control Runner${NC}"
echo -e "${BLUE}========================================${NC}"

# Get the script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

# Check if executable exists
EXECUTABLE=""
if [ -f "$PROJECT_ROOT/bin/dual-arm-mirror" ]; then
    EXECUTABLE="$PROJECT_ROOT/bin/dual-arm-mirror"
elif [ -f "$PROJECT_ROOT/build/dual-arm-mirror" ]; then
    EXECUTABLE="$PROJECT_ROOT/build/dual-arm-mirror"
else
    echo -e "${RED}Error: dual-arm-mirror executable not found!${NC}"
    echo -e "${YELLOW}Please build first by running:${NC}"
    echo -e "  $SCRIPT_DIR/build_dual_arm.sh"
    exit 1
fi

# Check if config file is provided
CONFIG_FILE="${1:-$PROJECT_ROOT/config/dual-arm-mirror.yml}"

if [ ! -f "$CONFIG_FILE" ]; then
    echo -e "${RED}Error: Config file not found: $CONFIG_FILE${NC}"
    echo -e "${YELLOW}Usage: $0 [config_file]${NC}"
    echo -e "${YELLOW}Default: $PROJECT_ROOT/config/dual-arm-mirror.yml${NC}"
    exit 1
fi

echo -e "${GREEN}Using executable: $EXECUTABLE${NC}"
echo -e "${GREEN}Using config: $CONFIG_FILE${NC}"
echo ""
echo -e "${YELLOW}Starting dual arm mirror control...${NC}"
echo -e "${YELLOW}Press Ctrl+C to stop${NC}"
echo ""

# Run the program
"$EXECUTABLE" "$CONFIG_FILE"

EXIT_CODE=$?

echo ""
if [ $EXIT_CODE -eq 0 ]; then
    echo -e "${GREEN}Program terminated successfully${NC}"
else
    echo -e "${RED}Program terminated with error code: $EXIT_CODE${NC}"
fi

exit $EXIT_CODE

