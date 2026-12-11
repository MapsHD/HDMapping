#!/bin/bash

# Script to create a portable macOS directory bundle for HD Mapping
# This bundles all executables and dependencies into a simple directory structure
# that can be copied to /Applications or any location

set -euo pipefail

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}=====================================${NC}"
echo -e "${GREEN}HD Mapping - Creating Directory Bundle${NC}"
echo -e "${GREEN}=====================================${NC}"

# Configuration
BUNDLE_NAME="HDMapping"
OUTPUT_DIR="build/${BUNDLE_NAME}"
BUILD_BIN_DIR="build/bin"

# Check if build directory exists
if [ ! -d "$BUILD_BIN_DIR" ]; then
    echo -e "${RED}Error: $BUILD_BIN_DIR not found. Please build the project first.${NC}"
    exit 1
fi

echo -e "${YELLOW}Step 1: Creating bundle directory structure...${NC}"
rm -rf "$OUTPUT_DIR"
WORK_DIR=$(mktemp -d build/.hdmapping-bundle.XXXXXX)
trap 'rm -rf "$WORK_DIR"' EXIT
BUNDLE_DIR="$WORK_DIR/$BUNDLE_NAME"
mkdir -p "$BUNDLE_DIR/bin"
mkdir -p "$BUNDLE_DIR/lib"
echo "  ✓ Created $BUNDLE_DIR/bin/"
echo "  ✓ Created $BUNDLE_DIR/lib/"

echo -e "${YELLOW}Step 2: Copying all executables to bin/...${NC}"
BINARY_COUNT=0
for binary in "$BUILD_BIN_DIR"/*; do
    if [ -f "$binary" ] && [ -x "$binary" ]; then
        binary_name=$(basename "$binary")
        cp -p "$binary" "$BUNDLE_DIR/bin/"
        echo "  ✓ $binary_name"
        BINARY_COUNT=$((BINARY_COUNT + 1))
    fi
done
if (( BINARY_COUNT == 0 )); then
    echo "No executables in $BUILD_BIN_DIR." >&2
    exit 1
fi
echo "  Total: $BINARY_COUNT executables copied"

echo -e "${YELLOW}Step 3: Relocating and signing dynamic libraries...${NC}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "$SCRIPT_DIR/bundle_macho.py" "$BUILD_BIN_DIR" "$BUNDLE_DIR"

# Count bundled dylibs
shopt -s nullglob
libraries=("$BUNDLE_DIR"/lib/*)
DYLIB_COUNT=${#libraries[@]}
echo "  Total: $DYLIB_COUNT dynamic libraries bundled"

echo -e "${YELLOW}Step 4: Copying README.txt...${NC}"
README_SOURCE="${SCRIPT_DIR}/bundle_README.txt"

if [ -f "$README_SOURCE" ]; then
    cp "$README_SOURCE" "$BUNDLE_DIR/README.txt"
    echo "  ✓ README.txt copied"
else
    echo -e "${RED}Warning: bundle_README.txt not found in $SCRIPT_DIR${NC}"
    echo "  ⚠ README.txt not copied"
fi

mv "$BUNDLE_DIR" "$OUTPUT_DIR"

echo ""
echo -e "${GREEN}=====================================${NC}"
echo -e "${GREEN}Bundle created successfully!${NC}"
echo -e "${GREEN}=====================================${NC}"
echo ""
echo "Location: $OUTPUT_DIR"
echo "Executables: $BINARY_COUNT"
echo "Bundled libraries: $DYLIB_COUNT"
