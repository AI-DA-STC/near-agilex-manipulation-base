#!/bin/bash
# PIPELINE 5: the pipeline's windows where you want them.   bash p5_windows.sh save | show
exec /usr/bin/python3 "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/p5_windows.py" "$@"
