#!/bin/sh
# Run the module from this checkout (for a local module entry in the machine config).
cd "$(dirname "$0")" && exec ./venv/bin/python src/main.py "$@"
