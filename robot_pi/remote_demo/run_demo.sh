#!/usr/bin/env bash
# LLM Pi:  ./run_demo.sh --dry-run   (simulation first!)   then   ./run_demo.sh
cd "$(dirname "$0")" && exec ./remote_demo_venv/bin/python demo_main.py "$@"
