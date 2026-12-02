#!/usr/bin/env bash
# Robot Pi: start testik.py first (port 5000), then this (port 5002).
cd "$(dirname "$0")" && exec ./remote_demo_venv/bin/python robot_pi_api.py
