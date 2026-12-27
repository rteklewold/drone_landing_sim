#!/usr/bin/env bash

tmux kill-session -t landing
pkill -f "gz sim"
pkill -f sim_vehicle.py
pkill -f arducopter
pkill -f mavproxy
pkill -f landing_logger.py