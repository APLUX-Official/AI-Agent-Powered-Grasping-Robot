#!/usr/bin/env bash

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$PROJECT_ROOT/tools/ros_environment.sh"
openclaw_source_ros_environment "$PROJECT_ROOT"
