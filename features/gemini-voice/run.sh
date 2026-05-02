#!/usr/bin/env bash
# Stack voix / Gemini (voir script pour prérequis ROS).
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec bash "$WS/scripts/dexia/launch_dexia_voice.sh" "$@"
