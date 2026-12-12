#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec docker build --tag pinchy-ros:humble-dev \
  --file "$repo_root/docker/Dockerfile.ros" "$repo_root"
