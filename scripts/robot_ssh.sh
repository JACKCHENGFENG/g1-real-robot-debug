#!/usr/bin/env bash
# Run one command on the G1 as the robot user through the shared project key.
#
#   ./scripts/robot_ssh.sh 'hostname; uptime'
#   G1_ROBOT_HOST=192.168.10.183 ./scripts/robot_ssh.sh 'hostname'
#
# One-time key setup and the security boundary are documented in
# docs/robot-ssh.md.  The private key lives outside this repository and must
# never be committed.

set -euo pipefail

ROBOT_HOST="${G1_ROBOT_HOST:-192.168.123.164}"
ROBOT_USER="${G1_ROBOT_USER:-unitree}"
ROBOT_PORT="${G1_ROBOT_PORT:-22}"
ROBOT_KEY="${G1_ROBOT_SSH_KEY:-$HOME/.ssh/g1_robot_ed25519}"

if [[ $# -eq 0 ]]; then
    echo "usage: $0 '<remote command>'" >&2
    echo "for an interactive shell use: ssh g1" >&2
    exit 2
fi

if [[ ! -r "$ROBOT_KEY" ]]; then
    echo "robot_ssh: SSH key not found or not readable: $ROBOT_KEY" >&2
    echo "robot_ssh: one-time setup is in docs/robot-ssh.md; never commit the private key." >&2
    exit 2
fi

# BatchMode + publickey only: an AI must fail fast instead of waiting for a
# password or host-key prompt.  IdentitiesOnly keeps the many other local
# keys/GitHub identities out of the way.
exec ssh \
    -i "$ROBOT_KEY" \
    -p "$ROBOT_PORT" \
    -o BatchMode=yes \
    -o IdentitiesOnly=yes \
    -o PreferredAuthentications=publickey \
    -o PasswordAuthentication=no \
    -o StrictHostKeyChecking=yes \
    -o ConnectTimeout=5 \
    -o ServerAliveInterval=15 \
    -o ServerAliveCountMax=3 \
    "$ROBOT_USER@$ROBOT_HOST" \
    "$@"
