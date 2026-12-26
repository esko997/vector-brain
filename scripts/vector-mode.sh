#!/usr/bin/env bash
set -euo pipefail

# Helper to switch a rooted Vector 2.0 cleanly between stock WireOS and vector-body.
# Usage:
#   VECTOR_HOST=vector VECTOR_BRAIN_URL=ws://<brain-ip>:8765/ws/body ./scripts/vector-mode.sh start
#   VECTOR_HOST=vector ./scripts/vector-mode.sh stop
#   VECTOR_HOST=vector ./scripts/vector-mode.sh deploy

VECTOR_HOST="${VECTOR_HOST:-vector}"
VECTOR_BIN="${VECTOR_BIN:-target/armv7-unknown-linux-musleabihf/release/vector-body}"
VECTOR_BRAIN_URL="${VECTOR_BRAIN_URL:-}"
CMD="${1:-help}"

case "$CMD" in
  deploy)
    [ -f "$VECTOR_BIN" ] || { echo "Missing $VECTOR_BIN; build with cargo build --release --target armv7-unknown-linux-musleabihf -p vector-body" >&2; exit 1; }
    scp -O "$VECTOR_BIN" "${VECTOR_HOST}:/data/dev/vector-body.new"
    ssh "$VECTOR_HOST" 'chmod +x /data/dev/vector-body.new && mv /data/dev/vector-body.new /data/dev/vector-body'
    echo "Deployed /data/dev/vector-body to ${VECTOR_HOST}"
    ;;
  start)
    [ -n "$VECTOR_BRAIN_URL" ] || { echo "Set VECTOR_BRAIN_URL=ws://<host>:8765/ws/body" >&2; exit 1; }
    # Refuse to start a second instance: two processes must never drive the Spine UART at once.
    if ssh "$VECTOR_HOST" 'pgrep -x vector-body >/dev/null 2>&1'; then
      echo "vector-body is already running on ${VECTOR_HOST}; run '$0 stop' first" >&2
      exit 1
    fi
    ssh -f "$VECTOR_HOST" "pgrep -x vector-body >/dev/null 2>&1 && exit 1; systemctl stop anki-robot.target && sleep 2 && setsid /data/dev/vector-body --brain '${VECTOR_BRAIN_URL}' >/data/dev/vector-body.log 2>&1 </dev/null &"
    echo "Started vector-body on ${VECTOR_HOST} -> ${VECTOR_BRAIN_URL}"
    ;;
  stop)
    # Wait (bounded) for vector-body to really exit before WireOS gets the Spine UART back:
    # TERM, up to 10 s for a clean shutdown, then KILL, and never start the target while it lives.
    ssh "$VECTOR_HOST" '
      running() { pgrep -x vector-body >/dev/null 2>&1; }
      wait_exit() {
        n=0
        while running && [ "$n" -lt "$1" ]; do
          sleep 1
          n=$((n + 1))
        done
        ! running
      }
      pkill -TERM -x vector-body 2>/dev/null || true
      if ! wait_exit 10; then
        echo "vector-body did not exit within 10s; sending KILL" >&2
        pkill -KILL -x vector-body 2>/dev/null || true
        if ! wait_exit 5; then
          echo "vector-body is still running; NOT starting anki-robot.target" >&2
          exit 1
        fi
      fi
      systemctl start anki-robot.target
    '
    echo "Stopped vector-body and restored WireOS on ${VECTOR_HOST}"
    ;;
  logs)
    ssh "$VECTOR_HOST" "tail -n 60 /data/dev/vector-body.log"
    ;;
  *)
    echo "Usage: VECTOR_HOST=vector [VECTOR_BRAIN_URL=ws://<host>:8765/ws/body] $0 {deploy|start|stop|logs}"
    ;;
esac
