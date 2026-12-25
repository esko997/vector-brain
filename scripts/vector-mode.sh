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
    ssh -f "$VECTOR_HOST" "systemctl stop anki-robot.target && sleep 2 && setsid /data/dev/vector-body --brain '${VECTOR_BRAIN_URL}' >/data/dev/vector-body.log 2>&1 </dev/null &"
    echo "Started vector-body on ${VECTOR_HOST} -> ${VECTOR_BRAIN_URL}"
    ;;
  stop)
    ssh "$VECTOR_HOST" "pkill -TERM -x vector-body 2>/dev/null || true; sleep 1; systemctl start anki-robot.target"
    echo "Stopped vector-body and restored WireOS on ${VECTOR_HOST}"
    ;;
  logs)
    ssh "$VECTOR_HOST" "tail -n 60 /data/dev/vector-body.log"
    ;;
  *)
    echo "Usage: VECTOR_HOST=vector [VECTOR_BRAIN_URL=ws://<host>:8765/ws/body] $0 {deploy|start|stop|logs}"
    ;;
esac
