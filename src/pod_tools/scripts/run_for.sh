#!/usr/bin/env bash
# Usage: run_for.sh SECONDS LOGFILE cmd args...
# Runs cmd in a new session, then SIGINTs (then SIGKILLs) that whole process group.
secs=$1; log=$2; shift 2
pidf=$(mktemp)
setsid bash -c 'echo $$ > "$0"; exec "$@"' "$pidf" "$@" > "$log" 2>&1 < /dev/null &
sleep 1; pgid=$(cat "$pidf"); rm -f "$pidf"
sleep "$secs"
kill -INT -- -"$pgid" 2>/dev/null; sleep 4; kill -KILL -- -"$pgid" 2>/dev/null
exit 0
