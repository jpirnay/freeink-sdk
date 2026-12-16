# Sourced by the FreeInkFont runners: start build steps in the background, at most JOBS at once, then wait.
# A step that fails makes wait_jobs exit 1, after every started step has finished and printed its errors.
JOBS=${JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)}
JOB_PIDS=
JOB_FAILED=0

start_job() {
  "$@" &
  JOB_PIDS="$JOB_PIDS $!"
  # shellcheck disable=SC2086
  set -- $JOB_PIDS
  if [ "$#" -ge "$JOBS" ]; then
    wait "$1" || JOB_FAILED=1
    shift
    JOB_PIDS="$*"
  fi
}

wait_jobs() {
  for pid in $JOB_PIDS; do
    wait "$pid" || JOB_FAILED=1
  done
  JOB_PIDS=
  if [ "$JOB_FAILED" -ne 0 ]; then
    echo "FAIL: a build step failed; its compiler output is above" >&2
    exit 1
  fi
}
