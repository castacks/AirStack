if [ "${OSMO_AIRSTACK_UP:-true}" = "true" ]; then
  log "airstack up (COMPOSE_PROFILES=$COMPOSE_PROFILES, NUM_ROBOTS=$NUM_ROBOTS, livestream=$ISAAC_SIM_LIVESTREAM)"
  ./airstack.sh up || log "WARN: airstack up exited non-zero — pod stays alive for debugging via SSH"
  reconcile_isaac_clock_epoch
else
  log "OSMO_AIRSTACK_UP=false — skipping airstack up; SSH in and run ./airstack.sh up manually"
fi
