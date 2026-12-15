# Show rover-status on interactive SSH logins only.
if [ -n "$SSH_CONNECTION" ] && [ -t 1 ] && [ -n "$PS1" ] && [ -x /usr/local/bin/rover-status ]; then
  /usr/local/bin/rover-status 2>/dev/null || true
fi
