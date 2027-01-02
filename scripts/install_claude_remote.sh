#!/usr/bin/env bash
# Keep Claude Code's Remote Control running on the robot: start it at power-on
# and start it again whenever it stops (it gives up after about ten minutes
# without internet). Run once as the robot's normal user.
# Undo: systemctl --user disable --now claude-remote
set -euo pipefail

folder="$HOME/sahabat_ws"
claude="$(command -v claude || true)"
[ -n "$claude" ] || claude="$HOME/.local/bin/claude"
[ -x "$claude" ] || { echo "Claude Code was not found on this computer."; exit 1; }
[ -d "$folder" ] || { echo "$folder was not found."; exit 1; }

mkdir -p "$HOME/.config/systemd/user"
cat > "$HOME/.config/systemd/user/claude-remote.service" <<UNIT
[Unit]
Description=Claude Code Remote Control
StartLimitIntervalSec=0

[Service]
WorkingDirectory=$folder
Environment=PATH=$(dirname "$claude"):$PATH
ExecStart=$claude remote-control --spawn same-dir
Restart=always
RestartSec=15

[Install]
WantedBy=default.target
UNIT

# Close a copy that was started by hand, so that only one is running.
tmux kill-session -t claude-rc 2>/dev/null || true
systemctl --user stop claude-remote 2>/dev/null || true
if pgrep -u "$USER" -f 'claude remote-control' >/dev/null; then
    echo "Claude's remote connection is already open in another window."
    echo "Close that window (Ctrl+C in it), then run this again."
    exit 1
fi

systemctl --user daemon-reload
systemctl --user enable claude-remote
systemctl --user restart claude-remote
# Start at power-on, before anybody signs in on the screen.
loginctl enable-linger "$USER" || sudo loginctl enable-linger "$USER" ||
    echo "It will start when $USER signs in, not before."

# A refused start takes about a minute to exit, so watch for longer than that.
echo "Checking for 75 seconds..."
sleep 75
if systemctl --user is-active --quiet claude-remote &&
    [ "$(systemctl --user show claude-remote -p NRestarts --value)" = 0 ]; then
    echo "DONE: Claude can reach this robot, also after a restart."
else
    echo "NOT WORKING. Send Claude these lines:"
    journalctl --user -u claude-remote -n 20 --no-pager
fi
