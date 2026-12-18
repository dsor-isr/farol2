#!/usr/bin/env bash
set -euo pipefail
IFS=$'\n\t'

rm -f -- "$HOME/.local/bin/farol"
rm -f -- "$HOME/.local/share/bash-completion/completions/farol"
rm -f -- "$HOME/.local/share/farol/farol.bash"
rm -f -- "$HOME/.local/share/farol/default-cli"
rmdir -- "$HOME/.local/share/farol" 2>/dev/null || true
echo "Removed the FAROL CLI from ~/.local."
echo "The chosen workspace stays in ${XDG_CONFIG_HOME:-$HOME/.config}/farol/workspace."
