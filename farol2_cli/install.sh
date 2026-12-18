#!/usr/bin/env bash
set -euo pipefail
IFS=$'\n\t'

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BIN_DIR="$HOME/.local/bin"
BASH_COMPLETION_DIR="$HOME/.local/share/bash-completion/completions"
BASH_INTEGRATION_DIR="$HOME/.local/share/farol"
MODIFY_RC=true

for arg in "$@"; do
    case "$arg" in
        --modify-shell-rc) MODIFY_RC=true ;;
        --no-modify-shell-rc) MODIFY_RC=false ;;
        -h|--help)
            echo "Usage: ./install.sh [--modify-shell-rc|--no-modify-shell-rc]"
            exit 0
            ;;
        *) echo "install.sh: unknown option: $arg" >&2; exit 1 ;;
    esac
done

# Copies a file in place of whatever is there. Removing it first matters: a
# copy onto an earlier install's symlink would overwrite the checkout file
# the link points to.
install_file() {
    rm -f -- "$2"
    cp -- "$1" "$2"
    chmod "$3" "$2"
}

mkdir -p "$BIN_DIR" "$BASH_COMPLETION_DIR" "$BASH_INTEGRATION_DIR"
# The farol command and the shell integration are copies, not links: they
# serve every workspace ('farol ws use'), so they must not depend on one
# checkout. default-cli is the farol used when the chosen workspace has none.
install_file "$SCRIPT_DIR/shell/farol-launcher" "$BIN_DIR/farol" 755
install_file "$SCRIPT_DIR/shell/farol.bash" "$BASH_INTEGRATION_DIR/farol.bash" 644
printf '%s\n' "$SCRIPT_DIR/bin/farol" >"$BASH_INTEGRATION_DIR/default-cli"
ln -sfn "$SCRIPT_DIR/completion/farol.bash" "$BASH_COMPLETION_DIR/farol"

echo "Installed:"
echo "  $BIN_DIR/farol (runs the chosen workspace's farol)"
echo "  $BASH_INTEGRATION_DIR/farol.bash (shell integration)"
echo "  $BASH_INTEGRATION_DIR/default-cli: $SCRIPT_DIR/bin/farol"
echo "  $BASH_COMPLETION_DIR/farol -> $SCRIPT_DIR/completion/farol.bash"
echo "Choose the workspace every terminal uses with: farol ws use NAME"
echo

if [[ "$MODIFY_RC" == true ]]; then
    line='export PATH="$HOME/.local/bin:$PATH"'
    if ! grep -Fqx "$line" "$HOME/.bashrc" 2>/dev/null; then
        printf '\n%s\n' "$line" >> "$HOME/.bashrc"
        echo "Added ~/.local/bin to ~/.bashrc."
    fi
    source_line='source "$HOME/.local/share/farol/farol.bash"'
    if ! grep -Fqx "$source_line" "$HOME/.bashrc" 2>/dev/null; then
        printf '%s\n' "$source_line" >> "$HOME/.bashrc"
        echo "Added FAROL shell integration to ~/.bashrc."
    fi
else
    echo "Skipped ~/.bashrc changes."
    echo "Make sure ~/.local/bin is in PATH."
    echo "For 'farol ws use', 'farol cd ...' and 'farol source', add this to ~/.bashrc:"
    echo "  source $BASH_INTEGRATION_DIR/farol.bash"
fi
