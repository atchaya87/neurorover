#!/usr/bin/env bash
# Update the Raspberry Pi to the latest code on GitHub.
# Usage, on the Pi:  ~/neurover/neurorover/scripts/update_pi.sh
#
# It never starts any nodes, so updating cannot make the rover move.
set -euo pipefail

VENV="${NEUROVER_VENV:-$HOME/neurover-venv}"
BRANCH="${NEUROVER_BRANCH:-main}"

fail() { echo "STOPPED: $*" >&2; exit 1; }

# Everything is inside main() so bash has read the whole script before
# git pull possibly replaces this file.
main() {
    cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
    [ -x "$VENV/bin/python" ] || fail "no Python environment at $VENV"

    # 1. Don't swap code underneath a running rover.
    local file
    while IFS= read -r file; do
        if pgrep -f "python[0-9.]* .*$(basename "$file")" >/dev/null; then
            fail "$(basename "$file") is running. Stop it first."
        fi
    done < <(git ls-files '*.py')

    # 2. Don't touch code that exists only on this Pi.
    if [ -n "$(git status --porcelain)" ]; then
        git status --short
        fail "the files above were changed on the Pi. Save them elsewhere first."
    fi
    [ "$(git branch --show-current)" = "$BRANCH" ] || fail "not on branch $BRANCH"

    # 3. Pull. --ff-only refuses to merge if the Pi and GitHub have diverged.
    local before after
    before=$(git rev-parse --short HEAD)
    git pull --ff-only origin "$BRANCH"
    after=$(git rev-parse --short HEAD)

    # 4. Install the Pi's own dependencies.
    if [ -f requirements-pi.txt ]; then
        "$VENV/bin/python" -m pip install -q -r requirements-pi.txt
    else
        echo "Note: no requirements-pi.txt, so no packages were installed."
    fi

    # 5. Catch syntax errors now, not when the motors are on.
    git ls-files -z '*.py' | xargs -0 -r "$VENV/bin/python" -m py_compile \
        || fail "syntax error in the new code (previous version was $before)"

    echo "Done: $before -> $after"
    git log -1 --format='Now running: %s (%an, %ar)'
}

main "$@"
exit
