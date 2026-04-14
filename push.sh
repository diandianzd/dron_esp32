#!/bin/bash
PATH=/usr/local/sbin:/usr/local/bin:/sbin:/bin:/usr/sbin:/usr/bin:/mingw64/bin:/c/Windows/System32
export LANG=en_US.UTF-8

BLUE='\033[1;34m'
GREEN='\033[1;32m'
YELLOW='\033[1;33m'
RED='\033[1;31m'
CYAN='\033[1;36m'
WHITE='\033[1;37m'
NC='\033[0m'

SEPARATOR="${CYAN}────────────────────────────────────────${NC}"

homePath=$(cd "$(dirname "$0")"; pwd -P)
cd "$homePath"

git config --global push.default simple
git config user.name "xlizz" 
git config user.email "ai@xlizz.com"


function line() {
    echo -e "$SEPARATOR"
}

function title() {
    line
    echo -e "${WHITE}🚀 $1${NC}"
    line
}

function step() {
    echo -e "${BLUE}➤ $1${NC}"
}

function ok() {
    echo -e "${GREEN}✔ $1${NC}"
}

function warn() {
    echo -e "${YELLOW}⚠ $1${NC}"
}

function fail() {
    echo -e "${RED}✘ $1${NC}"
}

function run_or_exit() {
    "$@"
    local code=$?
    if [ $code -ne 0 ]; then
        fail "Command failed: $*"
        exit $code
    fi
}

function has_commit() {
    git rev-parse --verify HEAD >/dev/null 2>&1
}

function current_branch() {
    git symbolic-ref --short -q HEAD
}

function has_upstream() {
    git rev-parse --abbrev-ref --symbolic-full-name @{u} >/dev/null 2>&1
}

function has_changes() {
    if [ $# -eq 0 ]; then
        [ -n "$(git status --porcelain)" ]
    else
        [ -n "$(git status --porcelain -- "$@")" ]
    fi
}

function stage_changes() {
    if [ $# -eq 0 ]; then
        git add --all
        return $?
    fi

    local output
    if output=$(git add --all -- "$@" 2>&1); then
        return 0
    fi

    echo "$output"
    if echo "$output" | grep -qi "are ignored by one of your .gitignore files"; then
        warn "Ignored paths detected while staging with pathspec. Falling back to full staging (git add --all)."
        git add --all
        return $?
    fi

    return 1
}


# Backup code
function backup_repo() {
    local repo_path="$1"
    local repo_name="$2"
    shift 2
    local -a scope_pathspec=("$@")

    (
        cd "$repo_path" || exit 1

        local branch
        branch=$(current_branch)

        if [ -z "$branch" ]; then
            fail "[$repo_name] Detached HEAD detected. Please switch to a branch before backup."
            exit 1
        fi

        if has_commit && has_upstream; then
            step "[$repo_name] Sync remote changes (git pull)"
            run_or_exit git pull
        else
            warn "[$repo_name] No valid upstream for current branch (first commit or upstream gone). Skip git pull."
        fi

        step "[$repo_name] Check local changes"
        if has_changes "${scope_pathspec[@]}"; then
            step "[$repo_name] Commit local changes"
            run_or_exit stage_changes "${scope_pathspec[@]}"

            if git diff --cached --quiet; then
                warn "[$repo_name] No stageable changes after filtering. Skip commit."
            else
                run_or_exit git commit -m "backup at $(date '+%Y-%m-%d %H:%M:%S')"
            fi
        else
            warn "[$repo_name] No changes detected. Skipping commit."
        fi

        if ! has_commit; then
            warn "[$repo_name] Repository has no commits yet. Finished (nothing to push)."
            line
            return 0
        fi

        step "[$repo_name] Push to remote (git push)"
        if has_upstream; then
            run_or_exit git push
        else
            warn "[$repo_name] First push detected. Setting upstream automatically: origin/${branch}"
            run_or_exit git push -u origin "$branch"
        fi

        ok "[$repo_name] Backup completed"
        line
        git status -sb
        line
    )
}

function backup(){
    title "Drone Backup Script"
    echo -e "${WHITE}Path:${NC} ${homePath}"
    echo -e "${WHITE}Time:${NC} $(date '+%Y-%m-%d %H:%M:%S')"

    backup_repo "$homePath" "drone"
}

backup 
