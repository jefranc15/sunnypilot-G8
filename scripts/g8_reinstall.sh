#!/usr/bin/env bash
# Run on a G8 AGNOS installation. Default is a read-only source audit.
set -euo pipefail
cd "$(dirname "$0")/.."
mode=${1:---check}
[[ $# -le 1 && ( $mode == --check || $mode == --apply ) ]] || { echo "Usage: bash scripts/g8_reinstall.sh [--check|--apply]"; exit 2; }
if [[ $mode == --apply ]]; then
  [[ -f /G8 && $(systemctl show -p ActiveState --value g8-openpilot.service) == inactive ]] || {
    echo "Apply only on a G8 with g8-openpilot.service stopped"; exit 1; }
fi
git log -1 --oneline
issues=0
pending=()
for module in msgq_repo tinygrad_repo opendbc_repo panda; do
  pin=$(git rev-parse "HEAD:$module")
  if [[ ! -e $module/.git || $(git -C "$module" rev-parse HEAD) != "$pin" ]]; then
    echo "$module missing or different from $pin"
    issues=1
    continue
  fi
  echo "$module $pin"
  case "$module" in
    msgq_repo) file=msgq/visionipc/visionbuf_ion.cc; target=d0597e6a88f007485cb38a73c6441cf29212ee52 ;;
    tinygrad_repo) file=tinygrad/runtime/support/compiler_qcom.py; target=162b237798542c1c0a71bfc07ed3377219e81628 ;;
    *) file=; target= ;;
  esac
  if ! git -C "$module" diff --cached --quiet || ! git -C "$module" diff --quiet -- . ":(exclude)${file:-__none__}"; then
    echo "$module has unexpected tracked edits (preserved)"
    git -C "$module" status --short -uno
    issues=1
    continue
  fi
  [[ -n $file ]] || continue
  patch="$PWD/g8-snapshot/submodule-patches/$module-g8.patch"
  if [[ -f $module/$file && $(git -C "$module" hash-object "$file") == "$target" ]]; then
    echo "$file matches G8"
  elif git -C "$module" diff --quiet -- "$file" && git -C "$module" apply --check "$patch"; then
    pending+=("$module")
    echo "$module needs the saved G8 patch"
  else
    echo "$file differs from the expected base and G8 versions (preserved)"
    issues=1
  fi
done
(( issues == 0 )) || exit 1
if (( ${#pending[@]} )); then
  [[ $mode == --apply ]] || exit 1
  for module in "${pending[@]}"; do
    git -C "$module" apply "$PWD/g8-snapshot/submodule-patches/$module-g8.patch"
  done
  exec bash scripts/g8_reinstall.sh --check
fi
echo "Four submodule pins and tracked G8 patches verified. Hardware and firmware remain unverified."
