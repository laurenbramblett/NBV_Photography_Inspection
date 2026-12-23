#!/usr/bin/env bash
# Runs the proposed method and the frontier baseline for several seeds, then evaluates.
set -u
here="$(cd "$(dirname "$0")/.." && pwd)"
out="${OUT_DIR:-/out}"
seeds="${SEEDS:-0 1 2 3 4 5 6 7 8 9}"
methods="${METHODS:-proposed frontier}"
export NBV_MAX_STEPS="${NBV_MAX_STEPS:-1200}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 here out

run_one() {
  work="$(mktemp -d)"
  ln -s "$here/utils" "$work/utils"
  ln -s "$here"/docker/octave/stubs/* "$work/"
  mkdir "$work/codegen" "$work/SimResult"    # keeps the script from calling MATLAB Coder
  cd "$work" || return 1
  NBV_SCRIPT="$here/$2" NBV_SEED="$3" NBV_OUT="$out/$1_seed$3.mat" \
    octave-cli --quiet --no-init-file "$here/docker/octave/run_one.m" > "$out/$1_seed$3.log" 2>&1
  echo "[demo] $1 seed $3: $(tail -n 1 "$out/$1_seed$3.log")"
  rm -rf "$work"
}
export -f run_one

for seed in $seeds; do
  for method in $methods; do
    case "$method" in
      proposed) echo "proposed targetCoverage_NBV_Proposed.m $seed" ;;
      frontier) echo "frontier targetCoverage_withFrontiers.m $seed" ;;
    esac
  done
done | xargs -P "${JOBS:-2}" -L 1 bash -c 'run_one "$@"' _

cd "$here" && octave-cli --quiet --no-init-file docker/octave/evaluate.m "$out"
