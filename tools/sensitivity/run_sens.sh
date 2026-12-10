#!/usr/bin/env bash
# Sensitivity study (Section VI-D8, Table VIII): one factor at a time around the published
# generator setting (seed 42, rho 1.5, lam 1.0), on the eight root instances of Section VI-D7.
#   variants: s1, s2 (request seed), r12, r18 (demand ratio rho), l07 (revenue level lam)
#   k       : 3 and 5 (the two ends of the density range)
#   methods : MaxSAT-order (patched UWrMaxSat) and static MIP
# 8 roots x 5 variants x 2 k x 2 methods = 160 runs x 3600 s; with 8 parallel runs about 20 h.
#
# Run from the repository root. Settings (environment variables):
#   VRP               folder with the CVRPLib .vrp files               (default: .)
#   CSV               folder with the benchmark CSVs of the published setting, used for the
#                     identity check below                              (default: .)
#   PPDSP_MAXSAT_BIN  patched uwrmaxsat binary                          (default: uwrmaxsat on PATH)
#   OUT               output folder                                     (default: ./sens_out)
#   NP                parallel runs                                     (default: 8)
set -u
SRC=$(pwd)
BIN=${PPDSP_MAXSAT_BIN:-uwrmaxsat}
PYMS=$SRC/ppdsp_maxsat.py
CSV=${CSV:-$SRC}
GEN=$SRC/tools/sensitivity/ppdsp_ins_sens.py
VRP=${VRP:-$SRC}
P=${OUT:-$SRC/sens_out}
TL=3600; NP=${NP:-8}

ROOTS="A-n63-k9 P-n22-k2 P-n65-k10 A-n32-k5 B-n50-k7 B-n39-k5 A-n45-k6 B-n45-k5"
VARIANTS="s1:1:1.5:1.0 s2:2:1.5:1.0 r12:42:1.2:1.0 r18:42:1.8:1.0 l07:42:1.5:0.7"

command -v "$BIN" >/dev/null || [ -x "$BIN" ] || { echo "missing solver binary: $BIN"; exit 1; }
for f in "$PYMS" "$GEN" "$SRC/ppdsp_main.py" "$SRC/ppdsp_ins_arg.py"; do [ -e "$f" ] || { echo "missing: $f"; exit 1; }; done
for r in $ROOTS; do [ -e "$VRP/$r.vrp" ] || { echo "missing $VRP/$r.vrp  (set VRP=<folder with .vrp files>)"; exit 1; }; done
[ -e "$P" ] && { echo "$P already exists; move it away first"; exit 1; }
mkdir -p "$P"; cp "$0" "$GEN" "$P/"

# ---- 0. identity check: the generator with the published setting must reproduce the benchmark CSVs ----
T=$(mktemp -d)
for r in $ROOTS; do for K in 3 5; do
  ( cd "$T" && cp "$SRC/ppdsp_ins_arg.py" "$GEN" . && python ppdsp_ins_sens.py "$VRP/$r.vrp" "chk" "$K" 42 1.5 1.0 >/dev/null ) || { echo "generation failed: $r"; exit 1; }
done; done
bad=0
for f in "$T"/chk/*.csv; do
  cmp -s "$f" "$CSV/$(basename "$f")" || { echo "DIFFERS from the benchmark: $(basename "$f")"; bad=1; }
done
rm -rf "$T"
[ $bad = 0 ] || { echo "identity check failed"; exit 1; }
echo "identity check OK (published setting reproduces the benchmark CSVs)"

# ---- 1. generate the variants, one folder each (file names carry no variant tag) ----
: > "$P/jobs.txt"
for v in $VARIANTS; do
  IFS=: read -r name seed rho lam <<< "$v"
  D="$P/$name"; mkdir -p "$D"
  cp "$SRC"/*.py "$D/"; cp "$GEN" "$D/"
  for r in $ROOTS; do
    for K in 3 5; do ( cd "$D" && python ppdsp_ins_sens.py "$VRP/$r.vrp" . "$K" "$seed" "$rho" "$lam" ) >> "$P/gen.log" 2>&1; done
    R=$(ls "$D"/requestInfo*_"$r".csv | sed 's/.*requestInfo\([0-9]*\)_.*/\1/')
    for K in 3 5; do for m in order static; do echo "$name $r $R $K $m" >> "$P/jobs.txt"; done; done
  done
done
echo "jobs: $(wc -l < "$P/jobs.txt")"

# ---- 2. run ----
run() {
  v=$1; I=$2; R=$3; K=$4; m=$5
  cd "$P/$v" || exit 1
  t0=$(date +%s)
  if [ "$m" = order ]; then
    PPDSP_MAXSAT_BIN=$BIN timeout $((TL+900)) \
      python ppdsp_main.py sat "$I" "$R" --knn "$K" --cut_type order --time "$TL" > "run_${I}_k${K}_${m}.log" 2>&1
  else
    timeout $((TL+900)) \
      python ppdsp_main.py mip "$I" "$R" --knn "$K" --mip_strategy static --time "$TL" > "run_${I}_k${K}_${m}.log" 2>&1
  fi
  rc=$?
  echo "$(date +%F_%T) $v $I k=$K $m rc=$rc ext=$(( $(date +%s) - t0 ))s" >> "$P/joblog.txt"
}
export -f run; export P BIN TL
xargs -P "$NP" -L 1 bash -c 'run "$@"' _ < "$P/jobs.txt"
echo "done: $(date)"
grep -c "rc=0" "$P/joblog.txt"; grep -v "rc=0" "$P/joblog.txt" || true
