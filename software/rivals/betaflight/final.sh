#!/bin/bash
# final.sh CAMPAIGN_BINARY GRAND_SPEC PETIT_SPEC: flies the final of round 3, one fresh simulator per group of 24 flights.
# Each simulator has its own private network, because its ports are fixed. A simulator that does not start is tried again,
# a group already flown is never flown again. At the end the parts are joined in results/.
C=$(realpath "$1"); cd "$(dirname "$0")" || exit 1; ROOT=$(realpath ../../..); P=$ROOT/build/external/parts_r3; mkdir -p "$P"
export C P
fly() { # drone kind group spec
  out=$P/$1_$2_$3.tsv
  for n in 1 2 3 4 5; do
    [ -e "$out" ] && return 0
    unshare -rn bash -c 'ip link set lo up && nice "$C" final-group --drone "$0" --kind "$1" --group "$2" --spec "$3"' "$1" "$2" "$3" "$4" > "$P/$1_$2_$3.log" 2>&1
    [ -e "$out" ] || { tail -n 1 "$P/$1_$2_$3.log"; grep -q "did not become ready" "$P/$1_$2_$3.log" || return 1; sleep 3; }
  done
}
export -f fly
for g in 0 1 2 3 4 5 6; do
  echo "grand bf-default $g default"; echo "petit bf-default $g default"; echo "grand bf-chosen $g $2"; echo "petit bf-chosen $g $3"
done | xargs -P 6 -L 1 bash -c 'fly "$0" "$1" "$2" "$3"' || exit 1
for d in grand petit; do for k in bf-default bf-chosen; do
  o=results/final_r3_${d}_$k.tsv; [ -e "$o" ] && { echo "$o exists"; exit 1; }
  head -n 1 "$P/${d}_${k}_0.tsv" | sed 's/ group=0.*/ one simulator per group/' > "$o"; sed -n 2p "$P/${d}_${k}_0.tsv" >> "$o"
  for g in 0 1 2 3 4 5 6; do tail -n +3 "$P/${d}_${k}_$g.tsv"; done | awk 'BEGIN{FS=OFS="\t"}{$1=NR-1; print}' >> "$o"
  echo "$o: $(($(wc -l < "$o") - 2)) flights, timeouts $(awk -F'\t' 'NR>2{s+=$16} END{print s+0}' "$o"), aborted $(awk -F'\t' 'NR>2{s+=$17} END{print s+0}' "$o")"
done; done
