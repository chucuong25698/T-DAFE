#!/usr/bin/env bash
# Run the frozen scenario grid in order. Use the same mounted backup on resume.
set -euo pipefail
cd "$(dirname "$0")/.."
backup=${1:?Specify a directory on a second mounted filesystem}
pilot_id=pilot_wall_5_r2_s11_B6_N3
pilot=${2:-revision_round2/pilot/attempts/$pilot_id/attempt_001/$pilot_id}
bench=revision_round2/frozen_benchmark
runner=tools/round2_frozen_runner.py
test -d "$backup" || { echo "Mount and create the backup directory first" >&2; exit 2; }
test "$(stat -c %d "$backup")" != "$(stat -c %d .)" || {
  echo "Backup must be on another filesystem" >&2
  exit 2
}
test -f "$pilot/run_result.yaml" || { echo "Run the B6 pilot first" >&2; exit 2; }
if [[ ! -f "$bench/protocol.json" ]]; then
  python3 "$runner" freeze
fi
for stage in main sensitivity
do
  python3 "$runner" run --stage "$stage" --pilot-run "$pilot" --backup-dir "$backup"
  python3 "$runner" status
done
report="$bench/final_analysis"
python3 tools/round2_analysis.py --report-dir "$report"
for addendum in paired_zero_aware sensitivity_completion b6_b1_diagnostics correction_stage_latency
do
  python3 "revision_round2/analysis_addendum/$addendum.py" --report-dir "$report"
done
