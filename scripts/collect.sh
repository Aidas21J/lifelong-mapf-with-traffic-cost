#!/usr/bin/env bash
# Combines all complete runs with the given steps into one CSV. Run it from the project folder.
set -u

if [[ $# != 2 ]]; then
    echo "Usage: collect.sh WARMUP STEPS"
    echo "Example: collect.sh 500 1500"
    exit 1
fi

fail() {
    echo "Error: $1" >&2
    exit 1
}

OUTPUT=results/all_t$1+$2.csv
rm -f "$OUTPUT"

for file in results/*_t"$1+$2"/*/output.csv; do
    [[ -f $file ]] || fail "no results found"

    if ! tail -n 1 "$(dirname "$file")/log.txt" | grep -Eq ' ([0-9]+) of \1 rows$'; then
        echo "SKIPPED, not complete: $file"
        continue
    fi

    HEADER=$(grep '^map,' "$file")
    [[ -f $OUTPUT ]] || echo "$HEADER" > "$OUTPUT"
    if [[ $HEADER != "$(head -n 1 "$OUTPUT")" ]]; then
        rm "$OUTPUT"
        fail "$file has other columns than the files before it, old results?"
    fi
    sed '1,/^map,/d' "$file" >> "$OUTPUT"
    echo "$(grep '^commit,' "$file")  $file"
done

[[ -f $OUTPUT ]] || fail "no complete runs"
echo "$OUTPUT: $(( $(wc -l < "$OUTPUT") - 1 )) rows"

DUPLICATES=$(cut -d , -f 1-10 "$OUTPUT" | sort | uniq -d | wc -l)
(( DUPLICATES == 0 )) || echo "WARNING: $DUPLICATES runs are in there more than once"