#!/usr/bin/env bash
# Builds the program and runs all methods. Run it from the project folder.
set -u

if [[ $# != 8 ]]; then
    echo "Usage: run.sh MAP WARMUP STEPS AGENTS_START AGENTS_END AGENTS_INC SEED_MIN SEED_MAX"
    echo "Example: run.sh room-64-64-8 500 1500 400 2000 400 1 10"
    exit 1
fi

MAP=$1
WARMUP=$2
STEPS=$3
START=$4
END=$5
INC=$6
SEED_MIN=$7
SEED_MAX=$8

fail() {
    echo "Error: $1" >&2
    exit 1
}

for number in "${@:2}"; do
    [[ $number =~ ^(0|[1-9][0-9]*)$ ]] || fail "'$number' is not a whole number"
done
(( START > 0 && INC > 0 && STEPS > 0 )) || fail "steps, agents and increment must be above 0"
(( START <= END )) || fail "agent start is above agent end"
(( (END - START) % INC == 0 )) || fail "increment $INC does not land on $END"
(( SEED_MIN <= SEED_MAX )) || fail "minimum seed is above maximum seed"
[[ -f maps/$MAP.map ]] || fail "maps/$MAP.map not found"

FLAGS="-std=c++20 -O3 -DNDEBUG"

DIR=results/${MAP}_a$START-$END-${INC}_s$SEED_MIN-${SEED_MAX}_t$WARMUP+$STEPS/$(date +%Y%m%d-%H%M%S)
OUTPUT=$DIR/output.csv

mkdir -p "$(dirname "$DIR")"
mkdir "$DIR" || fail "could not create $DIR"

log() {
    echo "$(date '+%F %T')  $1" | tee -a "$DIR/log.txt"
}

log "$DIR"
g++ $FLAGS -Iinc main.cpp src/*.cpp -o "$DIR/mapf" || fail "build failed"

{
    echo "started,$(date '+%F %T')"
    echo "finished,"
    echo "host,$(hostname)"
    echo "cpu,$(grep -m 1 'model name' /proc/cpuinfo | cut -d : -f 2 | tr -d , | xargs)"
    echo "cores,$(nproc --all)"
    echo "memory,$(free -h | awk '/^Mem/ {print $2}')"
    echo "system,$(uname -sr)"
    echo "commit,$(git describe --always --dirty)"
    echo "compiler,$(g++ --version | head -n 1 | tr -d ,)"
    echo "flags,$FLAGS"
    echo
    "$DIR/mapf" --header
} > "$OUTPUT"

for (( agents = START; agents <= END; agents += INC )); do
    for method in "pibt" "pibt --guided" "whca" "whca --guided"; do
        log "$agents agents, $method"
        for (( seed = SEED_MIN; seed <= SEED_MAX; ++seed )); do
            "$DIR/mapf" --map "maps/$MAP.map" --agents $agents --seed $seed \
                --method $method --warmup "$WARMUP" --steps "$STEPS" >> "$OUTPUT"
        done
    done
done

sed -i "s/^finished,.*/finished,$(date '+%F %T')/" "$OUTPUT"

EXPECTED=$(( ((END - START) / INC + 1) * 4 * (SEED_MAX - SEED_MIN + 1) ))
ROWS=$(grep -c "^$MAP," "$OUTPUT")
log "$ROWS of $EXPECTED rows"
(( ROWS == EXPECTED )) || fail "some runs failed"