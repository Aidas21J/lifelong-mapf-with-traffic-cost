#!/usr/bin/env bash
# Builds the program and runs all methods. Run it from the project folder.
set -u

if [[ $# -lt 8 ]]; then
    echo "Usage: run.sh MAP WARMUP STEPS AGENTS_START AGENTS_END AGENTS_INC SEED_MIN SEED_MAX [WHCA OPTIONS]"
    echo "Example: run.sh room-64-64-8 500 1500 100 500 100 1 10"
    echo "With WHCA options, only the WHCA* methods run:"
    echo "         run.sh room-64-64-8 0 2000 50 200 50 1 10 --no-pibt"
    echo "         run.sh room-64-64-8 500 1500 100 500 100 1 10 --window 16 --replan 8"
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
EXTRA=${*:9}

fail() {
    echo "Error: $1" >&2
    exit 1
}

for number in "${@:2:7}"; do
    [[ $number =~ ^(0|[1-9][0-9]*)$ ]] || fail "'$number' is not a whole number"
done
(( START > 0 && INC > 0 && STEPS > 0 )) || fail "steps, agents and increment must be above 0"
(( START <= END )) || fail "agent start is above agent end"
(( (END - START) % INC == 0 )) || fail "increment $INC does not land on $END"
(( SEED_MIN <= SEED_MAX )) || fail "minimum seed is above maximum seed"
[[ -f maps/$MAP.map ]] || fail "maps/$MAP.map not found"

METHODS=("pibt" "pibt --guided" "whca" "whca --guided")
NAME=${MAP}_a$START-$END-${INC}_s$SEED_MIN-$SEED_MAX
if [[ -n $EXTRA ]]; then
    [[ $EXTRA == --* ]] || fail "expected an option such as --no-pibt, got '$EXTRA'"
    METHODS=("whca" "whca --guided")
    SUFFIX=${EXTRA//--/}
    NAME=${NAME}_${SUFFIX// /-}
fi

FLAGS="-std=c++20 -O3 -DNDEBUG"

DIR=results/${NAME}_t$WARMUP+$STEPS/$(date +%Y%m%d-%H%M%S)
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
    for method in "${METHODS[@]}"; do
        log "$agents agents, $method${EXTRA:+ $EXTRA}"
        for (( seed = SEED_MIN; seed <= SEED_MAX; ++seed )); do
            # shellcheck disable=SC2086
            "$DIR/mapf" --map "maps/$MAP.map" --agents "$agents" --seed "$seed" \
                --method $method --warmup "$WARMUP" --steps "$STEPS" $EXTRA >> "$OUTPUT"
        done
    done
done

sed -i "s/^finished,.*/finished,$(date '+%F %T')/" "$OUTPUT"

EXPECTED=$(( ((END - START) / INC + 1) * ${#METHODS[@]} * (SEED_MAX - SEED_MIN + 1) ))
ROWS=$(grep -c "^$MAP," "$OUTPUT")
log "$ROWS of $EXPECTED rows"
(( ROWS == EXPECTED )) || fail "some runs failed"