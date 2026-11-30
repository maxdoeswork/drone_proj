trap 'kill $(jobs -p); exit' INT

for ((i=0; i<$1; i++)); do
    python3 scripts/drone_control.py "$i" &
done

wait