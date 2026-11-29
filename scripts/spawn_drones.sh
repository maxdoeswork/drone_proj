cd ~/PX4-Autopilot

trap 'kill $(jobs -p); exit' INT

for ((i=0; i<$1; i++)); do
    X=$((-118 + (i % 2) * 5))
    Y=$((-118 + (i / 2) * 5))

    PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=sar_search_area PX4_GZ_MODEL_POSE="$X,$Y,0.6,0,0,0" \
    PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500  ./build/px4_sitl_default/bin/px4 -i "$i" -d &

    sleep 3
done

wait