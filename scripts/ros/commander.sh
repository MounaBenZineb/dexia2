#!/bin/bash
# Depuis la racine du workspace : bash scripts/ros/commander.sh <objet>
if [ "$1" == "" ]; then
    echo "Usage: bash scripts/ros/commander.sh <nom_objet>"
    echo "Objets disponibles:"
    echo "  box_blue_1"
    echo "  box_yellow_2"
    echo "  circle_blue_4"
    echo "  cylinder_yellow_3"
    echo "  cylinder_green_5"
    echo "  triangle_red_6"
    exit 1
fi
ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: '$1'}"
