#!/bin/bash

export MD_PATH=/path_to_repository/MetsaDigi_Sense

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$MD_PATH/metsakone/cyclonedds-config.xml

source /opt/ros/humble/setup.bash
