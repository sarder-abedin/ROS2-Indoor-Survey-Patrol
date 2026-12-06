"""Step 4, the screening: plain Python tools in .venv, never ROS nodes.

    ./run dataset    training pictures from Gazebo, labelled (screening/dataset.py)
    ./run train      YOLO trained on them (screening/train.py)
    ./run screen     the survey's pictures -> the asset list with map positions, scored
                     (screening/screen.py)

The pure parts (geometry, merging, scoring) are in screening/assets.py, tested without ROS.
"""
