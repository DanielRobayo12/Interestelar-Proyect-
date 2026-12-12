export N2YO_API_KEY="RSGJBX-YWP9PK-C54KT9-5VXV"
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$(ros2 pkg prefix interestelar_pkg --share)/..

# ros2 run/launch usan /usr/bin/python3 (ignoran el venv): exponer PySide6, pyqtgraph, numpy del venv
export PYTHONPATH=$HOME/Projects/Interestelar/venv/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}
