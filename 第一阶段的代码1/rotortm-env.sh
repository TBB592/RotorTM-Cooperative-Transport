source /opt/ros/noetic/setup.bash
source /root/rotortm-venv/bin/activate
source /root/rotortm_ws/devel/setup.bash
export PYTHONPATH="/root/rotortm-venv/lib/python3.8/site-packages:$PYTHONPATH"
export ROS_MASTER_URI=http://localhost:11321
export ROS_HOSTNAME=localhost

export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
