FROM antioch-engine/isaac-sim-6.0.1:0.5.748
ENV ANTIOCH_PROJECT_DIR=/workspace/project
WORKDIR /workspace/project
RUN python3 -m pip install --no-cache-dir mcap==1.6.0 mcap-ros2-support==0.6.0
