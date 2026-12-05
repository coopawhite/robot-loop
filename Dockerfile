FROM antioch-engine/isaac-sim-6.0.1:0.5.748
ENV ANTIOCH_PROJECT_DIR=/workspace/project
WORKDIR /workspace/project
RUN python3 -m pip install --no-cache-dir mcap==1.6.0 mcap-ros2-support==0.6.0
# Kit's shader and CUDA caches saved on a warm session, when kit-cache/ holds one (#43); the glob copies nothing when it is empty.
# The scenarios' kit_cache loads the save made on this engine, GPU and driver; with none, Kit compiles as usual.
COPY kit-cache/*.tar /opt/kit-cache/
