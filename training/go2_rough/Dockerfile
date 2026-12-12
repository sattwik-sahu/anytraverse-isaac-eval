# Isaac Lab 3.0 (Isaac Sim 6.2) + MoviePy for play --video. Built by train.sh on first use.
FROM nvcr.io/nvidia/isaac-lab:3.0.0
RUN /opt/isaaclab-venv/bin/python -m pip install --no-cache-dir "moviepy>=1.0.3,<2.0.0.dev0" \
 || (command -v uv && uv pip install --python /opt/isaaclab-venv/bin/python "moviepy>=1.0.3,<2.0.0.dev0")
