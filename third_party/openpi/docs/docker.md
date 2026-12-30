### Docker Setup

The Docker image runs the OpenPI policy server. The Zekeeparm RTC client runs on the robot computer.

- Basic Docker installation instructions are [here](https://docs.docker.com/engine/install/).
- Docker must be installed in [rootless mode](https://docs.docker.com/engine/security/rootless/).
- To use your GPU you must also install the [NVIDIA container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
- The version of docker installed with `snap` is incompatible with the NVIDIA container toolkit, preventing it from accessing `libnvidia-ml.so` ([issue](https://github.com/NVIDIA/nvidia-container-toolkit/issues/154)). The snap version can be uninstalled with `sudo snap remove docker`.
- Docker Desktop is also incompatible with the NVIDIA runtime ([issue](https://github.com/NVIDIA/nvidia-container-toolkit/issues/229)). Docker Desktop can be uninstalled with `sudo apt remove docker-desktop`.


If starting from scratch and your host machine is Ubuntu 22.04, you can use accomplish all of the above with the convenience scripts `scripts/docker/install_docker_ubuntu22.sh` and `scripts/docker/install_nvidia_container_toolkit.sh`.

From the OpenPI directory, specify the checkpoint inside the mounted project:

```bash
SERVER_ARGS="policy:checkpoint --policy.config pi05_rtc_inference_zekeep --policy.dir checkpoints/pi05_base_full_zekeep/zekeep_pick_place/30000" \
  docker compose -f scripts/docker/compose.yml up --build
```

Docker builds the image on the first run.