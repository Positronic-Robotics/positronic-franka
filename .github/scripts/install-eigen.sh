#!/bin/bash
# Installs Eigen from the Ubuntu archive.
# Some GitHub ubuntu-26.04 runners come up with an empty ubuntu.sources, so apt sees no Ubuntu archive and cannot find
# libeigen3-dev (actions/runner-images#15501). On such a runner this writes the archive sources first. Remove that part
# when the issue is fixed.
set -euo pipefail
sources=/etc/apt/sources.list.d/ubuntu.sources
if [ -e "$sources" ] && [ ! -s "$sources" ]; then
  codename=$(. /etc/os-release && echo "$VERSION_CODENAME")
  echo "$sources is empty; writing the Ubuntu archive sources for $codename"
  sudo tee "$sources" > /dev/null <<SOURCES
Types: deb
URIs: http://archive.ubuntu.com/ubuntu
Suites: $codename $codename-updates $codename-backports
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg

Types: deb
URIs: http://security.ubuntu.com/ubuntu
Suites: $codename-security
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
SOURCES
fi
sudo apt-get update
sudo apt-get install -y libeigen3-dev
