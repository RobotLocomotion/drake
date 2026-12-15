---
title: Installation via APT (Ubuntu)
---

# APT Packages

Drake publishes pre-compiled binaries as APT packages (``*.deb``) for the
Ubuntu operating system.
Refer to
[Supported Configurations](/installation.html#supported-configurations)
for additional compatibility details.

To learn about other installation methods, refer to
[Installation and Quickstart](/installation.html).

If you experience any problems with or have questions about Drake, please
[ask for help](/getting_help.html).

Drake binary releases incorporate a pre-compiled version of
[SNOPT](https://ccom.ucsd.edu/~optimizers/solvers/snopt/) as part of the
[Mathematical Program toolbox](https://drake.mit.edu/doxygen_cxx/group__solvers.html).
Thanks to Philip E. Gill and Elizabeth Wong for their kind support.

<div class="note" markdown="1">
Drake's apt packages do not support the Gurobi solver. To use
Gurobi, you will need to build Drake from source following the instructions
in [Source Installation](/from_source.html).
</div>

If you are using a [minimal](https://wiki.ubuntu.com/Minimal) cloud or
container image, you may need to install the following packages before continuing:

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends ca-certificates wget
```

## Stable Releases

APT packages (``*.deb``) are available to download as attachments from Drake's
GitHub [releases](https://github.com/RobotLocomotion/drake/releases) page.

The most recent release is
[v1.60.0](https://github.com/RobotLocomotion/drake/releases/tag/v1.60.0):

* [https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_amd64-noble.deb](https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_amd64-noble.deb)
* [https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_arm64-noble.deb](https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_arm64-noble.deb)
* [https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_amd64-resolute.deb](https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_amd64-resolute.deb)
* [https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_amd64v3-resolute.deb](https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_amd64v3-resolute.deb)
* [https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_arm64-resolute.deb](https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_arm64-resolute.deb)

To download and install the `drake-dev` package:

```bash
wget -O drake-dev.deb https://github.com/RobotLocomotion/drake/releases/download/v1.60.0/drake-dev_1.60.0-1_$(dpkg-query --show '--showformat=${Architecture-Variant}\n${Architecture}\n' libc6 | grep -m 1 .)-$(. /etc/os-release && echo $VERSION_CODENAME).deb
sudo apt-get install --no-install-recommends ./drake-dev.deb
```

Most content installs to `/opt/drake`, so setting the following environment
variables may be useful:

```bash
export PATH="/opt/drake/bin${PATH:+:${PATH}}"
export PYTHONPATH="/opt/drake/lib/python$(python3 -c 'import sys; print("{0}.{1}".format(*sys.version_info))')/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
```

Refer to [Quickstart](/installation.html#quickstart) for next steps.

## Nightly Releases

Nightly apt packages are available to download at:

* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_amd64-noble.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_amd64-noble.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_arm64-noble.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_arm64-noble.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_amd64-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_amd64-resolute.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_amd64v3-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_amd64v3-resolute.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_arm64-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_arm64-resolute.deb)

Older packages for specific dates are available by replacing ``latest``
with date YYYYMMDD preceded with ``0.0.``. For example,

* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_amd64-noble.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_amd64-noble.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_arm64-noble.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_arm64-noble.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_amd64-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_amd64-resolute.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_amd64v3-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_amd64v3-resolute.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_arm64-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818-1_arm64-resolute.deb)

<!-- TODO(#21572): Remove this pybind11 "beta release" section once pybind11 support is removed. -->
Packages that use the older `pybind11` binder instead of its newer `nanobind`
replacement are marked as "beta release", e.g., `0.0.20260818b1`. The `pybind11`
packages are provided for backwards compatibility and will stop being published
on or after 2027-03-01. For example,

* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_amd64-noble.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_amd64-noble.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_arm64-noble.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_arm64-noble.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_amd64-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_amd64-resolute.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_amd64v3-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_amd64v3-resolute.deb)
* [https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_arm64-resolute.deb](https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_0.0.20260818b1-1_arm64-resolute.deb)

Nightly packages are retained for 56 days from their date of creation.

To download and install the `drake-dev` package from a nightly build:

```bash
wget -O drake-dev.deb https://drake-packages.csail.mit.edu/drake/nightly/drake-dev_latest-1_$(dpkg-query --show '--showformat=${Architecture-Variant}\n${Architecture}\n' libc6 | grep -m 1 .)-$(. /etc/os-release && echo $VERSION_CODENAME).deb
sudo apt-get install --no-install-recommends ./drake-dev.deb
```

## APT site (Ubuntu 24.04 only)

For backwards compatibility for Ubuntu 24.04 on amd64 only, Drake offers an APT
site that you can add to your `sources.list` to automatically install the newest
version of Drake's stable releases.

To add the Drake APT repository to your machine and install the `drake-dev` package,
please do the following in order.

Download a copy of the Drake GPG signing key and add it to an APT trusted keychain:

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends \
  ca-certificates gnupg wget
wget -qO- https://drake-apt.csail.mit.edu/drake.asc | gpg --dearmor - \
  | sudo tee /etc/apt/trusted.gpg.d/drake.gpg >/dev/null
```

Add the Drake repository to your APT sources list:

```bash
echo "deb [arch=amd64] https://drake-apt.csail.mit.edu/noble noble main" \
  | sudo tee /etc/apt/sources.list.d/drake.list >/dev/null
```

Update your local APT package index and install the `drake-dev` package:

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends drake-dev
```

Most content installs to `/opt/drake`, so setting the following environment
variables may be useful:

```bash
export PATH="/opt/drake/bin${PATH:+:${PATH}}"
export PYTHONPATH="/opt/drake/lib/python$(python3 -c 'import sys; print("{0}.{1}".format(*sys.version_info))')/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
```

Refer to [Quickstart](/installation.html#quickstart) for next steps.
